"""The shape-based engine: gridless routing on exact geometry.

Every piece of copper that is not the net being routed becomes a polygon grown by the clearance
plus half the track width (shapes.py). A track centreline is legal wherever it stays outside
those polygons, so the shortest legal route runs from obstacle corner to obstacle corner on
straight lines: the classic visibility graph. The graph is never built in full; A* generates
the visible neighbours of a point on demand inside a window that grows if the search fails.

Vias live on a fine lattice of spots that are legal for the net's via size on every layer
(checked with the raster code at exact lattice points). Any number of copper layers, joined by
through vias.

Connectivity (which pads, tracks, vias and pours already belong together) and the via lattice
come from the grid engine's rasters, built with no quantisation margin.
"""
from __future__ import annotations

import heapq
import math
import time

import numpy as np

from .board import Board
from .geom import capsule_mask, cells_of, circle_mask
from .router import ALL, FREE, NetRoute, Options, RouteClass, Router, _seg_dist
from .shapes import (SLACK, Obstacles, capsule_polygon, circle_polygon, point_in_polygon, polygon_grown,
                     rrect_polygon)
from .smooth import rectify

INF = float('inf')


class ShapeRouter:
    def __init__(self, board: Board, nets: set[int], opts: Options):
        self.b = board
        self.o = opts
        self.nets = sorted(nets)
        # the grid helper: connectivity, labels, via lattice (exact at lattice points, so no margin)
        gopts = Options(**{**opts.__dict__, 'pitch': opts.via_pitch, 'margin': 0.0, 'verbose': False})
        self.gr = Router(board, nets, gopts)
        self.layers = self.gr.layers
        self.L = len(self.layers)
        self.lidx = self.gr.lidx
        self.g = self.gr.g
        self.routes: dict[int, NetRoute] = {}
        self.unrouted: list[int] = []
        self.log: list[str] = []
        self.obs: dict[tuple, list[Obstacles]] = {}      # class key -> per layer
        self.outline = sorted(board.outline, key=lambda p: -abs(_area(p)))
        self.bx0, self.by0, self.bx1, self.by1 = board.bbox()

    # ------------------------------------------------------------------ plumbing
    def say(self, *a):
        msg = ' '.join(str(x) for x in a)
        self.log.append(msg)
        if self.o.verbose:
            print(msg, flush=True)

    def net_params(self, net):
        return self.gr.net_params(net)

    def _ckey(self, c: RouteClass):
        # the net class is part of the key: a Gate neck and a Default full class can share a geometry yet see different keep-outs
        return (round(c.width, 4), round(c.clearance, 4), round(c.via_d, 4), c.netclass)

    # ------------------------------------------------------------------ obstacles
    def _class_obstacles(self, c: RouteClass) -> list[Obstacles]:
        key = self._ckey(c)
        if key in self.obs:
            return self.obs[key]
        b = self.b
        obs = [Obstacles() for _ in range(self.L)]
        w = c.width
        for p in b.pads:
            if p.net == -3:   # unplated hole
                R = w / 2 + max(c.clearance, b.hole_clearance) + SLACK
                net = ALL
            else:
                R = w / 2 + max(c.clearance, self.gr.obstacle_clearance(p.net)) + SLACK
                net = p.net if p.net > 0 else ALL
            poly = rrect_polygon(p.x, p.y, p.w, p.h, p.rot, p.corner_radius(), R)
            for l in p.layers:
                if l in self.lidx:
                    obs[self.lidx[l]].add(poly, net)
        for t in b.tracks:
            if t.layer not in self.lidx:
                continue
            R = w / 2 + max(c.clearance, self.gr.obstacle_clearance(t.net)) + SLACK
            obs[self.lidx[t.layer]].add(capsule_polygon(t.x1, t.y1, t.x2, t.y2, t.width / 2 + R), t.net if t.net > 0 else ALL)
        for v in b.vias:
            R = w / 2 + max(c.clearance, self.gr.obstacle_clearance(v.net)) + SLACK
            for l in v.layers:
                if l in self.lidx:
                    obs[self.lidx[l]].add(circle_polygon(v.x, v.y, v.size / 2 + R), v.net if v.net > 0 else ALL)
        for z in b.zones:
            if z.is_keepout and z.keepout_tracks:
                if z.keepout_classes is not None and c.netclass not in z.keepout_classes:
                    continue
                for l in z.layers:
                    if l in self.lidx:
                        for poly in polygon_grown(z.polygon, w / 2 + SLACK):
                            obs[self.lidx[l]].add(poly, ALL)
        for z in self.gr.local_pours:
            R = w / 2 + max(c.clearance, self.gr.obstacle_clearance(z.net)) + SLACK
            for l in z.layers:
                if l in self.lidx:
                    for poly in polygon_grown(z.polygon, R):
                        obs[self.lidx[l]].add(poly, z.net)
        for layer, pts, gw in b.copper_graphics:
            if layer not in self.lidx:
                continue
            R = w / 2 + c.clearance + SLACK + gw / 2
            polys = [capsule_polygon(*pts[0], *pts[1], R)] if len(pts) == 2 else polygon_grown(pts, R)
            for poly in polys:
                obs[self.lidx[layer]].add(poly, ALL)
        # the board edge: capsules along every outline edge, on every layer
        Re = w / 2 + b.edge_clearance + SLACK
        for poly in self.outline:
            n = len(poly)
            for k in range(n):
                (ax, ay), (bx, by) = poly[k], poly[(k + 1) % n]
                cap = capsule_polygon(ax, ay, bx, by, Re)
                for li in range(self.L):
                    obs[li].add(cap, ALL)
        # routes already laid
        for r in self.routes.values():
            self._add_route_obstacles(r, c, obs)
        self.obs[key] = obs
        return obs

    def _add_route_obstacles(self, r: NetRoute, c: RouteClass, obs: list[Obstacles]):
        wn, cln, vdn, _ = self.net_params(r.net)
        R = max(c.clearance, cln) + SLACK + c.width / 2
        for layer, x1, y1, x2, y2, ws in r.segments:
            obs[self.lidx[layer]].add(capsule_polygon(x1, y1, x2, y2, ws / 2 + R), r.net)
        for x, y in r.vias:
            for li in range(self.L):
                obs[li].add(circle_polygon(x, y, vdn / 2 + R), r.net)

    def _paint_route(self, r: NetRoute):
        for key, obs in self.obs.items():
            c = self.gr.classes[key] if key in self.gr.classes else self._class_from_key(key)
            self._add_route_obstacles(r, c, obs)
        self.gr._paint_route(r)      # keeps the via lattice honest

    def _class_from_key(self, key):
        for c in self.gr.classes.values():
            if self._ckey(c) == key:
                return c
        raise KeyError(key)

    def _rebuild(self):
        self.obs.clear()
        self.gr.routes = dict(self.routes)
        self.gr._rebuild_routed()

    def _inside_board(self, x: float, y: float) -> bool:
        if not self.outline:
            return self.bx0 <= x <= self.bx1 and self.by0 <= y <= self.by1
        if not point_in_polygon(x, y, self.outline[0]):
            return False
        return not any(point_in_polygon(x, y, hole) for hole in self.outline[1:])

    # ------------------------------------------------------------------ points of a net
    def _net_points(self, net: int):
        """Connected components of the net as lists of (layer, x, y) points a track may end on."""
        gr, g = self.gr, self.g
        items, centres = gr._net_items(net)
        comps = gr._components(items)
        snap, tracks = self._snapper(net)
        out = []
        for comp in comps:
            pts = set()
            pad_cells = [c for c in comp if c in centres]
            for (l, j, i) in pad_cells:
                pts.add((l,) + centres[(l, j, i)])
            others = [c for c in comp if c not in centres]
            # tracks, vias and pours: thin the cells to a 1 mm lattice (always keep a few)
            step = max(1, int(round(1.0 / g.pitch)))
            raw = set()
            for (l, j, i) in others:
                if j % step == 0 and i % step == 0:
                    raw.add((l,) + g.to_xy(j, i))
            if not pts and not raw and others:
                for (l, j, i) in others[:8]:
                    raw.add((l,) + g.to_xy(j, i))
            # a cell centre near a track or via of the net is moved onto it: a track that starts a tenth of a
            # millimetre beside a stub's centreline is joined by copper but is a dangling end to KiCad. A track's
            # own ends are the tidiest places to start from, so they are offered too.
            comp_set = set(comp)
            for (l, x, y) in raw:
                pts.add(snap(l, x, y))
            for t in tracks:
                l = self.lidx[t.layer]
                for (x, y) in ((t.x1, t.y1), (t.x2, t.y2)):
                    if (l,) + g.to_cell(x, y) in comp_set:
                        pts.add((l, x, y))
            out.append(sorted(pts))
        return out

    def _snapper(self, net: int):
        """A function moving (layer, x, y) onto the nearest via centre, track end or track centreline of the
        net within a cell of it, and the net's tracks on the routed layers."""
        g = self.g
        tracks = [t for t in self.b.tracks if t.net == net and t.layer in self.lidx]
        vias = [v for v in self.b.vias if v.net == net]

        def snap(l, x, y):
            for v in vias:
                if self.layers[l] in v.layers and math.hypot(v.x - x, v.y - y) <= v.size / 2 + g.pitch:
                    return (l, v.x, v.y)
            best = None
            for t in tracks:
                if self.lidx[t.layer] != l:
                    continue
                for (ex, ey) in ((t.x1, t.y1), (t.x2, t.y2)):
                    d = math.hypot(ex - x, ey - y)
                    if d <= t.width / 2 + g.pitch and (best is None or d < best[0]):
                        best = (d, ex, ey)
                if best is not None:
                    continue
                d = _seg_dist(x, y, x, y, t.x1, t.y1, t.x2, t.y2)
                if d <= t.width / 2 + g.pitch and (best is None or d < best[0]):
                    dx, dy = t.x2 - t.x1, t.y2 - t.y1
                    tt = max(0.0, min(1.0, ((x - t.x1) * dx + (y - t.y1) * dy) / (dx * dx + dy * dy or 1.0)))
                    best = (d, t.x1 + tt * dx, t.y1 + tt * dy)
            return (l, best[1], best[2]) if best is not None else (l, x, y)
        return snap, tracks

    # ------------------------------------------------------------------ via lattice
    def _via_ok(self, net: int, c: RouteClass) -> np.ndarray:
        bad = ((c.vl != FREE) & (c.vl != net)).any(axis=0) | c.edge_v
        bad |= ((c.vr != FREE) & (c.vr != net)).any(axis=0)
        return ~bad

    # ------------------------------------------------------------------ pour crossing cost
    def _zone_factor(self, l: int, x: float, y: float, X: np.ndarray, Y: np.ndarray, net: int) -> np.ndarray:
        """1 + the mean pour-crossing weight along each candidate segment (another net's pour
        costs zone_cost per mm for a plane, zone_cost_local for a small pour), sampled every 0.5 mm. A net class
        listed in zone_cost_class has its pour costs scaled by that factor."""
        g = self.gr.g
        zo, zw = self.gr.zone_owner[l], self.gr.zone_w[l]
        if not zw.any():
            return np.ones(len(X))
        f = self.gr.class_factor(net)
        if f <= 0:
            return np.ones(len(X))
        n = 12
        t = (np.arange(n) + 0.5) / n
        sx = x + (X[:, None] - x) * t[None, :]
        sy = y + (Y[:, None] - y) * t[None, :]
        i = np.clip(np.rint((sx - g.x0) / g.pitch).astype(np.int64), 0, g.nx - 1)
        j = np.clip(np.rint((sy - g.y0) / g.pitch).astype(np.int64), 0, g.ny - 1)
        own = zo[j, i]
        w = np.where((own != FREE) & (own != net), zw[j, i], 0.0)
        zd = self.gr.zone_dir[l]
        if zd.any():
            # a pour with a flow direction: running along its current is cheap, cutting across it is not
            dx, dy = X - x, Y - y
            l2 = np.maximum(dx * dx + dy * dy, 1e-12)
            ux2 = (dx * dx / l2)[:, None]
            uy2 = 1.0 - ux2
            fp = self.o.zone_flow_cost
            d = zd[j, i]
            w = w * np.where(d == 1, fp * ux2 + uy2, np.where(d == 2, ux2 + fp * uy2, 1.0))
        return 1.0 + f * w.mean(axis=1)

    # ------------------------------------------------------------------ search
    def _route_net(self, net: int) -> NetRoute:
        w, cl, vd, vdr = self.net_params(net)
        c = self.gr.class_of[net]
        r = NetRoute(net)
        r.params = (w, cl, vd, vdr)
        r.via_layers = (self.layers[0], self.layers[-1])
        comps = self._net_points(net)
        if len(comps) < 2:
            return r
        obs = self._class_obstacles(c)
        via_ok = self._via_ok(net, c)
        neck_cls = self.gr.neck_of.get(net)
        neck = None
        name = self.b.net_name(net)
        comps.sort(key=len, reverse=True)
        tree = set(comps[0])
        others = comps[1:]
        labels = self.gr._labels
        while others:
            targets = {p for comp in others for p in comp}
            where = {(l, round(x, 4), round(y, 4)): i for i, comp in enumerate(others) for (l, x, y) in comp}
            use_obs, width = obs, w
            path = self._astar(net, c, obs, via_ok, tree, targets)
            if path is None and neck_cls is not None:
                # the full width cannot leave or reach a pad cleanly (a header pin, a pad the fan-out found no room
                # for): this one connection goes at the narrower escape width
                if neck is None:
                    neck = (self._class_obstacles(neck_cls), self._via_ok(net, neck_cls))
                use_obs, width = neck[0], neck_cls.width
                path = self._astar(net, neck_cls, neck[0], neck[1], tree, targets)
            if path is None:
                what = sorted({labels.get((l,) + self.g.to_cell(x, y), '') for (l, x, y) in targets} - {''})[:6]
                self.say(f'  {name}: no path for {len(others)} remaining connection(s) ({", ".join(what) or "copper"})')
                r.complete = False
                r.unreached = sorted(targets)
                break
            reached = others.pop(where[path[-1]])
            n_vias = len(r.vias)
            new_pts = self._emit(r, path, use_obs, net, width)
            for (vx_, vy_) in r.vias[n_vias:]:
                # no later via of this net may overlap this one (hole to hole)
                j0, i0, m = circle_mask(self.g, vx_, vy_, vd + cl)
                if m is not None:
                    win = via_ok[j0:j0 + m.shape[0], i0:i0 + m.shape[1]]
                    win[m[:win.shape[0], :win.shape[1]]] = False
                if neck is not None:
                    win2 = neck[1][j0:j0 + m.shape[0], i0:i0 + m.shape[1]]
                    win2[m[:win2.shape[0], :win2.shape[1]]] = False
            tree |= set(reached)
            tree |= new_pts
        return r

    def _astar(self, net, c, obs, via_ok, sources, targets):
        """A* over the implicit visibility graph. From each point the candidates are the nearest
        obstacle corners, the nearest legal via spots and the nearest targets on that layer."""
        L = self.L
        K_V, K_VIA, K_T = self.o.shape_corners, self.o.shape_vias, 24
        W = self.o.shape_weight
        lc = self.gr.layer_cost
        tx = np.array([p[1] for p in targets]); ty = np.array([p[2] for p in targets]); tl = np.array([p[0] for p in targets])
        tset = set(targets)
        via_cost = self.o.via_cost
        g = self.g

        def key(l, x, y):
            return (l, round(x, 4), round(y, 4))

        gscore = {}
        parent = {}
        heap = []
        for (l, x, y) in sources:
            if obs[l].contains(x, y, net) >= 0:
                continue
            k = key(l, x, y)
            gscore[k] = 0.0
            parent[k] = None
            heapq.heappush(heap, (W * float(np.hypot(tx - x, ty - y).min()), l, x, y))
        if not heap:
            return None
        closed = set()
        expansions = 0
        deadline = time.time() + self.o.shape_time
        verts = [obs[l].vertices() for l in range(L)]
        pnets = [np.array(obs[l].poly_net) for l in range(L)]
        while heap:
            f, l, x, y = heapq.heappop(heap)
            k = key(l, x, y)
            if k in closed:
                continue
            closed.add(k)
            if (l, x, y) in tset:
                path = []
                while k is not None:
                    path.append(k)
                    k = parent[k]
                path.reverse()
                return path
            expansions += 1
            if expansions > self.o.shape_expansions or (expansions % 20 == 0 and time.time() > deadline):
                return None     # a connection that cannot be made would otherwise search for an hour
            gc = gscore[k]
            cx, cy = [], []
            # targets on this layer, nearest first
            m = tl == l
            if m.any():
                ttx, tty = tx[m], ty[m]
                if len(ttx) > K_T:
                    sel = np.argsort(np.hypot(ttx - x, tty - y))[:K_T]
                    ttx, tty = ttx[sel], tty[sel]
                cx.append(ttx); cy.append(tty)
            # obstacle corners on this layer: not our own net's, and only tangent ones (the line from
            # here must leave both neighbouring edges on the same side, else the corner is no use)
            vx, vy, vp, vi_, pvx, pvy, nvx, nvy = verts[l]
            near = obs[l].vertices_near(x, y, 4 * K_V)
            if len(near):
                vx_, vy_ = vx[near], vy[near]
                dx, dy = vx_ - x, vy_ - y
                s1 = dx * (pvy[near] - y) - dy * (pvx[near] - x)
                s2 = dx * (nvy[near] - y) - dy * (nvx[near] - x)
                keep = (pnets[l][vp[near]] != net) & (s1 * s2 >= 0)
                dd = np.where(keep, np.hypot(dx, dy), np.inf)
                if len(dd) > K_V:
                    sel = np.argpartition(dd, K_V)[:K_V]
                else:
                    sel = np.arange(len(dd))
                sel = sel[np.isfinite(dd[sel])]
                cx.append(vx_[sel]); cy.append(vy_[sel])
            n_plain = sum(len(a) for a in cx)
            # via spots: the nearest legal lattice points, from a window that grows if it is empty
            if L > 1:
                for Rw in (3.0, 8.0, 20.0):
                    j0, i0 = g.to_cell(x - Rw, y - Rw); j1, i1 = g.to_cell(x + Rw, y + Rw)
                    j0, i0 = max(j0, 0), max(i0, 0); j1, i1 = min(j1 + 1, g.ny), min(i1 + 1, g.nx)
                    if j1 <= j0 or i1 <= i0:
                        continue
                    jj, ii = np.nonzero(via_ok[j0:j1, i0:i1])
                    if len(jj) >= K_VIA or Rw >= 20.0:
                        break
                if len(jj):
                    px = g.x0 + (ii + i0) * g.pitch; py = g.y0 + (jj + j0) * g.pitch
                    if len(px) > K_VIA:
                        sel = np.argpartition(np.hypot(px - x, py - y), K_VIA)[:K_VIA]
                        px, py = px[sel], py[sel]
                    cx.append(px); cy.append(py)
            if not cx:
                continue
            X = np.concatenate(cx); Y = np.concatenate(cy)
            same = (np.abs(X - x) < 1e-6) & (np.abs(Y - y) < 1e-6)
            dist = np.hypot(X - x, Y - y)
            # test in distance bands so near candidates are checked against few edges
            blocked = np.zeros(len(X), dtype=bool)
            order = np.argsort(dist)
            for band in np.array_split(order, max(1, min(4, len(order) // 40))):
                if len(band):
                    blocked[band] = obs[l].blocked_many(x, y, X[band], Y[band], net)
            blocked |= same
            zf = self._zone_factor(l, x, y, X, Y, net)
            for q in np.nonzero(~blocked)[0]:
                qx, qy = float(X[q]), float(Y[q])
                if q < n_plain:
                    nk = key(l, qx, qy)
                    if nk in closed:
                        continue
                    ng = gc + float(dist[q]) * lc[l] * float(zf[q])
                    if ng < gscore.get(nk, INF):
                        gscore[nk] = ng; parent[nk] = k
                        heapq.heappush(heap, (ng + W * float(np.hypot(tx - qx, ty - qy).min()), l, qx, qy))
                else:
                    # a via spot: first the track to it on this layer, then the layer change
                    hq = W * float(np.hypot(tx - qx, ty - qy).min())
                    here = key(l, qx, qy)
                    ng = gc + float(dist[q]) * lc[l] * float(zf[q])
                    if ng < gscore.get(here, INF):
                        gscore[here] = ng; parent[here] = k     # a waypoint for the path, not a state to expand
                    base = ng + via_cost
                    for l2 in range(L):
                        if l2 == l:
                            continue
                        nk = key(l2, qx, qy)
                        if nk in closed:
                            continue
                        if base < gscore.get(nk, INF):
                            gscore[nk] = base; parent[nk] = here
                            heapq.heappush(heap, (base + hq, l2, qx, qy))
        return None

    def _emit(self, r: NetRoute, path, obs, net, w) -> set:
        """Path of (layer, x, y) -> segments and vias, after pulling each run straight."""
        runs = []
        for (l, x, y) in path:
            if runs and runs[-1][0] == l:
                runs[-1][1].append((x, y))
            else:
                runs.append((l, [(x, y)]))
        new_pts = set()
        for k, (l, pts) in enumerate(runs):
            o = obs[l]
            def clear(x1, y1, x2, y2, _o=o):
                return not _o.blocked(x1, y1, x2, y2, net)
            pts = self._pull(pts, lambda a, b: clear(a[0], a[1], b[0], b[1]))
            if self.o.angles in ('45', '90'):
                pts = rectify(pts, self.o.angles, clear)
            layer = self.layers[l]
            for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
                if math.hypot(x2 - x1, y2 - y1) < 1e-6:
                    continue
                r.segments.append((layer, x1, y1, x2, y2, w))
                r.length += math.hypot(x2 - x1, y2 - y1)
                new_pts.add((l, x1, y1)); new_pts.add((l, x2, y2)); new_pts.add((l, (x1 + x2) / 2, (y1 + y2) / 2))
            if k < len(runs) - 1:
                x, y = pts[-1]
                r.vias.append((x, y))
                for l2 in range(self.L):
                    new_pts.add((l2, x, y))
        return new_pts

    @staticmethod
    def _pull(pts, clear):
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        i = 0
        n = len(pts)
        while i < n - 1:
            j = n - 1
            while j > i + 1 and not clear(pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    # ------------------------------------------------------------------ passes
    def run(self):
        t0 = time.time()
        order = self.gr._order(self.nets)
        self.say(f'shape engine: {self.L} layer(s) {", ".join(self.layers)}, {len(self.gr.classes)} route class(es), '
                 f'via lattice {self.o.via_pitch} mm')
        for n in order:
            r = self._route_net(n)
            if r.segments or r.complete:
                self.routes[n] = r
                self._paint_route(r)
        failed = [n for n in self.nets if n not in self.routes or not self.routes[n].complete]
        t1 = time.time()
        self.say(f'  pass 1 done in {t1 - t0:.1f} s: {len(failed)} incomplete')
        budget = self.o.retry_time * (t1 - t0)
        out_of_time = False
        # rip-up and retry: free the area around what a failed net could not reach, route it first, then put
        # the others back. A try that does not pay off is undone completely, the failed net's earlier partial
        # route included: what it did manage to connect is never thrown away.
        for p in range(2, self.o.passes + 1):
            if not failed or out_of_time:
                break
            tp = time.time()
            before = len(failed)
            for n in list(failed):
                if time.time() - t1 > budget:
                    self.say(f'  retry time used up ({budget:.0f} s, {self.o.retry_time:g} x pass 1): stopping with what there is')
                    out_of_time = True
                    break
                old = self.routes.get(n)
                victims = self._blockers(n)
                if not victims:        # nothing in the way to pull up: the same search would fail the same way
                    continue
                tn = time.time()
                saved = {v: self.routes[v] for v in victims if v in self.routes}
                for v in victims:
                    self.routes.pop(v, None)
                self.routes.pop(n, None)
                self._rebuild()
                r = self._route_net(n)
                if r.complete:
                    self.routes[n] = r
                    self._paint_route(r)
                    lost = []
                    for v in victims:
                        rv = self._route_net(v)
                        if rv.complete:
                            self.routes[v] = rv
                            self._paint_route(rv)
                        else:
                            lost.append(v)
                    if not lost:
                        self.say(f'  {self.b.net_name(n)}: routed after pulling up {", ".join(self.b.net_name(v) for v in victims)} '
                                 f'({time.time() - tn:.1f} s)')
                        continue
                    # no net gain: put things back as they were
                    self.routes.pop(n, None)
                    for v in lost:
                        self.routes.pop(v, None)
                    self.say(f'  {self.b.net_name(n)}: routed, but {", ".join(self.b.net_name(v) for v in lost)} '
                             f'then did not; undone ({time.time() - tn:.1f} s)')
                else:
                    self.say(f'  {self.b.net_name(n)}: still no path with {", ".join(self.b.net_name(v) for v in victims)} '
                             f'pulled up ({time.time() - tn:.1f} s)')
                self.routes.update(saved)
                if old is not None:
                    self.routes[n] = old
                self._rebuild()
            failed = [n for n in self.nets if n not in self.routes or not self.routes[n].complete]
            self.say(f'  pass {p} done in {time.time() - tp:.1f} s: {len(failed)} incomplete')
            if len(failed) >= before:
                break
        self.unrouted = failed
        self.gr.routes = self.routes
        conflicts = self.gr._conflicts()
        if conflicts:
            self.say(f'  WARNING: {len(conflicts)} net(s) collide: ' + ', '.join(self.b.net_name(n) for n in conflicts))
        self.say(f'finished in {time.time() - t0:.1f} s: {len(self.nets) - len(self.unrouted)}/{len(self.nets)} nets routed, '
                 f'{sum(len(r.vias) for r in self.routes.values())} vias, '
                 f'{sum(r.length for r in self.routes.values()):.0f} mm of track')
        if self.unrouted:
            self.say('unrouted: ' + ', '.join(self.b.net_name(n) for n in self.unrouted))

    def _blockers(self, net: int, near: float = 2.0, most: int = 8, big: int = 16) -> list[int]:
        """Routed nets in the way of this one: those with copper within `near` of a point it could not
        reach, or of the straight line from there to the nearest point it did reach. The nearest `most`
        of them, closest first. Pulling up only these keeps the retry local, so the nets put back
        afterwards nearly always route again and the pass stays quick. With nothing recorded about the
        failure (the net never routed at all), the lines between its pads stand in.

        A net with a pour, or one of more than `big` pads, is never pulled up: routing it again costs
        minutes (a plane net can be a hundred pads), and its copper near the failure is rarely what is
        in the way, since a pour net's pads mostly join through the pour."""
        r = self.routes.get(net)
        pours = {z.net for z in self.b.zones if not z.is_keepout and z.net > 0}
        pads = {}
        for p in self.b.pads:
            pads[p.net] = pads.get(p.net, 0) + 1
        lines: list[tuple[float, float, float, float]] = []
        if r is not None and r.unreached:
            tree = [(x, y) for layer, x1, y1, x2, y2, w in r.segments for (x, y) in ((x1, y1), (x2, y2))]
            tree += [p for p in r.vias]
            seen = set()
            for (l, x, y) in r.unreached:
                k = (round(x, 2), round(y, 2))
                if k in seen:
                    continue
                seen.add(k)
                if tree:
                    tx, ty = min(tree, key=lambda q: math.hypot(q[0] - x, q[1] - y))
                else:
                    others = [(p.x, p.y) for p in self.b.pads if p.net == net and math.hypot(p.x - x, p.y - y) > 1e-3]
                    tx, ty = min(others, key=lambda q: math.hypot(q[0] - x, q[1] - y)) if others else (x, y)
                lines.append((x, y, tx, ty))
                lines.append((x, y, x, y))                       # the spot itself, hemmed in by its neighbours
        else:
            ps = [p for p in self.b.pads if p.net == net]
            lines = [(a.x, a.y, b.x, b.y) for a, b in zip(ps, ps[1:])]
        if not lines:
            return []
        dist: dict[int, float] = {}
        for n, rr in self.routes.items():
            if n == net or n in pours or pads.get(n, 0) > big:
                continue
            best = math.inf
            for (ax, ay, bx, by) in lines:
                for layer, x1, y1, x2, y2, ws in rr.segments:
                    best = min(best, _seg_dist(ax, ay, bx, by, x1, y1, x2, y2) - ws / 2)
                for (vx, vy) in rr.vias:
                    best = min(best, _seg_dist(ax, ay, bx, by, vx, vy, vx, vy) - rr.params[2] / 2)
            if best < near:
                dist[n] = best
        return sorted(sorted(dist), key=lambda n: dist[n])[:most]


def _area(poly) -> float:
    a = 0.0
    n = len(poly)
    for k in range(n):
        (x1, y1), (x2, y2) = poly[k], poly[(k + 1) % n]
        a += x1 * y2 - x2 * y1
    return a / 2
