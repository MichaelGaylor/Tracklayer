"""Write routed tracks back into the .kicad_pcb text.

New segments and vias are appended before the file's closing parenthesis, which every KiCad
version reads back without complaint. Nothing else in the file is touched, so hand-routed work,
zones and footprints survive byte for byte. With `replace_nets`, existing unlocked tracks and vias
of those nets are removed first.
"""
from __future__ import annotations

import math
import uuid

from .board import Board
from .sexp import fmt


def split_tees(routes) -> int:
    """Cut a segment where a track of its net ends part-way along it, so the end lands on a segment end.

    The routers start a later connection of a net from any point of the copper laid so far, the middle of a
    track included. KiCad only takes a track end that sits on another track's end, a pad or a via as joined,
    and reports the branch as dangling otherwise. Splitting the through track at the branch's end gives the
    same copper in a form KiCad reads as connected. Returns the number of segments split."""
    eps = 1e-4
    n = 0
    for r in routes.values():
        by_layer: dict[str, list] = {}
        for s in r.segments:
            by_layer.setdefault(s[0], []).append(s)
        out = []
        for layer, segs in by_layer.items():
            ends = {(round(x, 5), round(y, 5)) for s in segs for (x, y) in ((s[1], s[2]), (s[3], s[4]))}
            for s in segs:
                _, x1, y1, x2, y2, w = s
                dx, dy = x2 - x1, y2 - y1
                l2 = dx * dx + dy * dy
                cuts = []
                if l2 > 1e-12:
                    for (px, py) in ends:
                        if math.hypot(px - x1, py - y1) <= eps or math.hypot(px - x2, py - y2) <= eps:
                            continue
                        t = ((px - x1) * dx + (py - y1) * dy) / l2
                        if 0.0 < t < 1.0 and math.hypot(x1 + t * dx - px, y1 + t * dy - py) <= eps:
                            cuts.append((t, px, py))
                if not cuts:
                    out.append(s)
                    continue
                cuts.sort()
                ax, ay = x1, y1
                for t, px, py in cuts:
                    if math.hypot(px - ax, py - ay) > eps:
                        out.append((layer, ax, ay, px, py, w))
                        ax, ay = px, py
                if math.hypot(x2 - ax, y2 - ay) > eps:
                    out.append((layer, ax, ay, x2, y2, w))
                n += 1
        r.segments[:] = out
    return n


def write_board(board: Board, routes, remove=None, out_path: str | None = None) -> str:
    """`remove`: existing Track/Via objects (with their source spans) to delete from the file first."""
    split_tees(routes)
    text = board.text
    if remove:
        spans = [it.span for it in remove if it.span]
        for a, b in sorted(set(spans), reverse=True):
            # also eat the whitespace before the node so the file stays tidy
            while a > 0 and text[a - 1] in ' \t':
                a -= 1
            if a > 0 and text[a - 1] == '\n':
                a -= 1
            text = text[:a] + text[b:]
    end = text.rstrip().rfind(')')
    head, tail = text[:end], text[end:]
    lines = []
    for r in routes.values():
        w, _, vd, vdr = r.params
        net_s = f'(net "{board.net_name(r.net)}")' if board.nets_by_name else f'(net {r.net})'
        for layer, x1, y1, x2, y2, ws in r.segments:
            lines.append(f'\t(segment\n\t\t(start {fmt(x1)} {fmt(y1)})\n\t\t(end {fmt(x2)} {fmt(y2)})\n'
                         f'\t\t(width {fmt(ws)})\n\t\t(layer "{layer}")\n\t\t{net_s}\n\t\t(uuid "{uuid.uuid4()}")\n\t)')
        for x, y in r.vias:
            lays = ' '.join(f'"{l}"' for l in (r.via_layers or ('F.Cu', 'B.Cu')))
            lines.append(f'\t(via\n\t\t(at {fmt(x)} {fmt(y)})\n\t\t(size {fmt(vd)})\n\t\t(drill {fmt(vdr)})\n'
                         f'\t\t(layers {lays})\n\t\t{net_s}\n\t\t(uuid "{uuid.uuid4()}")\n\t)')
    if lines:
        if not head.endswith('\n'):
            head += '\n'
        head += '\n'.join(lines) + '\n'
    out = head + tail
    if out_path:
        with open(out_path, 'w', encoding='utf-8', newline='\n') as f:
            f.write(out)
    return out
