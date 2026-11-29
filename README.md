# Tracklayer

A grid autorouter for KiCad boards. Point it at a `.kicad_pcb`, it lays tracks and vias for
the unrouted nets and writes a copy of the board back with the routes added. Nothing else in
the file is touched: footprints, zones, text and the tracks you routed by hand stay exactly as
they were.

```
pip install .
tracklayer my-board.kicad_pcb --svg my-board.svg
```

That writes `my-board-routed.kicad_pcb` and a picture of the result. Open the routed board in
KiCad, refill the zones (B) and run DRC.

Tracklayer is pure Python with numpy. It does not need KiCad installed, so it runs anywhere,
including CI. It reads KiCad 7, 8, 9 and 10 board files, and the net classes from the project's
`.kicad_pro`.

## Two engines

**Shape** (the default) routes on exact geometry. Every piece of copper that is not the net
being routed becomes a polygon grown by the clearance plus half the track width, and tracks run
in straight lines from corner to corner of those polygons, so clearances are met exactly (to a
few microns, never a grid's worth) and tight escapes from fine-pitch pads just work. Tracks come
out at any angle. Vias sit on a fine lattice of spots that are legal on every layer.

**Grid** (`--engine grid`) is a raster A* with 45-degree output. It is faster on big sparse
boards and gives the classic look, at the price of a clearance margin tied to the grid pitch.

Both route every copper layer in the board's stack with through vias: two, four, six, as many
as the board has. Blind and buried vias are not supported.

## What it does

* **Net classes are honoured.** Track width, clearance, via size and drill come from each net's
  class in the `.kicad_pro`. `--width`, `--clearance`, `--via`, `--drill` override them for a run.
* **Fine-pitch parts are fanned out first.** Every SMD pad whose neighbour on the same footprint is
  too close for the net's width plus two clearances gets a stub at the neck width straight out from
  the pad, ending in a via, staggered along the row so the vias fit. The nets then route from the
  vias, so a wide supply track can never wall in the pins beside it. `--no-fanout` turns it off.
  After routing, the fan-out copper the router did not use is taken back: a via nothing reaches on
  another layer, a stub the net left some other way, a spur that ran to a via now gone. Nothing is
  removed that joins two things of the net, on finished and unfinished nets alike, so no stub ends or
  lone vias are left for KiCad's DRC to report.
  Every connection is routed at its class width; only one that cannot leave or reach a pad at that
  width (a header pin, a pad the fan-out found no room for) drops to the neck width.
* **Pours can say which way their current runs.** Name a power pour `PGND flow x` (or `flow y`) and a
  track of another net pays a tenth of the pour cost for running along it and the full cost for cutting
  across it (`--zone-flow-cost`). A gate drive can follow its switching cell's band instead of slicing it.
* **Rule areas can be class-selective.** Name a rule area `keepout classes: Default, Ground` and only
  those net classes stay out of it, even with KiCad's own track restriction left off; the other
  classes route through, and their vias stay out too (the net whose pour the area sits on may still
  via into its own copper). Useful for keeping signals off the layer next to a switching pour while
  the gate-drive nets that live there still reach their FETs. Pair it with a custom DRC rule
  (`A.intersectsArea('name*') && A.NetClass == 'Default'`, constraint `disallow track`) so KiCad
  checks the same thing.
* **Existing copper is respected.** Pads, hand-routed tracks, vias, keep-out areas and copper
  graphics are obstacles with the right clearance. Tracks and vias already on a net count as
  part of it, so you can hand-route the critical nets first, lock them, and let Tracklayer do
  the rest. `--replace` removes the unlocked tracks of the routed nets first.
* **Pours are understood.** A pad that sits inside a pour of its own net is taken as connected.
  Pads of a pour net that lie outside it are routed to the nearest copper of that net, or to a
  point deep inside the pour, with a via if the pour is on another layer. Other nets' tracks
  may cross a pour, at a cost that is small for a plane-sized pour and high for a small one, so
  the local copper islands you drew are left whole where possible.
* **Rip-up and reroute.** Pass one routes every net with earlier routes as hard obstacles. Nets
  that fail are rerouted in later passes with collisions allowed at a rising price, so the nets
  in the way get moved. Anything still colliding at the end is dropped and reported rather than
  written out wrong.
* **Clean geometry.** Routes are smoothed into 45-degree segments (`--angles any` for
  free-angle, `--angles 90` for orthogonal). Track ends land on pad centres.
* **Neck-down.** When a wide net cannot leave a small pad at its full width without breaking
  clearance, that connection is laid at the Default class width instead (`--neck` to choose).
* **Any number of copper layers** with through vias. Multilayer boards are routed on every
  copper layer in the stack, or on the ones you name with `--layers F.Cu,B.Cu`.

## Inside KiCad

There is a plugin for the PCB editor: a dialog with the main options, a live log, and the
result added straight to the open board as one change (so Undo takes it back), with the zones
refilled afterwards. It comes in two flavours in the same package: the **API plugin** for
KiCad 9 and later (the open board is fetched and the tracks pushed back over KiCad's IPC API;
enable it once under Preferences > Plugins > Enable KiCad API, and the first run sets up its
Python environment), and the **classic plugin** for KiCad 8 to 10, which the KiCad team is
retiring in version 11. The API plugin appears as a toolbar button (the red and blue tracks icon)
and the classic one under Tools > External Plugins as "Tracklayer autoroute (classic)"; use the
API one where you have it. KiCad 10.0.0 to 10.0.6 crash on the first board write a plugin makes while the
Schematic Editor is open in the same session (KiCad bug 24966, fixed in 10.0.7): on those versions the API
plugin refuses to route until the Schematic Editor is closed. Install it with

```
python install_kicad_plugin.py
```

which copies the plugin and the router into KiCad's user plugin folder for every KiCad version
it finds under Documents/KiCad (pass `--dir` for another folder). Or take the package zip from
the [releases page](https://github.com/MichaelGaylor/Tracklayer/releases) and use
Plugin and Content Manager > Install from File. (`pcm/SUBMIT.md` has the steps for the PCM listing.) Then in the PCB editor use
Tools > External Plugins > Tracklayer autoroute, or the toolbar button. Hand-route and lock
anything critical first; the plugin keeps existing tracks and routes the rest.

## Options worth knowing

| Option | Default | What it does |
| --- | --- | --- |
| `--engine` | shape | `shape` or `grid`, see above. |
| `--pitch` | 0.2 mm | Grid engine: grid pitch. Smaller is slower and finds narrower gaps. |
| `--via-pitch` | 0.25 mm | Shape engine: spacing of the candidate via spots. |
| `--passes` | 8 | Retry passes: each one pulls up the tracks in the way of a failed net and tries again. |
| `--search-time` | 30 | Shape engine: seconds one connection may be searched for. A pin nothing can reach is given up at this point instead of after the whole expansion budget. |
| `--retry-time` | 1 | Shape engine: the retry passes together get this many times the first pass's time, then the router stops with what it has. |
| `--via-cost` | 4 mm | What a via is worth in mm of track: the router only drops one when the alternative is that much longer. Raise it for fewer vias. |
| `--bend-cost` | 0.3 mm | What a corner is worth in mm of track: the router goes that much further to save a corner. |
| `--zone-cost` | 0.3 | Extra cost factor for crossing a plane-sized pour of another net (both engines). |
| `--zone-cost-local` | 2.5 | The same for a small pour. |
| `--zone-flow-cost` | 0.1 | What a track pays, as a fraction of the pour cost, for running along a pour named `flow x` / `flow y`. |
| `--zone-cost-class Gate=0.2` | 1 | Scale the pour costs for one net class. Gate drives live inside a switching cell and have to run along its pours; at the full cost the search gives up before it finds the way through. Repeatable. |
| `--layer-cost F.Cu=1.6` | 1 | A track on that layer counts as 1.6 times its length, so long runs move to the other layers while short hops to pads stay. Repeatable. |
| `--nets A B*` | all | Route only nets matching the patterns. `--exclude` does the opposite. |
| `--no-zone-nets` | | Do not route nets that have pours at all. |
| `--pour-obstacle FRAC` | off | Pours covering less than FRAC of the board are hard obstacles for other nets. |
| `--via-in-pad` | | Allow vias inside SMD pads of the same net. |
| `--in-place` | | Write the routes into the input file instead of a copy. |

## How the grid engine works

The board is rasterised onto a square grid, one plane per copper layer. For every route class
(track width, clearance, via size) each cell records which net's copper, grown by the clearance
a track of that class needs, covers it. A track of net *n* may use a cell only if nobody else
does. Each net is then routed as a tree: its connected pieces of copper are joined one at a time
by a multi-source A* search with eight neighbours per layer and vias between layers. Finished
routes are smoothed, checked again against the same rasters, and painted back in as obstacles.

In the grid engine, because the check is done at cell centres, every clearance carries a small safety margin of
0.71 times the grid pitch (0.14 mm at the default pitch). That makes the result conservative:
KiCad's DRC should never complain, but a gap only just wide enough for a track will be refused
at the default pitch. Use `--pitch 0.1` for boards with SOIC or finer pitch parts, or when a
net class asks for a clearance much larger than the gaps between the pads it has to reach; it
takes about four times longer. `--margin` sets the margin directly if you know what you are doing.

A note on net classes: KiCad applies the larger of the two nets' clearances between any two
items. A class with a 0.4 mm clearance can therefore never be routed into a 2.54 mm header pin
whose neighbours are 0.84 mm away, by this router or by hand, because the track would sit
closer than 0.4 mm to the next pin. Tracklayer reports such nets by pad name instead of
guessing.

## Limits, honestly

The shape engine works on the real outlines of pads, tracks, vias and pours, at any angle, on
any number of copper layers with through vias, so clearances come out exact and fine-pitch
escapes are no harder than anything else. The grid engine is the older, faster, coarser one.
Neither is push-and-shove: a net that cannot get through is retried after the tracks in its
way are pulled up and rerouted, and a net that still cannot get through is reported by name
and left for you rather than guessed at. It does not do differential pairs, length matching,
blind or buried vias, or custom-shaped pads (those are treated as their bounding rectangle).
It has been used on a 200 x 130 mm two-layer power board with 55 nets, which the grid engine
routes in about a minute and a half with zero DRC violations, and on a 170 x 105 mm four-layer
switching power board with 67 nets, 100 A copper, directional pours and class-selective
keep-outs, which the shape engine routes in about half an hour, also with zero DRC violations.

## Development

```
python -m pytest tests
python -m tracklayer path/to/board.kicad_pcb --svg out.svg
```

The tests build tiny boards in KiCad's own text format and check clearances on the result.

## About

Tracklayer is made by [Tiggy Engineering](https://www.tiggyengineering.com), Mike Gaylor's
workshop: CNC, electronics and the odd EDM tap burner. It is free and MIT licensed. If it saves
you an evening, have a look at what we make and sell on the website, or [buy us a beer through GitHub Sponsors](https://github.com/sponsors/MichaelGaylor).
Bug reports and boards it gets wrong are welcome in the issues.
