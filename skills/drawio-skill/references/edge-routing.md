# Edge routing (`scripts/edgeroute.py`)

Read this when an edge crosses a shape it has nothing to do with, when several
arrows render as one line, or when you want to know why the router left a
diagram alone.

`edgeroute.py` runs as **workflow step 3, on every generated diagram**, between
generation and `validate.py`. You do not need to decide when to use it; you do
need to know what it will and will not do.

## Why this exists

draw.io auto-routes an edge as a straight line from shape to shape. That line
crosses whatever is in the way, and two edges between the same tiers land on top
of each other.

Nothing in the CLI fixes it:

- Every `--layout` preset is an ELK **node** layout — it re-places vertices,
  which is not what you want once placement is already good.
- draw.io's obstacle-avoiding router is **editor-side only**; it does not run
  during a headless export.
- `--layout libavoid` does not exist. It was documented once and removed in #98.

`edgeports.py` (#100) shipped as the partial answer: it spreads edge ends over a
shape's perimeter so they stop stacking *at the boundary*. It is a port
assigner, not a router — it does nothing about the rest of the run.
`edgeroute.py` is the other half.

**Do not run `edgeports.py` as well.** `edgeroute.py` assigns ports internally,
over just the edges it routes. Running both makes them fight.

## How it routes

1. **Obstacles** are the **leaf vertices**. Containers and swimlanes stay
   traversable — an edge legitimately crosses a lane, and treating containers as
   solid would make most cross-functional diagrams unroutable. An edge's own
   endpoints are not obstacles to itself.

   `--margin` (default 10, the placement grid) controls corridor **placement**:
   lattice lines sit that far outside every shape, so a chosen corridor keeps
   that clearance. **Blocking** is separate and inflates by only a hair, enough
   to stop a route running *flush along* a border. That distinction is
   deliberate — inflating the blocking test by the full margin sounds stricter
   but swallows the margin-offset corridors themselves, and dense diagrams
   (the repo's own `demo-erd.drawio`) then stop routing at all.

2. **The lattice** is a Hanan grid: candidate x-coordinates are every obstacle's
   inflated left and right edges plus the port positions; y likewise. It is
   derived from the drawing, so **there is no resolution constant to tune** — a
   fixed grid would be too coarse to find real gaps on one diagram and too fine
   to search on another.

3. **The search** is A\* per edge, cost = length + a turn penalty + a congestion
   penalty for corridors an earlier edge already claimed. Turn penalty keeps
   routes few-bend and readable. **The congestion penalty is what stops edges
   overlapping** — the second edge down a corridor pays, so it shifts one
   lattice line over. Edges route in a deterministic order, and congestion is
   seeded from any hand-routed edges already present.

4. **Emission** collapses each path to its corners and writes them as
   `<Array as="points">` in the edge's **parent** coordinate system, which is
   where draw.io stores waypoints. Chains are axis-aligned end to end, ports
   included — that is what makes `validate.py`'s straight-segment model match
   what draw.io actually draws.

Waypoints are followed **literally** by draw.io's orthogonal connector, even
when the first move runs backwards past the shape the edge leaves. Verified
against draw.io 31.1.8: an edge with `exitX=1` on a shape at `(200,100,80,40)`
and a first waypoint at `(100,120)` renders
`(280,120) → (100,120) → (100,320) → (280,320)` — exactly the straight segments
`validate.py` models, with no stub or hook inserted. The pinned port constrains
where the line *attaches*, not the direction it leaves in.

A corner-free route still emits its **midpoint**. This looks redundant and is
not: `validate.edge_route()` returns `None` for an edge with no waypoints, so a
waypoint-less straight edge would be routed but invisible to the linter.

## The accept-or-revert guard

Because the pass runs on every diagram, it verifies itself rather than being
trusted.

It measures defects two ways with `validate.py` — once on the routed result,
once on a straight-line model of the same edges — and **keeps the routing only
if the count strictly drops** and no edge crosses a shape. Otherwise it undoes
every waypoint *and* every port pin and reports a no-op.

Consequences worth internalising:

- **A clean diagram is left alone.** Nothing to improve means no change.
- **The worst case is a no-op**, never a worse diagram.
- **A "0 edges routed" report is a valid outcome**, not a failure. Do not retry
  with different flags hoping for a different answer; the geometry decided it.

## What it will not do

- **It will not move nodes.** Placement stays `autolayout.py`'s job. If a
  diagram is too tight to route, widen the spacing there.
- **It will not eliminate all crossings.** Some graphs are not planar — two
  sources each talking to two backends must cross somewhere. Crossings are
  minimised and priced, not removed. `validate.py` will still report the
  irreducible ones, and that is correct.
- **It will not touch edges you waypointed by hand.** Those are excluded from
  routing *and* from port assignment.
- **It will not route every edge.** An edge whose search hits the per-edge cap,
  or whose endpoints cannot be resolved, is left auto-routed and counted by
  reason in the report. Read the report rather than assuming full coverage. On
  a large, scattered diagram (~90 shapes) a substantial fraction can hit the cap
  — the pass still improves what it can and reports the rest.
- **It will not re-route existing waypoints unless asked.** See `--reroute`.

## Reading the report

```
  defects: straight=7 routed=3 -> accepted
6 edge(s) routed -> arch.drawio (1 already routed)
```

`straight` is what the same edges would score unrouted; `routed` is what they
score now. `accepted` means the routing was kept. The trailing parenthesis
counts skips by reason.

## Known limitation

Obstacle identity is **structural, not typed**: a vertex counts as an obstacle
only while it has no children. Give a shape a decorator, badge, or nested label
cell and it stops being a leaf, so the router will happily route through it.

This mirrors `validate.py`'s existing leaf semantics exactly, so the router and
the linter always agree with each other. Fixing it properly means typed obstacle
classification in both files.

## `--reroute`, and the autolayout interaction

By default an edge that already carries waypoints is skipped, which is what
protects hand-tuned geometry.

That default is wrong immediately after a generator. **`autolayout.py` writes
`<Array as="points">` for every edge Graphviz gives an interior bend** — that
is, precisely the edges most likely to be crossing something. Left to the
default, this pass would skip all of them and route only the straight ones.

So: **use `--reroute` when the diagram was just produced by a generator**
(`autolayout.py`, the importers, `c4.py`), where nothing is hand-tuned and
everything is fair game. Omit it on a diagram a human has adjusted.

## Performance

Roughly a second on ordinary diagrams; about 6 s on a scattered 90-shape,
98-edge graph. The cost is in the A* obstacle checks, which are indexed per
lattice row/column and memoised across the whole page, so it scales with
lattice size rather than with shapes × expansions.

## Flags

| Flag | Effect |
|---|---|
| `-o PATH` | Write elsewhere (default: edit in place) |
| `--dry-run` | Report what would change, write nothing |
| `--reroute` | Also route edges that already carry waypoints — use right after a generator (see above) |
| `--margin N` | Corridor placement clearance (default 10). Raise it for more breathing room; lower it on dense diagrams where routes cannot find a corridor |
