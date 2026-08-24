#!/usr/bin/env python3
"""Route edges around shapes in an existing .drawio file.

``edgeports.py`` spreads edge ends over a shape's perimeter, but it is a port
assigner, not a router: once a line leaves the shape it is still draw.io's
straight auto-route, which happily crosses unrelated boxes and stacks on top of
other edges. No draw.io CLI flag fixes this — every ``--layout`` preset is an
ELK *node* layout that re-places vertices, and the obstacle-avoiding router is
editor-side only.

This pass computes the paths and pins them as ``<Array as="points">``:

1. Obstacles are the **leaf vertices** (containers/swimlanes stay traversable —
   an edge legitimately crosses a lane). Routes never run flush along a shape's
   border, and corridors are placed ``--margin`` clear of every shape.
2. Candidate coordinates come from the inflated obstacle boundaries plus each
   edge's port positions, so the lattice is derived from the drawing rather
   than from a fixed grid resolution. Nothing to tune per diagram.
3. Each edge is routed with A* over that lattice, paying a penalty for turns
   (few-bend routes read better) and for corridors already claimed by an
   earlier edge. That congestion term is what stops edges stacking.
4. Routes are emitted as axis-aligned waypoint chains in the edge's parent
   coordinate system, which is where draw.io stores them.

Every route is then re-checked with ``validate.py``, and the whole pass reverts
unless it strictly reduces defects — so on a diagram it cannot improve it is a
no-op rather than a regression.

By default, edges that already carry waypoints are left completely alone, so
hand-tuned geometry survives. Pass ``--reroute`` to route them too: generators
such as ``autolayout.py`` emit waypoints for exactly the bent edges, so without
it the pass skips the edges most likely to be crossing something.

Usage:
    python3 edgeroute.py diagram.drawio                 # in place
    python3 edgeroute.py diagram.drawio -o routed.drawio
    python3 edgeroute.py diagram.drawio --reroute       # after a generator
    python3 edgeroute.py diagram.drawio --dry-run       # report only
    python3 edgeroute.py diagram.drawio --margin 20
"""

import argparse
import heapq
import importlib.util
import os
import sys
import xml.etree.ElementTree as ET

_HERE = os.path.dirname(os.path.abspath(__file__))


def _load(name):
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(_HERE, name + ".py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


validate = _load("validate")
edgeports = _load("edgeports")

MARGIN = 10                 # matches the skill's 10px placement grid
BEND_PENALTY = 40.0         # a turn costs ~40px of length
CONGESTION_PENALTY = 200.0  # detour up to ~200px rather than share a corridor
MAX_EXPANSIONS = 20000      # per-edge A* cap; a default step must not hang
MAX_AXIS_COORDS = 400       # per-axis lattice ceiling before coarsening
_SEED_LATTICE_CAP = 40000   # skip congestion seeding on huge lattices
HUG_EPSILON = 1.0           # blocking inflation; see inflate()

# --------------------------------------------------------------- lattice ---

def _merge(values, max_axis, start_tol=MARGIN):
    """Sorted unique values, coarsened until at most ``max_axis`` remain.

    Tolerance starts at the placement grid and doubles. Doubling terminates
    because the canvas extent is finite: once the tolerance spans the whole
    extent every value collapses onto the first.
    """
    values = sorted(set(values))
    if len(values) <= max_axis:
        return values
    tol = float(start_tol)
    while True:
        out = [values[0]]
        for v in values[1:]:
            if v - out[-1] > tol:
                out.append(v)
        if len(out) <= max_axis:
            return out
        tol *= 2


def lattice_coords(obstacles, ports, margin=MARGIN, max_axis=MAX_AXIS_COORDS):
    """Candidate (xs, ys) for the routing lattice.

    ``obstacles`` are absolute (x, y, w, h) rects; ``ports`` are absolute
    (x, y) points that must be reachable, so they join the lattice too.
    """
    xs, ys = [], []
    for x, y, w, h in obstacles:
        xs += [x - margin, x + w + margin]
        ys += [y - margin, y + h + margin]
    for px, py in ports:
        xs.append(px)
        ys.append(py)
    return _merge(xs, max_axis), _merge(ys, max_axis)


def inflate(box, margin=HUG_EPSILON):
    """Grow a box for the *blocking* test.

    Two different jobs are easy to conflate here. Corridor **placement** is what
    ``--margin`` controls: lattice lines sit ``margin`` outside every shape, so
    a chosen corridor is that far clear. **Blocking** only has to stop a route
    running *flush along* a shape's border — which happens because port
    coordinates lie exactly on boundaries, so a lattice line can coincide with
    some unrelated shape's edge, and a segment collinear with a border is
    neither strictly inside nor a proper crossing.

    A hair of inflation is enough for that, and it is what we use. Inflating by
    the full ``margin`` instead sounds stricter but is counterproductive: it
    swallows the ``margin``-offset corridors themselves, and dense diagrams
    (the repo's own demo-erd) stop routing altogether.
    """
    x, y, w, h = box
    return (x - margin, y - margin, w + 2 * margin, h + 2 * margin)


def segment_blocked(p1, p2, boxes):
    """True if the segment enters any obstacle's interior.

    Running exactly along a boundary is allowed — that is the corridor the
    margin creates.
    """
    return any(validate.route_hits_rect([p1, p2], b) for b in boxes)


class Blocker:
    """Which obstacles block each lattice segment, computed once per diagram.

    A naive check tests every obstacle on every neighbour expansion, which is
    O(nodes x obstacles) and made this pass take over a minute on a 90-vertex
    diagram — unacceptable for something the workflow runs by default. Three
    things fix it:

    * **Index by axis.** A horizontal segment at ``ys[j]`` can only be blocked
      by a box whose y-range strictly contains that value, and there are only
      ``len(ys)`` distinct values — so candidates are precomputed once per row
      (and per column for vertical segments). The list is usually empty.
    * **Memoise across the whole page.** A* revisits a segment many times, and
      so does the next edge. What is cached is the *set of obstacle ids* that
      block a segment, not a yes/no — that answer is edge-independent, so one
      cache serves every edge.
    * **Subtract the edge's own endpoints at query time.** An edge may of course
      touch the shapes it connects, and that is the only per-edge difference.
    """

    def __init__(self, xs, ys, inflated):
        self.xs, self.ys = xs, ys
        items = list(inflated.items())
        self.rows = [[it for it in items if it[1][1] < y < it[1][1] + it[1][3]]
                     for y in ys]
        self.cols = [[it for it in items if it[1][0] < x < it[1][0] + it[1][2]]
                     for x in xs]
        self._memo = {}

    def blockers(self, i, j, ni, nj):
        key = (i, j, ni, nj) if (i, j) <= (ni, nj) else (ni, nj, i, j)
        hit = self._memo.get(key)
        if hit is None:
            candidates = self.rows[j] if j == nj else self.cols[i]
            p1 = (self.xs[i], self.ys[j])
            p2 = (self.xs[ni], self.ys[nj])
            hit = frozenset(vid for vid, box in candidates
                            if validate.route_hits_rect([p1, p2], box))
            self._memo[key] = hit
        return hit

    def for_edge(self, own):
        """A blocking predicate for an edge whose endpoints are ``own``."""
        def blocked(i, j, ni, nj):
            hit = self.blockers(i, j, ni, nj)
            return bool(hit) and not hit <= own
        return blocked


# ------------------------------------------------------------------ A* ---

def _segkey(a, b):
    return (a, b) if a <= b else (b, a)


def _astar(start, goal, xs, ys, blocked, usage, max_expansions=MAX_EXPANSIONS):
    """Index path [(i, j), ...] from start to goal, or None.

    State carries the arrival direction so a turn can be priced. The Manhattan
    heuristic stays admissible because bend and congestion penalties are
    non-negative additions to segment length.
    """
    xi = {v: i for i, v in enumerate(xs)}
    yi = {v: i for i, v in enumerate(ys)}
    if start[0] not in xi or start[1] not in yi:
        return None
    if goal[0] not in xi or goal[1] not in yi:
        return None
    s = (xi[start[0]], yi[start[1]])
    g = (xi[goal[0]], yi[goal[1]])
    if s == g:
        return [s]

    def h(i, j):
        return abs(xs[i] - xs[g[0]]) + abs(ys[j] - ys[g[1]])

    origin = (s[0], s[1], 0)      # direction 0 = none yet, 1 = horiz, 2 = vert
    best = {origin: 0.0}
    prev = {}
    pq = [(h(*s), 0.0, origin)]
    expanded = 0
    while pq:
        _, cost, state = heapq.heappop(pq)
        if cost > best.get(state, float("inf")):
            continue
        i, j, d = state
        if (i, j) == g:
            path, cur = [], state
            while True:
                path.append((cur[0], cur[1]))
                if cur == origin:
                    break
                cur = prev[cur]
            return list(reversed(path))
        expanded += 1
        if expanded > max_expansions:
            return None
        for di, dj, nd in ((1, 0, 1), (-1, 0, 1), (0, 1, 2), (0, -1, 2)):
            ni, nj = i + di, j + dj
            if not (0 <= ni < len(xs) and 0 <= nj < len(ys)):
                continue
            if blocked(i, j, ni, nj):
                continue
            step = abs(xs[ni] - xs[i]) + abs(ys[nj] - ys[j])
            c = (cost + step
                 + (BEND_PENALTY if d and d != nd else 0.0)
                 + CONGESTION_PENALTY * usage.get(_segkey((i, j), (ni, nj)), 0))
            nstate = (ni, nj, nd)
            if c < best.get(nstate, float("inf")):
                best[nstate] = c
                prev[nstate] = state
                heapq.heappush(pq, (c + h(ni, nj), c, nstate))
    return None


def _corners(points):
    """Interior points where the polyline changes axis."""
    out = []
    for prev, cur, nxt in zip(points, points[1:], points[2:]):
        a = 0 if abs(cur[0] - prev[0]) > 1e-9 else 1
        b = 0 if abs(nxt[0] - cur[0]) > 1e-9 else 1
        if a != b:
            out.append(cur)
    return out


# -------------------------------------------------------------- waypoints ---

def _set_waypoints(edge, pts):
    """Replace the edge's <Array as="points"> with pts (parent-relative)."""
    geo = edge.find("mxGeometry")
    if geo is None:
        geo = ET.SubElement(edge, "mxGeometry")
        geo.set("relative", "1")
        geo.set("as", "geometry")
    for arr in list(geo.findall("Array")):
        geo.remove(arr)
    if not pts:
        return
    arr = ET.SubElement(geo, "Array")
    arr.set("as", "points")
    for x, y in pts:
        p = ET.SubElement(arr, "mxPoint")
        p.set("x", f"{x:g}")
        p.set("y", f"{y:g}")


def _add_style(style, addition):
    """Append a style token, keeping the ';' separator intact.

    An edge that already pinned both ports never goes through
    ``edgeports.set_style`` (which is what normally guarantees a trailing ';'),
    so concatenating blindly fuses ``entryY=0.5`` and ``edgeStyle=...`` into one
    unparseable token — silently unpinning the port on the next run.
    """
    style = style or ""
    if style and not style.endswith(";"):
        style += ";"
    return style + addition


def _defects(cells, by_id, parents, rset):
    """(hits, crossings, overlaps) restricted to the routed edge set.

    One population rule, applied identically to both trees the guard compares:
    a hit counts when the offending edge is in R; a crossing or overlap counts
    when either edge of the pair is in R. Same rule on both sides means a
    routed/hand-routed pair lands in both counts or neither, so it cannot bias
    the comparison.

    Geometry comes from ``validate`` — this walks the cells directly rather
    than parsing its warning strings, because ids are compared as values
    instead of round-tripping through ``repr`` (an id of ``None`` or one
    containing an apostrophe does not survive that trip, and silently dropping
    a defect from the guard would defeat the whole safety argument).
    """
    routes = {}
    for c in cells:
        if c.get("edge") == "1":
            pts = validate.edge_route(c, by_id)
            if pts:
                routes[c.get("id")] = (pts, {c.get("source"), c.get("target")})
    leaves = []
    for c in cells:
        if (c.get("vertex") == "1" and c.get("id") not in parents
                and not validate.is_edge_label(c)):
            box = validate.abs_rect(c, by_id)
            if box:
                leaves.append((c.get("id"), box))

    hits = cross = over = 0
    for eid, (pts, ends) in routes.items():
        if eid not in rset:
            continue
        for vid, box in leaves:
            if vid not in ends and validate.route_hits_rect(pts, box):
                hits += 1
    items = list(routes.items())
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            ia, (pa, _) = items[i]
            ib, (pb, _) = items[j]
            if ia not in rset and ib not in rset:
                continue
            if validate.routes_cross(pa, pb):
                cross += 1
            if validate.routes_overlap(pa, pb):
                over += 1
    return hits, cross, over


def page_cells(model):
    """Cells of one page, with UserObject/object wrappers folded in.

    The id lives on the wrapper and the geometry on the inner ``mxCell``, so
    without this an edge pointing at a wrapper id fails to resolve and every
    wrapped shape lands under the id ``None`` — collapsing them onto one entry
    and letting routes run through the ones that vanished. ``c4.py`` output and
    any ``autolayout.py`` node with a link are wrapped, so this is the norm on
    exactly the diagrams this pass is meant to run on. Mirrors
    ``validate.check_page``.
    """
    root = model.find("root")
    cells = []
    for child in (root if root is not None else []):
        if child.tag == "mxCell":
            cells.append(child)
        elif child.tag in ("UserObject", "object"):
            inner = child.find("mxCell")
            if inner is not None:
                inner.set("id", child.get("id", ""))
                cells.append(inner)
    return cells


# ------------------------------------------------------------------ page ---

def route_page(model, margin=MARGIN, max_axis=MAX_AXIS_COORDS,
               max_expansions=MAX_EXPANSIONS, reroute=False):
    """Route one <mxGraphModel>. Returns a stats dict."""
    cells = page_cells(model)
    by_id = {c.get("id"): c for c in cells if c.get("id")}
    parents = {c.get("parent") for c in cells if c.get("parent")}
    stats = {"routed": 0, "skipped": {}, "accepted": False,
             "d_routed": 0, "d_straight": 0}

    def skip(reason):
        stats["skipped"][reason] = stats["skipped"].get(reason, 0) + 1

    obstacles = {}
    for c in cells:
        if (c.get("vertex") == "1" and c.get("id") not in parents
                and not validate.is_edge_label(c)):
            box = validate.abs_rect(c, by_id)
            if box and not any(v != v for v in box):
                obstacles[c.get("id")] = box

    routable = []
    for c in cells:
        if c.get("edge") != "1":
            continue
        if not c.get("id"):
            skip("no id")
            continue
        if validate.edge_waypoints(c) and not reroute:
            skip("already routed")
            continue
        s, t = c.get("source"), c.get("target")
        if not s or not t or s not in by_id or t not in by_id:
            skip("unresolved endpoint")
            continue
        if s == t:
            skip("self-loop")
            continue
        if (validate.abs_rect(by_id[s], by_id) is None
                or validate.abs_rect(by_id[t], by_id) is None):
            skip("unresolved endpoint")
            continue
        routable.append(c)

    if not routable:
        return stats

    original_styles = {id(e): e.get("style") for e in routable}
    original_points = {id(e): validate.edge_waypoints(e) for e in routable}

    # Ports: assign only over the subgraph being routed, so hand-waypointed
    # edges keep their attachment geometry (edgeports.assign never checks for
    # waypoints, so a whole-diagram call would move them).
    subgraph = [c for c in cells if c.get("vertex") == "1"] + routable
    for (e, end), (px, py) in edgeports.assign(subgraph, by_id).items():
        e.set("style", edgeports.set_style(e.get("style") or "", end, px, py))

    # assign() skips any side carrying a single end ("centre is fine"), but an
    # unpinned end makes validate.endpoint() fall back to the shape CENTRE while
    # the router leaves from the boundary — the two models would disagree. Pin
    # every remaining end ourselves so they agree by construction.
    for e in routable:
        style = e.get("style") or ""
        for end, me, peer in (("source", e.get("source"), e.get("target")),
                              ("target", e.get("target"), e.get("source"))):
            if edgeports.has_port(style, end):
                continue
            side = edgeports.side_facing(validate.abs_rect(by_id[me], by_id),
                                         validate.abs_rect(by_id[peer], by_id))
            fixed, along_x = edgeports.SIDES[side]
            px, py = (0.5, fixed) if along_x else (fixed, 0.5)
            style = edgeports.set_style(style, end, px, py)
        e.set("style", style)

    # Route port-to-port. An earlier revision inserted a "stub" one margin along
    # the side's outward normal, on the theory that draw.io's orthogonal
    # connector needs to leave a pinned port perpendicular and would otherwise
    # render a hook the validator never sees. Checked against the renderer
    # (draw.io 31.1.8, SVG export) and that is not so: with explicit waypoints
    # the connector follows the polyline literally. Given
    # exitX=1 on a shape at (200,100,80,40) and a first waypoint at (100,120) --
    # backwards, past the shape, the worst case -- it renders
    # (280,120) -> (100,120) -> (100,320) -> (280,320), exactly the straight
    # segments validate.py models. The stub only added a bend per end and cost
    # route quality, so it is gone.
    ends = {}
    ports = []
    for e in routable:
        pair = tuple(validate.endpoint(e, end, by_id)
                     for end in ("source", "target"))
        ends[id(e)] = pair
        ports += list(pair)

    inflated = {vid: inflate(b) for vid, b in obstacles.items()}
    xs, ys = lattice_coords(list(obstacles.values()), ports, margin, max_axis)
    blocker = Blocker(xs, ys, inflated)

    usage = {}
    _seed_congestion(cells, by_id, xs, ys, usage)

    routable.sort(key=lambda e: (e.get("source") or "", e.get("target") or "",
                                 e.get("id") or ""))
    results, failed = [], []
    for e in routable:
        src, tgt = ends[id(e)]
        own = frozenset({e.get("source"), e.get("target")})
        path = _astar(src, tgt, xs, ys, blocker.for_edge(own),
                      usage, max_expansions)
        if path is None:
            skip("no route found")
            failed.append(e)
            continue
        for a, b in zip(path, path[1:]):
            key = _segkey(a, b)
            usage[key] = usage.get(key, 0) + 1
        pts = [(xs[i], ys[j]) for i, j in path]
        corners = _corners(pts)
        if not corners:
            # A corner-free route would emit an empty <Array>, and
            # validate.edge_route() returns None without waypoints -- the edge
            # would be routed but invisible to the linter. Emit the midpoint;
            # it is collinear, so the rendering is unchanged.
            corners = [((src[0] + tgt[0]) / 2.0, (src[1] + tgt[1]) / 2.0)]
        ox, oy = validate.parent_offset(e, by_id)
        results.append((e, [(x - ox, y - oy) for x, y in corners]))

    # An edge we could not route must not keep the ports we forced on it: that
    # would be an unmeasured change to its attachment geometry surviving into
    # an accepted run, contradicting "worst case is a no-op".
    _restore(failed, original_styles, original_points)

    if not results:
        _restore(routable, original_styles, original_points)
        return stats

    rset = {e.get("id") for e, _ in results}

    # D_straight: same edges, modelled as the direct line. The midpoint keeps
    # them visible to edge_route(), which returns None for a waypoint-less edge
    # -- without it D_straight would be 0 and the guard would revert forever.
    for e, _ in results:
        src, tgt = ends[id(e)]
        ox, oy = validate.parent_offset(e, by_id)
        _set_waypoints(e, [((src[0] + tgt[0]) / 2.0 - ox,
                            (src[1] + tgt[1]) / 2.0 - oy)])
    hs, cs, os_ = _defects(cells, by_id, parents, rset)
    d_straight = hs + cs + os_

    for e, pts in results:
        _set_waypoints(e, pts)
    hr, cr, orr = _defects(cells, by_id, parents, rset)
    d_routed = hr + cr + orr

    stats["d_routed"], stats["d_straight"] = d_routed, d_straight
    if hr == 0 and d_routed < d_straight:
        for e, _ in results:
            if "edgeStyle=" not in (e.get("style") or ""):
                e.set("style", _add_style(e.get("style"),
                                          "edgeStyle=orthogonalEdgeStyle;"))
        stats["routed"] = len(results)
        stats["accepted"] = True
        return stats

    # Rejected: undo waypoints AND the port pins, so the pass really is a no-op.
    _restore(routable, original_styles, original_points)
    stats["skipped"]["guard rejected"] = len(results)
    return stats


def _restore(edges, original_styles, original_points):
    for e in edges:
        old = original_styles.get(id(e))
        if old is None:
            if e.get("style") is not None:
                del e.attrib["style"]
        else:
            e.set("style", old)
        _set_waypoints(e, original_points.get(id(e)) or [])


def _seed_congestion(cells, by_id, xs, ys, usage):
    """Charge lattice segments already occupied by hand-routed edges.

    Pre-existing routes are hand-placed and therefore off-lattice, so they are
    mapped on by collinear overlap -- the same predicate validate uses for the
    stacked-edge warning.
    """
    pre = []
    for c in cells:
        if c.get("edge") == "1" and validate.edge_waypoints(c):
            r = validate.edge_route(c, by_id)
            if r:
                pre.append(r)
    if not pre or len(xs) * len(ys) > _SEED_LATTICE_CAP:
        return
    for i in range(len(xs)):
        for j in range(len(ys)):
            for di, dj in ((1, 0), (0, 1)):
                ni, nj = i + di, j + dj
                if ni >= len(xs) or nj >= len(ys):
                    continue
                p1, p2 = (xs[i], ys[j]), (xs[ni], ys[nj])
                for r in pre:
                    if any(validate.segments_overlap(p1, p2, a, b)
                           for a, b in zip(r, r[1:])):
                        key = _segkey((i, j), (ni, nj))
                        usage[key] = usage.get(key, 0) + 1
                        break


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", help="input .drawio")
    ap.add_argument("-o", "--output", help="output path (default: edit in place)")
    ap.add_argument("--dry-run", action="store_true",
                    help="report what would change, write nothing")
    ap.add_argument("--reroute", action="store_true",
                    help="also re-route edges that already carry waypoints "
                         "(use right after a generator such as autolayout.py, "
                         "which waypoints exactly the bent edges)")
    ap.add_argument("--margin", type=float, default=MARGIN,
                    help=f"clearance around each shape (default {MARGIN})")
    args = ap.parse_args()

    try:
        tree = ET.parse(args.file)
    except ET.ParseError as exc:
        sys.exit(f"error: {args.file} is not parseable XML ({exc}). "
                 "Compressed .drawio files must be saved uncompressed first.")

    models = list(tree.getroot().iter("mxGraphModel"))
    if not models:
        print(f"no uncompressed diagram page in {args.file} — nothing to route",
              file=sys.stderr)

    total = 0
    skipped = {}
    for model in models:
        st = route_page(model, margin=args.margin, reroute=args.reroute)
        total += st["routed"]
        for k, v in st["skipped"].items():
            skipped[k] = skipped.get(k, 0) + v
        if st["d_straight"] or st["d_routed"]:
            print(f"  defects: straight={st['d_straight']} routed={st['d_routed']}"
                  f" -> {'accepted' if st['accepted'] else 'reverted'}",
                  file=sys.stderr)

    detail = ", ".join(f"{v} {k}" for k, v in sorted(skipped.items()))
    if args.dry_run:
        print(f"{total} edge(s) would be routed in {args.file}"
              + (f" ({detail})" if detail else ""), file=sys.stderr)
        return
    out = args.output or args.file
    tree.write(out, encoding="utf-8", xml_declaration=False)
    print(f"{total} edge(s) routed -> {out}" + (f" ({detail})" if detail else ""),
          file=sys.stderr)


if __name__ == "__main__":
    main()
