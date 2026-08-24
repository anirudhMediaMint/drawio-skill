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
   an edge legitimately crosses a lane), inflated by ``--margin``.
2. Candidate coordinates come from the inflated obstacle boundaries plus the
   port positions, so the lattice is derived from the drawing rather than from a
   fixed grid resolution. Nothing to tune per diagram.
3. Each edge is routed with A* over that lattice, paying a penalty for turns
   (few-bend routes read better) and for corridors already claimed by an
   earlier edge. That congestion term is what stops edges stacking.
4. Routes are emitted as axis-aligned waypoint chains in the edge's parent
   coordinate system, which is where draw.io stores them.

Every route is then re-checked with ``validate.py``, and the whole pass reverts
unless it strictly reduces defects — so on a diagram it cannot improve it is a
no-op rather than a regression.

Edges that already carry waypoints are left completely alone (hand-tuned
geometry survives, and ports are only assigned on the subgraph being routed).

Usage:
    python3 edgeroute.py diagram.drawio                 # in place
    python3 edgeroute.py diagram.drawio -o routed.drawio
    python3 edgeroute.py diagram.drawio --dry-run       # report only
    python3 edgeroute.py diagram.drawio --margin 20
"""

import argparse
import heapq
import importlib.util
import os
import re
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

_HIT_RE = re.compile(r"^edge '([^']+)' routes through vertex")
_PAIR_RE = re.compile(r"^edges '([^']+)' and '([^']+)' (cross|overlap)$")


# --------------------------------------------------------------- lattice ---

def _merge(values, max_axis, start_tol=MARGIN):
    """Sorted unique values, coarsened until at most ``max_axis`` remain.

    Tolerance starts at the placement grid and doubles. Doubling terminates
    because the canvas extent is finite: once the tolerance spans the whole
    extent every value collapses onto the first. v1 of this spec said "merge
    near-duplicates", which was undefined when nothing was a near-duplicate.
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


def segment_blocked(p1, p2, boxes):
    """True if the segment enters any obstacle's interior.

    Running exactly along an inflated boundary is allowed — that is precisely
    the corridor the margin creates.
    """
    return any(validate.route_hits_rect([p1, p2], b) for b in boxes)


# ------------------------------------------------------------------ A* ---

def _astar(start, goal, xs, ys, boxes, usage, max_expansions=MAX_EXPANSIONS):
    """Index path [(i, j), ...] from start to goal, or None.

    State carries the arrival direction so a turn can be priced. The
    Manhattan heuristic stays admissible because bend and congestion penalties
    are non-negative additions to segment length.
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

    origin = (s[0], s[1], 0)          # direction 0 = none yet, 1 = horiz, 2 = vert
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
            p1, p2 = (xs[i], ys[j]), (xs[ni], ys[nj])
            if segment_blocked(p1, p2, boxes):
                continue
            step = abs(p2[0] - p1[0]) + abs(p2[1] - p1[1])
            c = (cost + step
                 + (BEND_PENALTY if d and d != nd else 0.0)
                 + CONGESTION_PENALTY * usage.get(_segkey((i, j), (ni, nj)), 0))
            nstate = (ni, nj, nd)
            if c < best.get(nstate, float("inf")):
                best[nstate] = c
                prev[nstate] = state
                heapq.heappush(pq, (c + h(ni, nj), c, nstate))
    return None


def _segkey(a, b):
    return (a, b) if a <= b else (b, a)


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


def _defects(cells, by_id, parents, rset):
    """(hits, crossings, overlaps) restricted to the routed edge set.

    One population rule, applied identically to both trees compared by the
    guard: a hit counts when the offending edge is in R; a crossing or overlap
    counts when either edge of the pair is in R. Because the rule is the same
    on both sides, a routed/hand-routed pair lands in both counts or neither
    and cannot bias the comparison.
    """
    hits = cross = over = 0
    for w in validate.geometry_warnings(cells, by_id, parents):
        m = _HIT_RE.match(w)
        if m:
            if m.group(1) in rset:
                hits += 1
            continue
        m = _PAIR_RE.match(w)
        if m and (m.group(1) in rset or m.group(2) in rset):
            if m.group(3) == "cross":
                cross += 1
            else:
                over += 1
    return hits, cross, over


# ------------------------------------------------------------------ page ---

def route_page(model, margin=MARGIN, max_axis=MAX_AXIS_COORDS,
               max_expansions=MAX_EXPANSIONS):
    """Route one <mxGraphModel>. Returns a stats dict."""
    cells = list(model.iter("mxCell"))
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
        if validate.edge_waypoints(c):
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

    ends = {}
    ports = []
    for e in routable:
        s = validate.endpoint(e, "source", by_id)
        t = validate.endpoint(e, "target", by_id)
        ends[id(e)] = (s, t)
        ports += [s, t]

    xs, ys = lattice_coords(list(obstacles.values()), ports, margin, max_axis)

    usage = {}
    _seed_congestion(cells, by_id, xs, ys, usage)

    routable.sort(key=lambda e: (e.get("source") or "", e.get("target") or "",
                                 e.get("id") or ""))
    results = []
    for e in routable:
        s, t = ends[id(e)]
        own = {e.get("source"), e.get("target")}
        boxes = [b for vid, b in obstacles.items() if vid not in own]
        path = _astar(s, t, xs, ys, boxes, usage, max_expansions)
        if path is None:
            skip("no route found")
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
            corners = [((s[0] + t[0]) / 2.0, (s[1] + t[1]) / 2.0)]
        ox, oy = validate.parent_offset(e, by_id)
        results.append((e, [(x - ox, y - oy) for x, y in corners]))

    if not results:
        _restore(routable, original_styles)
        return stats

    rset = {e.get("id") for e, _ in results}

    # D_straight: same edges, modelled as the direct line. The midpoint keeps
    # them visible to edge_route(), which returns None for a waypoint-less edge
    # -- without it D_straight would be 0 and the guard would revert forever.
    for e, _ in results:
        s, t = ends[id(e)]
        ox, oy = validate.parent_offset(e, by_id)
        _set_waypoints(e, [((s[0] + t[0]) / 2.0 - ox, (s[1] + t[1]) / 2.0 - oy)])
    hs, cs, os_ = _defects(cells, by_id, parents, rset)
    d_straight = hs + cs + os_

    for e, pts in results:
        _set_waypoints(e, pts)
    hr, cr, orr = _defects(cells, by_id, parents, rset)
    d_routed = hr + cr + orr

    stats["d_routed"], stats["d_straight"] = d_routed, d_straight
    if hr == 0 and d_routed < d_straight:
        for e, _ in results:
            style = e.get("style") or ""
            if "edgeStyle=" not in style:
                e.set("style", style + "edgeStyle=orthogonalEdgeStyle;")
        stats["routed"] = len(results)
        stats["accepted"] = True
        return stats

    # Rejected: undo waypoints AND the port pins, so the pass really is a no-op.
    for e, _ in results:
        _set_waypoints(e, [])
    _restore(routable, original_styles)
    for reason in ("guard rejected",):
        stats["skipped"][reason] = len(results)
    return stats


def _restore(edges, original_styles):
    for e in edges:
        old = original_styles.get(id(e))
        if old is None:
            if e.get("style") is not None:
                del e.attrib["style"]
        else:
            e.set("style", old)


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
        st = route_page(model, margin=args.margin)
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
