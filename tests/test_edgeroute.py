#!/usr/bin/env python3
"""Regression tests for scripts/edgeroute.py (obstacle-avoiding edge router).

Stdlib only -- no Graphviz, no draw.io. Routing is deterministic, so every
assertion here is on behaviour (a shape is avoided, a corridor is not shared),
never on a specific tuning constant.
"""
import importlib.util
import os
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = os.path.join(ROOT, "skills", "drawio-skill", "scripts")


def load(name):
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(SCRIPTS, name + ".py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def run(script, *args):
    return subprocess.run([sys.executable, os.path.join(SCRIPTS, script)] + list(args),
                          capture_output=True, text=True)


def page(body):
    return ('<mxfile><diagram name="P1"><mxGraphModel><root>'
            '<mxCell id="0"/><mxCell id="1" parent="0"/>' + body +
            '</root></mxGraphModel></diagram></mxfile>')


def vert(i, x, y, w=80, h=40, parent="1"):
    return (f'<mxCell id="{i}" vertex="1" parent="{parent}">'
            f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')


def edge(i, s, t, parent="1", points=None, style=""):
    pts = ""
    if points:
        pts = ('<Array as="points">'
               + "".join(f'<mxPoint x="{x}" y="{y}"/>' for x, y in points)
               + "</Array>")
    return (f'<mxCell id="{i}" edge="1" parent="{parent}" source="{s}" target="{t}" '
            f'style="{style}"><mxGeometry relative="1" as="geometry">{pts}'
            f'</mxGeometry></mxCell>')


class TestLattice(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = load("edgeroute")

    def test_coords_come_from_obstacle_boundaries(self):
        # One 80x40 box at (100,100), margin 10 -> x candidates 90 and 190.
        xs, ys = self.m.lattice_coords([(100, 100, 80, 40)], [(0, 0)], margin=10)
        self.assertIn(90, xs)
        self.assertIn(190, xs)
        self.assertIn(90, ys)
        self.assertIn(150, ys)

    def test_port_coordinates_are_lattice_points(self):
        # A port must land ON the lattice or the route cannot start from it.
        xs, ys = self.m.lattice_coords([(100, 100, 80, 40)], [(140, 100)], margin=10)
        self.assertIn(140, xs)
        self.assertIn(100, ys)

    def test_segment_blocked_by_obstacle(self):
        b = self.m.segment_blocked
        box = [(100, 100, 80, 40)]                      # x 100..180, y 100..140
        self.assertTrue(b((50, 120), (250, 120), box))  # straight through
        self.assertFalse(b((50, 50), (250, 50), box))   # clear above
        # Running exactly along the boundary is allowed -- that is the corridor.
        self.assertFalse(b((50, 100), (250, 100), box))

    def test_overflow_doubling_terminates(self):
        # 300 boxes, no two boundaries near-duplicate -> 600 raw coordinates.
        obstacles = [(i * 37, 0, 10, 10) for i in range(300)]
        xs, ys = self.m.lattice_coords(obstacles, [], margin=10, max_axis=50)
        self.assertLessEqual(len(xs), 50)
        self.assertGreater(len(xs), 0)


class TestRouting(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = load("edgeroute")
        cls.validate = load("validate")

    def _route(self, xml, *extra):
        d = tempfile.mkdtemp()
        src = os.path.join(d, "in.drawio")
        out = os.path.join(d, "out.drawio")
        with open(src, "w", encoding="utf-8") as f:
            f.write(xml)
        r = run("edgeroute.py", src, "-o", out, *extra)
        self.assertEqual(r.returncode, 0, r.stderr)
        with open(out, encoding="utf-8") as f:
            return f.read(), r

    @staticmethod
    def _points(xml, edge_id):
        root = ET.fromstring(xml)
        for c in root.iter("mxCell"):
            if c.get("id") == edge_id:
                arr = c.find("mxGeometry/Array")
                if arr is None:
                    return []
                return [(float(p.get("x")), float(p.get("y")))
                        for p in arr.findall("mxPoint")]
        raise AssertionError(f"no edge {edge_id}")

    # An edge whose endpoints straddle an obstacle sitting directly between them.
    BLOCKED = page(vert("a", 0, 100) + vert("b", 400, 100)
                   + vert("wall", 200, 60, 40, 120) + edge("e", "a", "b"))

    def test_routes_around_obstacle(self):
        xml, _ = self._route(self.BLOCKED)
        pts = self._points(xml, "e")
        self.assertTrue(pts, "expected waypoints routing around the wall")
        root = ET.fromstring(xml)
        ids = {c.get("id"): c for c in root.iter("mxCell")}
        route = self.validate.edge_route(ids["e"], ids)
        wall = self.validate.abs_rect(ids["wall"], ids)
        self.assertFalse(self.validate.route_hits_rect(route, wall),
                         f"route {route} still crosses the wall {wall}")

    def test_validate_reports_no_through_vertex(self):
        xml, _ = self._route(self.BLOCKED)
        d = tempfile.mkdtemp()
        p = os.path.join(d, "r.drawio")
        with open(p, "w", encoding="utf-8") as f:
            f.write(xml)
        r = run("validate.py", p)
        self.assertNotIn("routes through vertex", r.stdout)

    def test_straight_route_emits_midpoint(self):
        # A corner-free route must still carry one waypoint, or
        # validate.edge_route() returns None and the edge is unvalidatable.
        # 'clean' is unobstructed; 'e' is not, so the pass is accepted overall
        # (on an all-clean diagram the guard reverts -- see the no-op test).
        xml, _ = self._route(page(vert("a", 0, 100) + vert("b", 400, 100)
                                  + vert("wall", 200, 60, 40, 120)
                                  + vert("c", 0, 400) + vert("d", 400, 400)
                                  + edge("e", "a", "b") + edge("clean", "c", "d")))
        self.assertTrue(self._points(xml, "e"), "obstructed edge must be routed")
        self.assertEqual(len(self._points(xml, "clean")), 1,
                         "unobstructed edge needs a midpoint to stay validatable")

    def test_axis_alignment_over_full_polyline(self):
        # Ports included -- the first and last segments matter too.
        xml, _ = self._route(self.BLOCKED)
        root = ET.fromstring(xml)
        ids = {c.get("id"): c for c in root.iter("mxCell")}
        route = self.validate.edge_route(ids["e"], ids)
        for p, q in zip(route, route[1:]):
            self.assertTrue(abs(p[0] - q[0]) < 1e-6 or abs(p[1] - q[1]) < 1e-6,
                            f"segment {p}->{q} is neither horizontal nor vertical")

    def test_parallel_edges_do_not_share_a_corridor(self):
        xml, _ = self._route(page(vert("a", 0, 100) + vert("b", 400, 100)
                                  + vert("wall", 200, 60, 40, 120)
                                  + edge("e1", "a", "b") + edge("e2", "a", "b")))
        self.assertNotEqual(self._points(xml, "e1"), self._points(xml, "e2"))

    def test_hand_waypointed_edge_untouched(self):
        # Pre-routed geometry AND its style must survive: edgeports.assign()
        # would otherwise re-pin its ports, since it never checks for waypoints.
        src = page(vert("a", 0, 100) + vert("b", 400, 100) + vert("c", 400, 300)
                   + vert("wall", 200, 200, 40, 40)
                   + edge("hand", "a", "b", points=[(200, 100)])
                   + edge("e", "a", "c"))
        xml, _ = self._route(src)
        self.assertEqual(self._points(xml, "hand"), [(200.0, 100.0)])
        root = ET.fromstring(xml)
        ids = {c.get("id"): c for c in root.iter("mxCell")}
        self.assertEqual(ids["hand"].get("style") or "", "")

    def test_clean_diagram_is_a_noop(self):
        # No defects to fix -> guard rejects -> output identical to input.
        src = page(vert("a", 0, 100) + vert("b", 400, 300) + edge("e", "a", "b"))
        xml, _ = self._route(src)
        self.assertEqual(self._points(xml, "e"), [])

    def test_rerun_is_byte_identical(self):
        d = tempfile.mkdtemp()
        p1 = os.path.join(d, "1.drawio")
        p2 = os.path.join(d, "2.drawio")
        with open(p1, "w", encoding="utf-8") as f:
            f.write(self.BLOCKED)
        self.assertEqual(run("edgeroute.py", p1, "-o", p2).returncode, 0)
        with open(p2, encoding="utf-8") as f:
            first = f.read()
        p3 = os.path.join(d, "3.drawio")
        self.assertEqual(run("edgeroute.py", p2, "-o", p3).returncode, 0)
        with open(p3, encoding="utf-8") as f:
            second = f.read()
        self.assertEqual(first, second)

    def test_deterministic(self):
        a, _ = self._route(self.BLOCKED)
        b, _ = self._route(self.BLOCKED)
        self.assertEqual(a, b)

    def test_waypoints_are_parent_relative(self):
        # Edge inside a lane: draw.io stores waypoints relative to the lane, so
        # the emitted numbers must be smaller than the absolute route.
        src = page('<mxCell id="lane" vertex="1" parent="1">'
                   '<mxGeometry x="500" y="500" width="600" height="400" as="geometry"/></mxCell>'
                   + vert("a", 0, 100, parent="lane") + vert("b", 400, 100, parent="lane")
                   + vert("wall", 200, 60, 40, 120, parent="lane")
                   + edge("e", "a", "b", parent="lane"))
        xml, _ = self._route(src)
        root = ET.fromstring(xml)
        ids = {c.get("id"): c for c in root.iter("mxCell")}
        route = self.validate.edge_route(ids["e"], ids)
        wall = self.validate.abs_rect(ids["wall"], ids)
        self.assertFalse(self.validate.route_hits_rect(route, wall),
                         f"route {route} crosses wall {wall} -- offset mishandled")
        for x, y in self._points(xml, "e"):
            self.assertLess(x, 500, "waypoint looks absolute, not parent-relative")

    def test_style_token_not_fused_when_no_trailing_semicolon(self):
        # An edge that already pins both ports never goes through
        # edgeports.set_style (which supplies the trailing ';'), so appending
        # edgeStyle blindly would fuse it onto entryY and destroy both tokens.
        pinned = "rounded=0;html=1;exitX=1;exitY=0.5;entryX=0;entryY=0.5"
        src = page(vert("a", 0, 100) + vert("b", 400, 100)
                   + vert("wall", 200, 60, 40, 120)
                   + edge("e", "a", "b", style=pinned))
        xml, _ = self._route(src)
        root = ET.fromstring(xml)
        ids = {c.get("id"): c for c in root.iter("mxCell")}
        style = ids["e"].get("style") or ""
        self.assertNotIn("entryY=0.5edgeStyle", style)
        self.assertEqual(self.validate.style_num(style, "entryY"), 0.5,
                         "entryY must survive intact")

    def test_userobject_wrapped_shapes_resolve(self):
        # The id lives on the wrapper and the geometry on the inner mxCell.
        # Without folding them, edges referencing the wrapper never resolve and
        # every wrapped shape collapses onto the id None -- so a second wrapped
        # obstacle disappears from the obstacle set. c4.py emits exactly this.
        src = ('<mxfile><diagram name="P1"><mxGraphModel><root>'
               '<mxCell id="0"/><mxCell id="1" parent="0"/>'
               '<UserObject id="a" label="A" link="x"><mxCell vertex="1" parent="1">'
               '<mxGeometry x="0" y="100" width="80" height="40" as="geometry"/>'
               '</mxCell></UserObject>'
               '<UserObject id="b" label="B" link="y"><mxCell vertex="1" parent="1">'
               '<mxGeometry x="400" y="100" width="80" height="40" as="geometry"/>'
               '</mxCell></UserObject>'
               '<UserObject id="w1" label="W1" link="z"><mxCell vertex="1" parent="1">'
               '<mxGeometry x="200" y="60" width="40" height="120" as="geometry"/>'
               '</mxCell></UserObject>'
               + edge("e", "a", "b") +
               '</root></mxGraphModel></diagram></mxfile>')
        xml, r = self._route(src)
        self.assertNotIn("unresolved endpoint", r.stderr)
        self.assertTrue(self._points(xml, "e"),
                        "edge between wrapped shapes must route")

    def _assert_no_flush_hug(self, xml, edge_id):
        """No segment may run flush along an unrelated shape's border.

        Port coordinates sit exactly on shape boundaries, so a lattice line can
        coincide with some other shape's edge -- and a segment collinear with a
        border is neither strictly inside it nor a proper crossing, so both of
        validate's plain tests miss it.
        """
        root = ET.fromstring(xml)
        ids = {c.get("id"): c for c in root.iter("mxCell")}
        route = self.validate.edge_route(ids[edge_id], ids)
        self.assertIsNotNone(route)
        ends = {ids[edge_id].get("source"), ids[edge_id].get("target")}
        for cid, cell in ids.items():
            if cell.get("vertex") != "1" or cid in ends:
                continue
            box = self.validate.abs_rect(cell, ids)
            if not box:
                continue
            self.assertFalse(
                self.validate.route_hits_rect(route, self.m.inflate(box)),
                f"route {route} runs flush along {cid} {box}")

    def test_route_never_runs_flush_along_a_shape(self):
        # The bystander's left border sits on the same x as node 'a' -- exactly
        # the coincidence that tempts a route to hug it.
        src = page(vert("a", 80, 100) + vert("b", 400, 100)
                   + vert("wall", 200, 60, 40, 120)
                   + vert("bystander", 80, 380, 80, 40)
                   + edge("e", "a", "b"))
        xml, _ = self._route(src)
        self._assert_no_flush_hug(xml, "e")

    def test_corridors_are_placed_margin_clear(self):
        # --margin controls corridor *placement*: lattice lines sit that far
        # outside every shape, so a chosen corridor keeps the clearance.
        src = page(vert("a", 0, 100) + vert("b", 400, 100)
                   + vert("wall", 200, 60, 40, 120)
                   + edge("e", "a", "b"))
        xml, _ = self._route(src, "--margin", "20")
        root = ET.fromstring(xml)
        ids = {c.get("id"): c for c in root.iter("mxCell")}
        route = self.validate.edge_route(ids["e"], ids)
        box = self.validate.abs_rect(ids["wall"], ids)
        grown = (box[0] - 19, box[1] - 19, box[2] + 38, box[3] + 38)
        self.assertFalse(self.validate.route_hits_rect(route, grown),
                         f"route {route} comes within the margin of the wall")

    def test_reroute_flag_reroutes_generator_waypoints(self):
        # autolayout.py waypoints exactly the bent edges, so without --reroute
        # the pass skips the edges most likely to be crossing something.
        src = page(vert("a", 0, 100) + vert("b", 400, 100)
                   + vert("wall", 200, 60, 40, 120)
                   + edge("e", "a", "b", points=[(200, 100)]))
        default_xml, r1 = self._route(src)
        self.assertEqual(self._points(default_xml, "e"), [(200.0, 100.0)],
                         "default must leave existing waypoints alone")
        self.assertIn("already routed", r1.stderr)
        rerouted_xml, _ = self._route(src, "--reroute")
        self.assertNotEqual(self._points(rerouted_xml, "e"), [(200.0, 100.0)],
                            "--reroute must replace the crossing waypoint")

    def test_unroutable_edge_keeps_its_original_ports(self):
        # An edge we could not route must not keep the ports we forced on it:
        # that is an unmeasured geometry change surviving into an accepted run.
        # 'boxed' is walled in on all four sides, so it cannot be routed.
        src = page(vert("a", 0, 500) + vert("b", 400, 500)
                   + vert("wall", 200, 460, 40, 120)
                   + vert("boxed", 1000, 1000, 40, 40)
                   + vert("t", 1000, 1200, 40, 40)
                   + vert("w1", 960, 960, 200, 20) + vert("w2", 960, 1060, 200, 20)
                   + vert("w3", 940, 960, 20, 300) + vert("w4", 1140, 960, 20, 300)
                   + edge("e", "a", "b") + edge("stuck", "boxed", "t"))
        xml, r = self._route(src)
        self.assertIn("no route found", r.stderr)
        root = ET.fromstring(xml)
        ids = {c.get("id"): c for c in root.iter("mxCell")}
        self.assertEqual(ids["stuck"].get("style") or "", "",
                         "unroutable edge must keep its original style")

    def test_dry_run_writes_nothing(self):
        d = tempfile.mkdtemp()
        p = os.path.join(d, "in.drawio")
        with open(p, "w", encoding="utf-8") as f:
            f.write(self.BLOCKED)
        with open(p, encoding="utf-8") as f:
            before = f.read()
        r = run("edgeroute.py", p, "--dry-run")
        self.assertEqual(r.returncode, 0, r.stderr)
        with open(p, encoding="utf-8") as f:
            self.assertEqual(f.read(), before)


if __name__ == "__main__":
    unittest.main()
