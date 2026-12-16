"""No serial ports, HTTP requests or motor clients are opened by these tests."""
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from argus_avoidance.c1 import Sweep
from argus_avoidance.corner import CornerRoom, GAP, Plane, TIRE_REACH, fit_wall, front_wall
from argus_avoidance.corner_run import main, settings
from argus_avoidance.indoor import Lost, points_from, rotate
from argus_avoidance.indoor_run import run
from argus_avoidance.usb_bridge import claim_phone_start, load_roam_args


ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "config/corner-demo.json"
if not PROFILE.exists():
    PROFILE = ROOT / "demo.json"  # private staged bundle
POSE = (7.5, .08, 0.)


def sweep(i, x=0., y=0., yaw=0., side=.235, front=1.30, south=-3., change=None):
    # The bridge reports the nearest return inside each clockwise sector.
    angles = np.radians(5 - np.arange(72)*5)[:, None] + yaw
    angles = angles + np.radians(np.linspace(-2.1, 2.1, 7))
    dx, dy = np.cos(angles), np.sin(angles)
    ox = x + .08*math.cos(yaw)
    oy = y + .08*math.sin(yaw)
    with np.errstate(divide="ignore"):
        vertical = np.where(dx >= 0, (front-ox)/dx, (-1.-ox)/dx)
        horizontal = np.where(dy >= 0, (side-oy)/dy, (south-oy)/dy)
    bins = np.minimum(vertical, horizontal).min(axis=1)
    if change:
        bins[change[0]] = change[1]
    return Sweep(i+1, i*.1, i*.1+.1, tuple(bins), 504)


class CornerTests(unittest.TestCase):
    def test_nearest_box_survives_yaw_and_background_majority(self):
        # Five C1 bins on the box, none on center. The back wall is longer.
        face = np.array([[1.076, y] for y in (-.114, -.027, .061, .148, .239)])
        back = np.array([[1.42, y] for y in np.linspace(-.85, .25, 14)])
        for yaw in (-.25, 0., .12, .35):
            side = Plane(.251, yaw, rotate(np.array([0., 1.]), yaw))
            found = front_wall(rotate(np.vstack((face, back)), yaw), side)
            self.assertAlmostEqual(found.distance, 1.076)
            self.assertAlmostEqual(found.angle, -yaw)
            self.assertIsNone(front_wall(rotate(face[:4], yaw), side))

    def test_missing_face_stops_before_rechecking_same_wall(self):
        room = CornerRoom()
        for i in range(9):
            room.observe(sweep(i, front=1.02).scan(*POSE))
            room.command()
        self.assertEqual(room.phase, "Ease out")
        with patch("argus_avoidance.corner.front_wall", return_value=None):
            self.assertEqual(room.command(), (0, 0, "Confirming corner wall"))
        room.observe(sweep(9, front=1.02).scan(*POSE))
        self.assertEqual(room.command()[2], "Ease out")
        with patch("argus_avoidance.corner.front_wall", return_value=None):
            for i in range(10, 14):
                room.observe(sweep(i, front=1.02).scan(*POSE))
                self.assertEqual(room.command()[:2], (0, 0))
            room.observe(sweep(14, front=1.02).scan(*POSE))
            with self.assertRaisesRegex(Lost, "Corner wall lost"):
                room.command()

    def test_cannot_switch_to_background_during_release(self):
        room = CornerRoom()
        for i in range(9):
            room.observe(sweep(i, front=1.02).scan(*POSE))
            room.command()
        self.assertEqual(room.phase, "Ease out")
        room.observe(sweep(9, front=1.39).scan(*POSE))
        with self.assertRaisesRegex(Lost, "Corner wall changed"):
            room.command()

    def test_one_corner_and_hold_the_new_wall(self):
        x = y = yaw = 0.
        room = CornerRoom()
        states = set()
        previous = (0, 0)
        for i in range(1500):
            room.observe(sweep(i, x, y, yaw).scan(*POSE))
            l, r, state = room.command()
            states.add(state)
            self.assertLessEqual(max(abs(l), abs(r)), 12)
            self.assertGreater(min(.235-y, 1.3-x), .22)
            if l*r < 0:
                self.assertGreater(np.min(np.linalg.norm(room.points, axis=1)), .29)
                self.assertIn("Check right exit", states)
                self.assertEqual((l, r), (10, -10))
            if room.finished:
                break
            # Delay the response by one revolution. No map coordinates are
            # provided to the controller, only the ray-cast sensor sweeps.
            (left, right), previous = previous, (l, r)
            delta = .00235*(right-left)/.3254*.1
            x += math.cos(yaw+delta/2)*.00235*(right+left)*.05
            y += math.sin(yaw+delta/2)*.00235*(right+left)*.05
            yaw += delta
        self.assertTrue(room.finished, (x, y, yaw, state))
        self.assertTrue({"Follow", "Ease out", "Aligning", "Follow exit"} <= states)
        self.assertAlmostEqual(math.degrees(yaw), -90., delta=3.)
        # Band widened 2 mm with the 2.5/.06 retune: the slower approach
        # carries the robot ~2 mm farther along before Ease-out engages
        # (52 mm measured). Still 22 mm above the tire floor.
        self.assertTrue(.04 <= 1.30-x-TIRE_REACH <= .055)
        self.assertEqual(room.command()[:2], (0, 0))

    def test_far_start_approach_stays_clear_of_wall(self):
        # Regression (field): a 119 mm-gap start commanded a ~17 degree
        # nose-in approach; the unwind lagged and the gap overshot to
        # 34 mm. With the approach governor the run must converge without
        # the fitted wall ever coming within 15 mm of the floor.
        x = y = yaw = 0.
        room = CornerRoom()
        previous = (0, 0)
        min_gap = 1.
        for i in range(1200):
            room.observe(sweep(i, x, y, yaw, side=.32).scan(*POSE))
            l, r, _state = room.command()
            if room.wall:
                min_gap = min(min_gap, room.wall.distance - TIRE_REACH)
            if room.finished:
                break
            (left, right), previous = previous, (l, r)
            delta = .00235*(right-left)/.3254*.1
            x += math.cos(yaw+delta/2)*.00235*(right+left)*.05
            y += math.sin(yaw+delta/2)*.00235*(right+left)*.05
            yaw += delta
        self.assertTrue(room.finished, (x, y, yaw))
        # Tightened with the 2.5/.06 retune: the softer approach holds the
        # overshoot to ~49 mm in sim (was ~41 mm at 4.1/.12). The old .040
        # bound passed while hardware died at 32-35 mm.
        self.assertGreater(min_gap, .048)

    def test_far_start_survives_laggy_plant(self):
        # Hardware-flavoured plant: 300 ms command delay and a first-order
        # yaw-rate lag (tau 0.35 s), matching the real robot's sluggish
        # differential response at 12%. The ideal plant above cannot see
        # the field overshoot; with 2.5/.06 this plant still finishes with
        # the gap held above 48 mm.
        x = y = yaw = 0.
        room = CornerRoom()
        queue = [(0, 0)] * 3
        yaw_rate = 0.
        min_gap = 1.
        for i in range(1200):
            room.observe(sweep(i, x, y, yaw, side=.32).scan(*POSE))
            l, r, _state = room.command()
            if room.wall:
                min_gap = min(min_gap, room.wall.distance - TIRE_REACH)
            if room.finished:
                break
            queue.append((l, r))
            al, ar = queue.pop(0)
            target = .00235 * (ar - al) / .3254
            yaw_rate += (target - yaw_rate) * (.1 / .35)
            delta = yaw_rate * .1
            x += math.cos(yaw + delta / 2) * .00235 * (ar + al) * .05
            y += math.sin(yaw + delta / 2) * .00235 * (ar + al) * .05
            yaw += delta
        self.assertTrue(room.finished, (x, y, yaw))
        self.assertGreater(min_gap, .048)

    def test_recover_eases_out_and_reacquires(self):
        # Persistent close-point in Follow enters Recover; once the gap is
        # back out it returns to Acquire instead of ending the run.
        room = self._following_room()
        room.wall_normal = room.wall_offset = None  # injected geometry
        points = np.array([[x, .230] for x in np.linspace(-.5, .55, 22)])
        near = np.argmin(np.abs(points[:, 0] + .10))
        points[near] = [-.10, .214]
        room.points = self._wall_points(breach=True)
        self.assertEqual(room.command(), (0, 0, "Confirming close point"))
        room.points = self._wall_points(breach=True)
        self.assertEqual(room.command(), (0, 0, "Confirming close point"))
        room.points = points
        self.assertEqual(room.command(), (0, 0, "Recover"))
        self.assertEqual(room.phase, "Recover")
        # Still inside the reserve on the next scan: Recover drives the arc
        # out, it does not re-raise the close point it is recovering from.
        room.points = self._wall_points(breach=True)
        out = room.command()
        self.assertEqual(out[2], "Recover")
        self.assertGreater(out[0] + out[1], 0)
        self.assertEqual(room.phase, "Recover")
        # Ease out: a clean wall at 70 mm gap for 3 scans returns to Acquire.
        room.points = np.array([[x, .255] for x in np.linspace(-.5, .55, 22)])
        for _ in range(2):
            room.command()
            self.assertEqual(room.phase, "Recover")
        room.command()
        self.assertEqual(room.phase, "Acquire")
        # Timed-out recovery still stops instead of looping forever.
        room.phase = "Recover"
        room.recover_mode = "arc"
        room.recover_start = room.last - 13.
        room.points = np.array([[x, .255] for x in np.linspace(-.5, .55, 22)])
        with self.assertRaisesRegex(Lost, "Recovery timed out"):
            room.command()

    def _corridor_points(self):
        # Clean wall (45 mm gap) plus one robot-side return in the forward
        # corridor (x .30, y .20; 30 mm inside the fitted plane): a
        # persistent "Forward corridor obstructed" hazard, the field
        # failure that ended run ...873.
        pts = [[x, .230] for x in np.linspace(-.5, .55, 22)]
        pts.append([.30, .200])
        return np.array(pts)

    def test_recover_falls_back_to_backout_when_corridor_blocked(self):
        # Arc blocked by a persistent corridor hazard: Recover must fall
        # back to the bounded blind back-out instead of dying, then
        # re-Acquire once the distance budget is spent.
        room = self._following_room()
        room.wall_normal = room.wall_offset = None  # injected geometry
        self.assertTrue(room._try_recover())
        self.assertEqual(room.recover_mode, "arc")
        room.points = self._corridor_points()
        # Two debounced sightings hold still; the third routes to back-out.
        self.assertEqual(room.command()[:2], (0, 0))
        self.assertEqual(room.command()[:2], (0, 0))
        self.assertEqual(room.command(), (0, 0, "Confirming forward corridor obstructed"))
        # Rear clear (only the wall plane behind): reverse at the 8% cap.
        self.assertEqual(room.command(), (-8, -8, "Backing out"))
        self.assertEqual(room.recover_mode, "reverse")
        # The forward obstacle is still there: in reverse mode it must not
        # abort the escape (the blind leg is gated by its rear envelope).
        self.assertEqual(room.command(), (-8, -8, "Backing out"))
        # Distance budget spent: hand back to Acquire, mode cleared.
        room.pose[0] -= .20
        self.assertEqual(room.command(), (0, 0, "Checking wall"))
        self.assertEqual(room.phase, "Acquire")
        self.assertIsNone(room.recover_mode)

    def test_backout_stops_for_a_clear_rear_obstacle(self):
        # An off-wall return behind the robot blocks the blind leg; the
        # wall plane itself (constant distance while reversing) does not.
        room = self._following_room()
        room.wall_normal = room.wall_offset = None
        self.assertTrue(room._try_recover())
        room._enter_backout()
        wall = Plane(.230, 0., np.array([0., 1.]))
        room.points = self._wall_points()  # wall plane only, extends aft
        self.assertFalse(room._rear_blocked(wall))
        room.points = np.vstack((self._wall_points(), [[-.30, 0.0]]))
        self.assertTrue(room._rear_blocked(wall))
        self.assertEqual(room.command(), (0, 0, "Confirming rear"))
        # The fitted wall may end. Off-line returns on either side of its
        # extension inside the rear envelope must hold reverse at zero.
        room.points = np.vstack((self._wall_points(), [[-.30, .10]]))
        self.assertEqual(room.command(), (0, 0, "Confirming rear"))
        room.points = np.vstack((self._wall_points(), [[-.30, .40]]))
        self.assertEqual(room.command(), (0, 0, "Confirming rear"))
        # Dead astern beyond the rear envelope does not block.
        room.points = np.vstack((self._wall_points(), [[-.60, 0.0]]))
        self.assertEqual(room.command(), (-8, -8, "Backing out"))

    def test_backout_time_budget_and_stall_timeout(self):
        # Time budget spent hands back to Acquire; a stalled blind leg
        # (no measured motion spends neither budget) dies on the overall
        # recovery timeout instead of holding forever.
        room = self._following_room()
        room.wall_normal = room.wall_offset = None
        self.assertTrue(room._try_recover())
        room._enter_backout()
        room.points = self._corridor_points()
        room.last = room.backout_start + 6.5
        self.assertEqual(room.command(), (0, 0, "Checking wall"))
        self.assertEqual(room.phase, "Acquire")
        room = self._following_room()
        room.wall_normal = room.wall_offset = None
        self.assertTrue(room._try_recover())
        room._enter_backout()
        room.points = self._corridor_points()
        room.last = room.recover_start + 13.
        with self.assertRaisesRegex(Lost, "Recovery timed out"):
            room.command()

    def _pause_and_resume(self, room):
        room.scan_paused()
        for _ in range(2):
            room.last += .2
            self.assertEqual(room.command(), (0, 0, "Confirm fresh scans"))
        room.last += .1
        return room.command()

    @patch("argus_avoidance.corner.time.monotonic", return_value=0.)
    def test_backout_only_discounts_holds_during_reverse(self, clock):
        room = self._following_room()
        room.wall_normal = room.wall_offset = None
        self.assertTrue(room._try_recover())
        room.points = self._wall_points()
        self.assertEqual(self._pause_and_resume(room)[2], "Recover")
        room._enter_backout()
        self.assertEqual(self._pause_and_resume(room)[2], "Backing out")
        room.last += 5.8
        self.assertEqual(room.command()[2], "Backing out")
        room.last += .3
        self.assertEqual(room.command(), (0, 0, "Checking wall"))

    @patch("argus_avoidance.corner.time.monotonic", return_value=0.)
    def test_recovery_budget_spans_arc_and_reverse(self, clock):
        room = self._following_room()
        room.wall_normal = room.wall_offset = None
        self.assertTrue(room._try_recover())
        room.points = self._wall_points()
        self.assertEqual(self._pause_and_resume(room)[2], "Recover")
        room.last += 10.
        room._enter_backout()
        room.last += 1.8
        self.assertEqual(room.command()[2], "Backing out")
        room.last += .3
        with self.assertRaisesRegex(Lost, "Recovery timed out"):
            room.command()

    def test_recovery_reserve_hold_still_times_out(self):
        room = self._following_room()
        self.assertTrue(room._try_recover())
        room.points = np.array([[.2, 0.]])
        self.assertEqual(room.command(), (0, 0, "Recover"))
        room.last += 12.1
        with self.assertRaisesRegex(Lost, "Recovery timed out"):
            room.command()

    def test_reverse_plant_recovers_from_blocked_arc(self):
        # Faithful reverse plant: park in Recover with a corridor
        # obstruction ahead and clear room astern. The back-out must
        # move the pose backwards within its budgets, hand back to
        # Acquire, and never exceed the 8% blind cap.
        room = self._following_room()
        room.wall_normal = room.wall_offset = None
        self.assertTrue(room._try_recover())
        x0 = float(room.pose[0])
        for _ in range(120):
            room.points = self._corridor_points()
            room.last += .1
            l, r, _state = room.command()
            self.assertGreaterEqual(min(l, r), -8)
            if room.phase == "Acquire":
                break
            if l or r:
                self.assertEqual((l, r), (-8, -8))
                room.pose[0] -= .00235*8*.1  # reverse plant step @10 Hz
        self.assertEqual(room.phase, "Acquire")
        self.assertLess(float(room.pose[0]), x0 - .08)

    def test_no_turn_into_barrier(self):
        room = CornerRoom()
        with self.assertRaises(Lost):
            for i in range(370):
                room.observe(sweep(i, .002*i, south=-.48).scan(*POSE))
                l, r, _ = room.command()
                self.assertEqual(l, r)
        with self.assertRaises(Lost):
            room.command()

    def _wall_points(self, breach=False):
        # Points on a wall plane at y=.230 (45 mm tire gap), plus optionally
        # one return inside the reserve on the wall line near the tire:
        # projection .214 <= MIN_SIDE (.215), tangent -.10 (inside the
        # .105 gate and the wall-line band). Its norm (.236) stays outside
        # the global tire reserve, exactly like the field spike.
        pts = [[x, .230] for x in np.linspace(-.5, .55, 22)]
        if breach:
            pts.append([-.10, .214])
        return np.array(pts)

    def test_near_wall_is_not_a_license_to_ignore_a_point(self):
        # Off-line hazards pause at zero for two scans, then stop on the
        # third consecutive sighting. Motion never starts toward them.
        for change in [(55, .209), (19, .25), (1, .43)]:
            with self.subTest(change=change):
                room = CornerRoom()
                for i in range(2):
                    room.observe(sweep(i, change=change).scan(*POSE))
                    self.assertEqual(room.command()[:2], (0, 0))
                room.observe(sweep(2, change=change).scan(*POSE))
                with self.assertRaises(Lost):
                    room.command()
        # A return inside the tire reserve itself (norm <= MIN_SIDE) is a
        # different, physical fact: it still stops on the first scan.
        for change in [(48, .232), (37, .19)]:
            with self.subTest(change=change):
                room = CornerRoom()
                room.observe(sweep(0, change=change).scan(*POSE))
                with self.assertRaisesRegex(Lost, "Return inside tire reserve"):
                    room.command()
        # A single off-line spike then a clean scan resumes driving.
        room = CornerRoom()
        room.observe(sweep(0, change=(19, .25)).scan(*POSE))
        self.assertEqual(room.command()[:2], (0, 0))
        room.observe(sweep(1).scan(*POSE))
        self.assertEqual(room.command()[:2], (0, 0))  # Acquire check, not stop
        self.assertEqual(room.hazard_confirm, 0)
        # The wall-line close point at the tire is debounced the same way.
        room = CornerRoom()
        room.points = self._wall_points(breach=True)
        wall = Plane(.230, 0., np.array([0., 1.]))
        self.assertFalse(room._forward_clear(wall))
        self.assertFalse(room._forward_clear(wall))
        # Third consecutive breach pauses for Recover (caller decides);
        # with recovery exhausted _forward_clear raises instead.
        self.assertFalse(room._forward_clear(wall))
        room.recover_attempts = 3
        with self.assertRaisesRegex(Lost, "Close point at tire"):
            room._forward_clear(wall)

    def test_floor_breach_pauses_then_recovers(self):
        # Regression (field): placed at 38-42 mm gap, the bin-48 wall return
        # sat at/below the floor on most scans and the sharp-approach value
        # lived within 1 mm of tripping. Floor breaches now pause for two
        # scans and stop only on the third consecutive breach. Points are
        # injected directly (no return near tangent 0) so the fitted distance
        # breaches the floor while every return norm stays outside the
        # global tire reserve, which still stops instantly.
        def plane_points(y):
            xs = [-.30, -.15, -.05] + list(np.linspace(.1, .5, 9))
            return np.array([[x, y] for x in xs])
        room = CornerRoom()
        room.points = plane_points(.214)  # fitted distance .214 <= floor .215
        self.assertEqual(room.command(), (0, 0, "Confirming tire gap"))
        self.assertEqual(room.floor_confirm, 1)
        room.points = plane_points(.214)
        self.assertEqual(room.command()[:2], (0, 0))
        self.assertEqual(room.floor_confirm, 2)
        # Persistent breach in Acquire now enters Recover (ease out) instead
        # of stopping; with attempts exhausted it still stops.
        room.points = plane_points(.214)
        self.assertEqual(room.command(), (0, 0, "Recover"))
        self.assertEqual(room.phase, "Recover")
        self.assertEqual(room.recover_attempts, 1)
        room.recover_attempts = 3
        room.phase = "Acquire"
        room.floor_confirm = 2
        room.points = plane_points(.214)
        with self.assertRaisesRegex(Lost, "Tire gap too small"):
            room.command()
        # A single-scan dip recovers: breach, then clear, counter reset.
        room = CornerRoom()
        room.points = plane_points(.214)
        self.assertEqual(room.command()[:2], (0, 0))
        room.points = plane_points(.230)
        self.assertEqual(room.command(), (0, 0, "Checking wall"))
        self.assertEqual(room.floor_confirm, 0)

    def test_corridor_spike_from_wall_return_pauses_then_recovers(self):
        # Regression (field): a wall return 30 mm outside the fitted plane
        # fell outside the 28.9 mm wall-line band and vetoed the run as
        # "Forward corridor obstructed" while tracking at 44 mm. One such
        # scan must pause, not stop; a clean scan resumes.
        tilt = math.radians(4.5)
        normal = np.array([-math.sin(-tilt), math.cos(tilt)])  # ~[0.078, 0.997]
        normal = normal / np.linalg.norm(normal)
        along = np.array([normal[1], -normal[0]])
        wall = Plane(.229, -tilt, normal)
        base = .229 * normal
        pts = np.array([base + s * along for s in np.linspace(-.5, .55, 22)])
        # 30 mm off-plane on the robot side (near-side band at tangent .45
        # is 13+15.8=28.8 mm), so it still vetoes: a genuine protrusion.
        spike = base + .45 * along - .030 * normal  # 30 mm robot-side, in corridor
        room = CornerRoom()
        room.points = np.vstack((pts, [spike]))
        self.assertFalse(room._forward_clear(wall))
        self.assertEqual(room.hazard_reason, "Forward corridor obstructed")
        room.points = pts
        self.assertTrue(room._forward_clear(wall))
        self.assertEqual(room.hazard_confirm, 0)
        # A real corridor obstruction present on 3 consecutive scans stops.
        room.points = np.vstack((pts, [spike]))
        self.assertFalse(room._forward_clear(wall))
        self.assertFalse(room._forward_clear(wall))
        with self.assertRaisesRegex(Lost, "Forward corridor obstructed"):
            room._forward_clear(wall)

    def test_far_band_accepts_measured_wall_bend(self):
        # Regression (field): runs ...434/...918 died at 57 mm gap when
        # bin 64 (+0.33 m ahead, +25 mm behind the fitted plane vs a 24 mm
        # band) vetoed as "Forward corridor obstructed" -- at zero speed
        # in Acquire, so the robot never turned. A return behind the wall
        # plane is not between robot and wall; the wider far-side band
        # covers the C1 bend there. The mirror protrusion (robot side,
        # outside the near band) must still veto.
        wall = Plane(.241, math.radians(-3.2), np.array([.0558, .9984]))
        room = CornerRoom()
        room.points = np.array([[x, .242] for x in np.linspace(-.5, .55, 22)])
        self.assertTrue(room._forward_clear(wall))
        # Field point, dispatched through command() end to end: the third
        # consecutive scan must NOT raise.
        room.points = np.vstack((room.points, [[.329, .249]]))
        for _ in range(3):
            self.assertTrue(room._forward_clear(wall))
        self.assertEqual(room.hazard_confirm, 0)
        # Robot-side mirror, built from the wall itself so the offset is
        # exact: tangent 0.32 m, 25 mm inside the plane (near band
        # 13+11=24 mm) is still a protrusion and vetoes.
        along = np.array([wall.normal[1], -wall.normal[0]])
        base = wall.distance * wall.normal
        room.points[-1] = base + .32 * along - .025 * wall.normal
        self.assertFalse(room._forward_clear(wall))
        self.assertEqual(room.hazard_reason, "Forward corridor obstructed")

    def test_close_point_spike_pauses_then_recovers(self):
        # One breaching scan holds the robot at zero; a clean scan resets
        # the count and driving resumes without ending the run.
        wall = Plane(.230, 0., np.array([0., 1.]))
        room = CornerRoom()
        room.points = self._wall_points(breach=True)
        self.assertFalse(room._forward_clear(wall))
        self.assertEqual(room.close_confirm, 1)
        room.points = self._wall_points()
        self.assertTrue(room._forward_clear(wall))
        self.assertEqual(room.close_confirm, 0)
        # A later pair of breaches pauses but does not stop yet.
        room.points = self._wall_points(breach=True)
        self.assertFalse(room._forward_clear(wall))
        self.assertFalse(room._forward_clear(wall))
        self.assertEqual(room.close_confirm, 2)
        # Partial sweep forgets the evidence too.
        room.scan_paused()
        self.assertEqual(room.close_confirm, 0)

    def test_close_point_pause_reaches_command(self):
        # End to end through command(): a single breach returns zero wheels
        # with the run alive instead of raising Lost.
        room = CornerRoom()
        room.observe(sweep(0, side=.230).scan(*POSE))
        pts = room.points.copy()
        i = int(np.argmin(np.linalg.norm(pts - [-.10, .230], axis=1)))
        pts[i] = [-.10, .214]
        room.points = pts
        self.assertEqual(room.command(), (0, 0, "Confirming close point"))
        self.assertEqual(room.close_confirm, 1)

    def _following_room(self):
        room = CornerRoom()
        for i in range(5):
            room.observe(sweep(i, side=.30).scan(*POSE))
            room.command()
        self.assertEqual(room.phase, "Follow")
        return room

    def test_wall_loss_pauses_then_recovers(self):
        # One unfittable sweep holds the robot at zero; the wall returns
        # next scan and driving resumes without ending the run.
        room = self._following_room()
        room.observe(sweep(5, side=1.2).scan(*POSE))
        self.assertEqual(room.command(), (0, 0, "Confirming wall"))
        self.assertEqual(room.wall_lost, 1)
        room.observe(sweep(6, side=.30).scan(*POSE))
        state = room.command()
        self.assertEqual(state[2], "Follow")
        self.assertEqual(room.wall_lost, 0)

    def test_wall_loss_persistent_stops(self):
        # The wall stays gone: four held scans, Lost on the fifth.
        room = self._following_room()
        for i in range(4):
            room.observe(sweep(5 + i, side=1.2).scan(*POSE))
            self.assertEqual(room.command(), (0, 0, "Confirming wall"))
        room.observe(sweep(9, side=1.2).scan(*POSE))
        with self.assertRaisesRegex(Lost, "No continuous left wall"):
            room.command()
        # A partial sweep forgets the lost-wall evidence too.
        room = self._following_room()
        room.observe(sweep(5, side=1.2).scan(*POSE))
        room.command()
        self.assertEqual(room.wall_lost, 1)
        room.scan_paused()
        self.assertEqual(room.wall_lost, 0)

    def test_fit_allows_dropped_bins_but_not_a_broken_wall(self):
        # A 0.17 m hole in the inliers (dropped bins) still fits; a 0.25 m
        # hole does not. Both clouds sit on the same y=.25 plane.
        def cloud(hole):
            xs = np.concatenate((np.linspace(-.30, -.02, 8),
                                 np.linspace(-.02 + hole, .42, 8)))
            return np.column_stack((xs, np.full_like(xs, .25)))
        self.assertIsNotNone(fit_wall(cloud(.17)))
        self.assertIsNone(fit_wall(cloud(.25)))

    def test_acquire_rejects_nose_in_start(self):
        # Field regression: a -6.3 degree start (>5 degree gate) walked the
        # gap into the floor. A start beyond the gate is rejected outright.
        room = CornerRoom()
        room.observe(sweep(0, yaw=math.radians(6)).scan(*POSE))
        with self.assertRaisesRegex(Lost, "Start parallel"):
            room.command()

    def test_acquire_accepts_moderate_start_angle(self):
        # ~4 degrees is inside the 5-degree gate and Follow converges.
        room = CornerRoom()
        for i in range(5):
            room.observe(sweep(i, yaw=.07).scan(*POSE))
            out = room.command()
        self.assertEqual(out[2], "Follow")
        self.assertEqual(room.phase, "Follow")

    def test_start_away_from_wall_straightens_then_rechecks(self):
        room = CornerRoom()
        for i in range(5):
            room.observe(sweep(i, yaw=-.22, side=.38).scan(*POSE))
            result = room.command()
        self.assertEqual(result[:2], (4, 10))
        for i in range(5, 51):
            yaw = -.22 + (i-4)*.004
            room.observe(sweep(i, yaw=yaw, side=.38).scan(*POSE))
            result = room.command()
            if room.phase == "Acquire":
                break
        self.assertEqual(result[:2], (0, 0))
        self.assertEqual(room.phase, "Acquire")
        for j in range(i+1, i+6):
            room.observe(sweep(j, yaw=yaw, side=.38).scan(*POSE))
            out = room.command()
        self.assertEqual(out[2], "Follow")

    def test_wider_start_preserves_limits_and_live_stop(self):
        for kwargs in (dict(side=.51), dict(yaw=-.33)):
            room = CornerRoom()
            room.observe(sweep(0, **kwargs).scan(*POSE))
            with self.assertRaises(Lost):
                room.command()
        room = CornerRoom()
        for i in range(6):
            room.observe(sweep(i, side=.45, yaw=-.13).scan(*POSE))
            if i == 5:
                room.points = np.vstack((room.points, [.4, -.2]))
            out = room.command()
        self.assertEqual(room.phase, "Straighten")
        self.assertEqual(out[:2], (0, 0))

    def _straightening_room(self):
        room = CornerRoom()
        for i in range(5):
            room.observe(sweep(i, side=.30, yaw=-.16).scan(*POSE))
            out = room.command()
        self.assertEqual(room.phase, "Straighten")
        self.assertEqual(out[:2], (4, 10))
        return room

    @patch("argus_avoidance.corner.time.monotonic")
    def test_straighten_survives_periodic_partial_scans(self, clock):
        # Missing bin 22 every third scan, as in the runner: no observe
        # on a partial, then two complete sweeps held at zero.
        room = CornerRoom()
        for i in range(80):
            clock.return_value = i * .1
            sample = sweep(i, side=.30, yaw=-.16,
                           change=(22, math.nan) if i in range(7, 77, 3) else None)
            if math.isnan(sample.ranges[22]):
                room.scan_paused()
                continue
            room.observe(sample.scan(*POSE))
            expected = (4, 10) if i in (4, 5, 6, 79) else (0, 0)
            self.assertEqual(room.command()[:2], expected, i)
        # The three preceding requests still cost .3 s, including the
        # interval from the final motion command to the first partial.
        room.last += 6.75
        with self.assertRaisesRegex(Lost, "alignment timed out"):
            room.command()

    def test_straighten_wall_fit_pause_but_not_hazard_suspends_timer(self):
        for fit_failed in (True, False):
            with self.subTest(fit_failed=fit_failed):
                room = self._straightening_room()
                points = room.points
                room.last += 6.9
                if fit_failed:
                    room.points = np.array([[1., 0.], [-1., 0.]])
                    self.assertEqual(room.command(), (0, 0, "Confirming wall"))
                else:
                    room.points = np.vstack((points, [.4, -.2]))
                    self.assertEqual(room.command()[:2], (0, 0))
                room.last += .2
                room.points = points
                if fit_failed:
                    self.assertEqual(room.command()[:2], (4, 10))
                else:
                    with self.assertRaisesRegex(Lost, "alignment timed out"):
                        room.command()

    def test_alignment_times_out_without_progress(self):
        room = self._straightening_room()
        for i in range(5, 74):
            room.observe(sweep(i, side=.30, yaw=-.16).scan(*POSE))
            self.assertEqual(room.command()[:2], (4, 10))
        room.observe(sweep(75, side=.30, yaw=-.16).scan(*POSE))
        with self.assertRaisesRegex(Lost, "alignment timed out"):
            room.command()

    def test_straighten_hard_limit_during_fresh_scan_holds(self):
        room = self._straightening_room()
        for i in range(1, 105):
            room.scan_paused()
            room.last = room.straighten_start + i * .2
            self.assertEqual(room.command(), (0, 0, "Confirm fresh scans"))
        room.scan_paused()
        room.last = room.straighten_start + 21.1
        with self.assertRaisesRegex(Lost, "Straighten data hold limit"):
            room.command()

    @patch("argus_avoidance.corner.time.monotonic", return_value=0.)
    def test_pivot_pauses_but_keeps_spent_turn_time(self, clock):
        room = CornerRoom()
        room.phase = "Check exit"
        for i in range(4):
            room.observe(sweep(i, side=.36, front=.65).scan(*POSE))
            room.grid.fill(-3)
            room.command()
        self.assertEqual(room.phase, "Pivot")
        room.last += 22.8
        self.assertEqual(room.command()[:2], (10, -10))
        self.assertEqual(self._pause_and_resume(room)[:2], (10, -10))
        room.last += .3
        with self.assertRaisesRegex(Lost, "turn not converging"):
            room.command()

    def test_open_space_bad_start_and_lost_fit(self):
        # Identity/precondition failures still stop on the first scan.
        for args in (dict(side=.212), dict(front=.82), dict(yaw=.24)):
            room = CornerRoom()
            room.observe(sweep(0, **args).scan(*POSE))
            with self.assertRaises(Lost):
                room.command()
        # No fittable wall pauses and re-checks; only a wall that stays
        # lost for WALL_LOSS_CONFIRM_SCANS consecutive scans stops the run.
        room = CornerRoom()
        for i in range(4):
            room.observe(sweep(i, side=1.2).scan(*POSE))
            self.assertEqual(room.command(), (0, 0, "Confirming wall"))
        room.observe(sweep(4, side=1.2).scan(*POSE))
        with self.assertRaisesRegex(Lost, "No continuous left wall"):
            room.command()
        self.assertIsNone(fit_wall(np.array([[0., .24], [.12, .24]])))

    def test_distant_exit_return_does_not_veto_a_clear_approach(self):
        room = CornerRoom()
        for i in range(8):
            room.observe(sweep(i, side=.30, front=1.21).scan(*POSE))
            # Run ...120: persistent return in the predicted right lane.
            room.points = np.vstack((room.points, [.72, -.64]))
            left, right, state = room.command()
        self.assertEqual(state, "Approach")
        self.assertGreaterEqual(right, left)
        self.assertTrue(room.telemetry()["predicted_exit_blocked"])
        self.assertGreater(min(left, right), 0)
        room.points = np.vstack((room.points, [.40, -.20]))
        self.assertEqual(room.command()[:2], (0, 0))

    def test_blocked_exit_must_not_start_a_diagonal_arc(self):
        # Run ...494 began at 115 mm tire gap with a persistent return on
        # the projected exit. Approach the decision point without yawing away.
        room = CornerRoom()
        for i in range(130):
            x = .0025 * i
            room.observe(sweep(i, x=x, side=.30, front=1.207).scan(*POSE))
            room.points = np.vstack((room.points, [.714-x, -.634]))
            try:
                left, right, state = room.command()
            except Lost as error:
                self.assertEqual(str(error), "Right exit blocked")
                self.assertGreater(x, .18)
                self.assertEqual(room.phase, "Approach")
                break
            self.assertGreaterEqual(right, left)
            self.assertNotEqual(state, "Ease out")
        else:
            self.fail("A persistent exit obstruction must stop the approach")

    def test_clear_corner_delays_arc_until_needed(self):
        room = CornerRoom()
        for i in range(130):
            x = .0025 * i
            room.observe(sweep(i, x=x, side=.30, front=1.207).scan(*POSE))
            left, right, state = room.command()
            if state == "Ease out":
                self.assertGreater(x, .18)
                self.assertLess(x, .30)
                self.assertGreater(left, right)
                break
            self.assertGreaterEqual(right, left)
        else:
            self.fail("Never turned toward a clear exit")

    def test_near_exit_holds_at_zero_then_recovers_or_stops(self):
        room = CornerRoom()
        room.phase = "Ease out"
        for i in range(8):
            room.observe(sweep(i, side=.35, front=.77).scan(*POSE))
            if i != 2:
                room.points = np.vstack((room.points, [.14, -.50]))
            if i == 7:
                with self.assertRaisesRegex(Lost, "Right exit blocked"):
                    room.command()
            elif i == 2:
                self.assertGreater(min(room.command()[:2]), 0)
                self.assertEqual(room.exit_holds, 0)
            else:
                self.assertEqual(room.command(), (0, 0, "Rechecking: Right exit blocked"))

    def test_map_gap_requires_four_new_clear_checks(self):
        room = CornerRoom()
        room.phase = "Check exit"
        room.confirm = 3
        for i in range(5):
            room.observe(sweep(i, side=.45, front=.65).scan(*POSE))
            room.grid.fill(0 if i == 0 else -3)
            self.assertEqual(room.command()[:2], (0, 0))
            self.assertEqual(room.phase, "Pivot" if i == 4 else "Check exit")
            if i == 0:
                self.assertEqual(room.confirm, 0)
                self.assertEqual(room.exit_holds, 1)

    def test_square_turn_when_original_wall_blocks_diagonal(self):
        # Run ...208 cleared the right lane. The diagonal rectangle clipped
        # the old left wall behind the axle. Require four full checks.
        room = CornerRoom()
        room.phase = "Check exit"
        for i in range(4):
            room.observe(sweep(i, side=.36, front=.65).scan(*POSE))
            room.grid.fill(-3)
            self.assertEqual(room.command()[:2], (0, 0))
            self.assertEqual(room.phase, "Pivot" if i == 3 else "Check exit")
        self.assertEqual(room.exit_angle, 0.)
        self.assertAlmostEqual(room.angle_goal, room.right_heading)
        self.assertAlmostEqual(room.angle_goal, -math.pi/2, delta=.06)
        room.points = np.vstack((room.points, [.0, -.42]))
        with self.assertRaisesRegex(Lost, "Right exit blocked"):
            room.command()

    def test_exit_cannot_jump_from_box_to_background_wall(self):
        room = CornerRoom()
        room.phase = "Reacquire"
        room.right_heading = 0.
        room.front_anchor = (np.array([0., 1.]), .63)
        room.observe(sweep(0, side=.85).scan(*POSE))
        with self.assertRaisesRegex(Lost, "changed depth"):
            room.command()

    def test_exit_requires_map_and_live_disk(self):
        room = CornerRoom()
        room.points = np.array([[0., .46], [.65, 0.], [-.8, 0.], [0., -1.5]])
        with self.assertRaisesRegex(Lost, "not mapped"):
            room._check_exit(-math.pi/2)
        room.grid.fill(-3)
        room._check_exit(-math.pi/2)
        room.phase = "Pivot"
        room.angle_goal, room.turn_start, room.last = -1., .1, .4
        room.points[0] = [0., .265]
        with self.assertRaisesRegex(Lost, "rotate"):
            room.command()

    def test_perpendicular_wall_disappears(self):
        room = CornerRoom()
        room.phase = "Ease out"
        room.observe(sweep(0, front=2.).scan(*POSE))
        with self.assertRaisesRegex(Lost, "Corner wall lost"):
            room.command()

    def test_gap_resets_confirmation_and_stale_scans_are_rejected(self):
        room = CornerRoom()
        for i in range(4):
            room.observe(sweep(i).scan(*POSE))
            self.assertEqual(room.command()[:2], (0, 0))
        room.scan_paused()
        for i in range(4, 10):
            room.observe(sweep(i).scan(*POSE))
            self.assertEqual(room.command()[:2], (0, 0))
        with self.assertRaises(Lost):
            room.observe(sweep(9).scan(*POSE))
        with self.assertRaises(Lost):
            points_from(sweep(10, change=(15, math.nan)).scan(*POSE))

    def test_partial_sweep_zeroes_and_phone_stop_ends_session(self):
        class Reader:
            i = 0

            @property
            def latest(self):
                s = sweep(self.i, change=(36, math.nan) if self.i == 6 else None)
                self.i += 1
                return s

        reader, client = Reader(), Mock()
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp) / "capture"
            code = run(reader, CornerRoom(), 8, POSE, dest, client, 23,
                       clock=lambda: reader.i*.1+.0001, cancelled=lambda: reader.i >= 10,
                       emit=lambda _: None)
            self.assertEqual(code, 1)
            self.assertEqual((dest/"end.txt").read_text().strip(), "Interrupted")
            trace = [json.loads(line) for line in (dest/"trace.jsonl").read_text().splitlines()]
            self.assertIn("tire_gap_mm", trace[4])
            self.assertEqual(trace[6]["state"], "Waiting for full scan")
            self.assertTrue(all(row["wheels"] == [0, 0] for row in trace[6:]))
        client.arm.assert_called_once_with(expected_epoch=23)
        client.stop.assert_called_once()
        client.close.assert_called_once()

    def test_profile_disabled_by_default_and_cli_cannot_arm_it(self):
        cfg = json.loads(PROFILE.read_text())
        self.assertEqual(cfg["target_gap_m"], GAP)
        self.assertEqual(cfg["tire_span_m"], 2*TIRE_REACH)
        self.assertEqual(settings(cfg), (90, POSE))
        self.assertIsNone(load_roam_args(PROFILE, True))
        with patch("argus_avoidance.roam.RoamClient") as client, patch("sys.stderr"):
            with self.assertRaises(SystemExit):
                main(["--profile", str(PROFILE), "--drive", "--expected-epoch", "99"])
            client.assert_not_called()

    def test_only_validated_profile_routes_to_dedicated_phone_runner(self):
        cfg = json.loads(PROFILE.read_text())
        cfg.update(geometry_verified=True, corner_clearance_verified=True, trial_enabled=True)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "trial.json"
            path.write_text(json.dumps(cfg))
            self.assertIsNone(load_roam_args(path, False))
            args = load_roam_args(path, True)
            start = Mock()
            claim_phone_start(Mock(), dict(follow_pending=True, follow_kind="roam",
                              epoch=33, follow_token="abc"), None, start, args)
            self.assertIn("argus_avoidance.corner_run", start.call_args.args[0])
            self.assertEqual(start.call_args.args[0][-2:], ["--expected-epoch", "33"])
            for key, value in (("trial_enabled", False), ("corner_clearance_verified", 1),
                               ("radius", .21), ("continuous", True), ("seconds", 91),
                               ("seconds", True), ("target_gap_m", .01), ("corner_demo", "yes"),
                               ("sensor_y", .04), ("front_deg", 0), ("indoor_pivot_verified", False)):
                path.write_text(json.dumps(dict(cfg, **{key: value})))
                self.assertIsNone(load_roam_args(path, True), key)
