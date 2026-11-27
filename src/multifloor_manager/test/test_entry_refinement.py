#!/usr/bin/env python3
"""Pre-stair AMCL refinement: corrects only a clear local mismatch, never gates."""
import math, threading, unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from multifloor_manager.ros_startup_localization import StartupLocalization, FloorState, SupervisorState
from multifloor_manager.startup_matching import LocalMatch


class Stamp(float):
    def to_nsec(self):
        return int(self*1e9)


def stamped(x=0., y=0., stamp=1.):
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp),
                           pose=SimpleNamespace(pose=SimpleNamespace(
                               position=SimpleNamespace(x=x, y=y),
                               orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))))


class EntryRefinementTest(unittest.TestCase):
    def fixture(self, match):
        s = StartupLocalization.__new__(StartupLocalization)
        s.lock = threading.RLock(); s.request = None; s.generation = 1
        s.runtime = SimpleNamespace(state=FloorState.READY, current_floor='3F', initial_floor='3F',
                                    map_state=SimpleNamespace(current_fingerprint=SimpleNamespace(identity=lambda: 'map')))
        s.supervisor = SimpleNamespace(state=SupervisorState.NAV)
        s.action_states = {'/move_base/status': None}
        s.latest_map = object(); s.scan = object()
        s.pose = stamped(); s.odom = stamped()
        s.fresh = Mock(return_value=True); s.fresh_scan = Mock(return_value=True)
        s.stationary = Mock(return_value=True); s.scan_points = Mock(return_value=[])
        s.status = Mock(); s.publish = Mock()
        matcher = SimpleNamespace(min_hit=.65, min_margin=.06, local_refine=Mock(return_value=match))
        s._entry_matcher = ('map', matcher)
        s.node = SimpleNamespace(initialpose_publisher=Mock(), services=SimpleNamespace(call=Mock()),
                                 nomotion_name='/request_nomotion_update', nomotion_update=Mock())
        return s

    def call(self, s):
        fingerprint = SimpleNamespace(identity=lambda: 'map')
        with patch('multifloor_manager.ros_startup_localization.fingerprint_occupancy_grid', return_value=fingerprint), \
                patch('multifloor_manager.ros_startup_localization.rospy') as rospy, \
                patch('multifloor_manager.ros_startup_localization.time.sleep'):
            rospy.get_param.side_effect = lambda name, default=None: default
            rospy.Time.now.return_value = Stamp(2.)
            return s.refine_entry(None)

    def test_clear_mismatch_reinitializes_amcl_once(self):
        s = self.fixture(LocalMatch((-.1, -.75, 0.), .92, .95, .60, .62, .19, .76))
        response = self.call(s)
        self.assertTrue(response.success, response.message)
        s.node.initialpose_publisher.publish.assert_called_once()
        pose = s.node.initialpose_publisher.publish.call_args[0][0]
        self.assertAlmostEqual(pose.pose.pose.position.y, -.75)
        self.assertEqual(pose.header.frame_id, 'map')

    def test_agreeing_or_ambiguous_pose_is_left_alone(self):
        for match in (LocalMatch((.05, 0., 0.), .95, .98, .93, .97, .1, .05),     # already agrees
                      LocalMatch((0., -.7, 0.), 1., 1., 1., 1., 0., .7),          # corridor ridge
                      LocalMatch((0., -.7, 0.), .90, .95, .60, .62, .02, .7)):    # ambiguous peak
            s = self.fixture(match)
            response = self.call(s)
            self.assertFalse(response.success)
            self.assertTrue(response.message.startswith('unchanged'), response.message)
            s.node.initialpose_publisher.publish.assert_not_called()

    def test_skips_when_not_safe_to_reinitialize(self):
        match = LocalMatch((0., -.75, 0.), .92, .95, .60, .62, .19, .76)
        for reason in ('stairs', 'move_base', 'floor', 'request', 'moving'):
            s = self.fixture(match)
            if reason == 'stairs': s.supervisor.state = SupervisorState.STAIR
            if reason == 'move_base':
                s.action_states['/move_base/status'] = (0., SimpleNamespace(status_list=[SimpleNamespace(status=1)]))
            if reason == 'floor': s.runtime.state = FloorState.UNKNOWN
            if reason == 'request': s.request = ('auto', None)
            if reason == 'moving': s.stationary.return_value = False
            with patch('multifloor_manager.ros_startup_localization.time.monotonic', side_effect=[0., 0., 5., 5., 5.]):
                response = self.call(s)
            self.assertFalse(response.success, reason)
            self.assertTrue(response.message.startswith('skipped'), response.message)
            s.node.initialpose_publisher.publish.assert_not_called()

    def test_success_survives_failure_after_publish(self):
        s = self.fixture(LocalMatch((-.1, -.75, 0.), .92, .95, .60, .62, .19, .76))
        s.publish.side_effect = RuntimeError('status topic down')
        response = self.call(s)
        self.assertTrue(response.success, response.message)
        s.node.initialpose_publisher.publish.assert_called_once()

    def test_errors_never_escape(self):
        s = self.fixture(None)
        s._entry_matcher[1].local_refine.side_effect = ValueError('insufficient finite scan returns')
        response = self.call(s)
        self.assertFalse(response.success)
        s.node.initialpose_publisher.publish.assert_not_called()


if __name__ == '__main__':
    unittest.main()
