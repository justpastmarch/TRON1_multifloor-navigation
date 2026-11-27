#!/usr/bin/env python3
"""Stair-entry slow zone: straight-line radius, one cap, restored, never a stop."""
import math
import unittest
from unittest.mock import Mock, patch

from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseGoal, MoveBaseFeedback
from mission_manager.ros_navigation_progress import ProgressAwareClient, configure_floor_speed


class Raw:
    def send_goal(self, goal, done_cb, feedback_cb):
        self.done, self.feedback = done_cb, feedback_cb
    def cancel_goal(self):
        pass
    def get_state(self):
        return GoalStatus.ACTIVE


class SlowZoneTest(unittest.TestCase):
    def setUp(self):
        self.raw = Raw()
        self.client = ProgressAwareClient(self.raw, clock=lambda: 0.)
        self.client.configure_floor_speed = Mock()
        self.stamp = 0

    def start(self, zone, goal_xy=(5., 0.)):
        self.client.set_stair_slow_zone(zone)
        goal = MoveBaseGoal()
        goal.target_pose.pose.position.x, goal.target_pose.pose.position.y = goal_xy
        goal.target_pose.pose.orientation.w = 1
        self.client.send_goal(goal, lambda s, r: None)

    def at(self, x, y=0.):
        self.stamp += 1
        m = MoveBaseFeedback()
        m.base_position.header.frame_id = 'map'
        m.base_position.header.stamp.secs = self.stamp
        m.base_position.pose.position.x, m.base_position.pose.position.y = x, y
        m.base_position.pose.orientation.w = 1
        with patch('mission_manager.ros_navigation_progress.rospy.Time.now') as now:
            now.return_value.to_nsec.return_value = self.stamp * 10**9
            self.raw.feedback(m)
        if self.client.slow_thread is not None:
            self.client.slow_thread.join(1)

    def test_cap_once_inside_straight_line_radius_then_restore(self):
        self.start((1.5, .15, '5F'))
        for x in (0., 2., 3.4):      # 5.0 / 3.0 / 1.6 m away
            self.at(x)
        self.client.configure_floor_speed.assert_not_called()
        self.at(3.6, .3)            # straight line 1.43 m
        self.at(4.0)
        self.at(4.5)
        self.client.configure_floor_speed.assert_called_once_with('5F', cap=.15)
        self.client.restore_speed()
        self.assertEqual(self.client.configure_floor_speed.call_args_list[-1].args, ('5F',))
        self.assertEqual(self.client.configure_floor_speed.call_args_list[-1].kwargs, {})

    def test_no_zone_for_ordinary_goals_and_no_restore_without_cap(self):
        self.start(None)
        self.at(4.9)
        self.client.restore_speed()
        self.client.configure_floor_speed.assert_not_called()

    def test_cap_failure_never_stops_navigation(self):
        self.client.configure_floor_speed.side_effect = RuntimeError('reconfigure down')
        self.start((1.5, .15, '5F'))
        with patch('mission_manager.ros_navigation_progress.rospy.logwarn') as warn:
            self.at(4.0)
        warn.assert_called()
        self.assertIsNone(self.client.terminal)
        self.assertEqual(self.client.failure_reason, '')

    def test_invalid_zone_rejected(self):
        for zone in ((0., .15, '5F'), (1.5, math.nan, '5F'), (1.5,)):
            with self.subTest(zone=zone), self.assertRaises(ValueError):
                self.client.set_stair_slow_zone(zone)

    def test_cap_lowers_but_never_raises_floor_limit(self):
        with patch('rospy.get_param', side_effect=lambda key, default: default), patch('rospy.ServiceProxy'), \
                patch('multifloor_manager.ros_services.BoundedServiceCaller.call') as call:
            configure_floor_speed('5F', cap=.15)
            configure_floor_speed('RF', cap=.50)
        values = [c.args[2].config.doubles[0].value for c in call.call_args_list]
        self.assertEqual(len(values), 4)
        for got, want in zip(values, (.15, .15, .21, .21)):
            self.assertAlmostEqual(got, want)


if __name__ == '__main__':
    unittest.main()
