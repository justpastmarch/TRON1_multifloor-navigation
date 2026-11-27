"""Automatic/manual localization inside the existing floor-manager process."""
import copy
import json
import math
import threading
import time

import numpy as np
import rospy
from actionlib_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from stair_supervisor.msg import SupervisorState

from multifloor_manager.msg import FloorState
from multifloor_manager.map_evidence import fingerprint_occupancy_grid, Nanoseconds
from multifloor_manager.startup_matching import ScanMatcher
from multifloor_manager.readiness import (
    DEFAULT_READINESS_POLICY,
    CLOCK_SKEW_TOLERANCE_NS,
    SCAN_CLOCK_SKEW_TOLERANCE_NS,
)


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def valid_pose(message):
    p, q = message.pose.pose.position, message.pose.pose.orientation
    covariance = message.pose.covariance
    values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w] + list(message.pose.covariance)
    return (message.header.frame_id == 'map' and all(math.isfinite(v) for v in values)
            and abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1.) < .01
            and all(0 <= covariance[i] <= 4. for i in (0,7,35))
            and abs(covariance[1]-covariance[6]) <= 1e-9
            and covariance[1]**2 <= covariance[0]*covariance[7]+1e-9)


class StartupLocalization:
    """One replaceable request; the manual request supersedes an automatic search.

    This object never publishes velocity or action goals. Startup gates READY;
    ongoing navigation is not periodically subjected to global localization.
    """
    def __init__(self, node, mode):
        if mode not in ('auto', 'manual'):
            raise ValueError('startup_localization must be auto, manual, or disabled')
        self.node, self.runtime = node, node.runtime
        self.lock = threading.RLock()
        self.wake = threading.Event()
        self.idle_refresh_sec=float(rospy.get_param('~idle_localization_refresh_sec',1.0))
        if not math.isfinite(self.idle_refresh_sec) or self.idle_refresh_sec <= 0:
            raise ValueError('idle localization refresh must be finite and positive')
        self._idle_last_attempt=-math.inf
        self._idle_scan_stamp=None
        self.generation = 0
        self.request = ('auto', None) if mode == 'auto' else None
        self.latest_map = self.scan = self.pose = self.odom = None
        self.supervisor = None
        self.action_states = {}
        self.status = rospy.Publisher('/multifloor/localization_status', String, queue_size=1, latch=True)
        self.subscribers = [
            rospy.Subscriber('/map', OccupancyGrid, lambda m: self.store('latest_map', m), queue_size=1),
            rospy.Subscriber('/scan', LaserScan, lambda m: self.store('scan', m), queue_size=1),
            rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, lambda m: self.store('pose', m), queue_size=1),
            rospy.Subscriber('/tron/wheel_odom_raw', Odometry, lambda m: self.store('odom', m), queue_size=1),
            rospy.Subscriber('/stair_supervisor/state', SupervisorState, lambda m: self.store('supervisor', m), queue_size=1),
            rospy.Subscriber('/initialpose', PoseWithCovarianceStamped, self.manual, queue_size=1),
        ]
        self.action_subscribers = []
        for topic in ('/mission/status', '/move_base/status', '/stair_traversal/status'):
            self.action_states[topic] = None
            self.action_subscribers.append(rospy.Subscriber(
                topic, GoalStatusArray, lambda m, t=topic: self.store_action(t, m), queue_size=1))
        self.retry_service = rospy.Service('/multifloor/localize_auto', Trigger, self.retry)
        self.entry_refine_service = rospy.Service('/multifloor/refine_entry_localization', Trigger, self.refine_entry)
        self._entry_matcher = None
        self.publish('SEARCHING' if mode == 'auto' else 'NEEDS_POSE', 'waiting for map and scan')
        self.worker = threading.Thread(target=self.run, name='floor-start-localization', daemon=True)
        self.worker.start()
        rospy.on_shutdown(self.wake.set)

    def store(self, name, message):
        with self.lock:
            setattr(self, name, message)
        self.wake.set()

    def store_action(self, topic, message):
        with self.lock:
            self.action_states[topic] = (time.monotonic(), message)

    def publish(self, state, reason, **details):
        payload = dict(state=state, reason=reason, floor=self.runtime.current_floor or self.runtime.initial_floor,
                       request_id=self.generation, **details)
        self.status.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def busy(self, allow_fault=False):
        if (self.runtime.state == FloorState.TRANSITIONING
                or (self.runtime.state == FloorState.FAULT and not allow_fault)):
            return True
        if self.supervisor is not None and self.supervisor.state == SupervisorState.STAIR:
            return True
        for subscriber, (_, value) in zip(self.action_subscribers, self.action_states.items()):
            if value is not None and any(s.status in (0,1,6,7) for s in value[1].status_list):
                return True
            if subscriber.get_num_connections() == 0:
                continue
            if value is None or time.monotonic()-value[0] > 2.:
                return True
        return False

    def enqueue(self, mode, pose):
        with self.node._active_lock, self.lock:
            if self.busy() or self.node._active:
                return False
            self.generation += 1
            self.request = (mode, pose)
            self.publish('SEARCHING' if mode == 'auto' else 'VERIFYING', 'waiting for fresh stationary scan', source=mode)
            # Fence mission admission immediately, even while an old search unwinds.
            with self.runtime.condition:
                self.runtime.publish_floor(FloorState.UNKNOWN, 'localizing: '+mode,
                                           self.runtime.current_floor or self.runtime.initial_floor)
            self.wake.set()
            return True

    def manual(self, message):
        if not valid_pose(message):
            self.publish('INPUT_REJECTED', 'manual pose must be finite, normalized, and in map')
            return
        if not self.enqueue('manual', copy.deepcopy(message)):
            self.publish('INPUT_REJECTED', 'finish or cancel the current mission before setting position')

    def retry(self, _request):
        accepted = self.enqueue('auto', None)
        return TriggerResponse(success=accepted, message='search queued' if accepted else 'mission or floor transition active')

    def entry_refine_blocker(self):
        """Why a stopped pre-stair refinement cannot run now (None when it can).

        Unlike enqueue(), an active mission is expected here: the mission asks
        between its entry NAV and stair segments. move_base and stairs must be idle.
        """
        if self.request is not None:
            return 'startup localization request pending'
        if self.runtime.state != FloorState.READY:
            return 'floor is not READY'
        if self.supervisor is None or self.supervisor.state != SupervisorState.NAV:
            return 'stair supervisor is not in NAV'
        value = self.action_states.get('/move_base/status')
        if value is not None and any(s.status in (0, 1, 6, 7) for s in value[1].status_list):
            return 'move_base goal active'
        if self.latest_map is None or not self.fresh_scan(self.scan) or not self.fresh(self.pose):
            return 'no fresh map, scan, or AMCL pose'
        if not self.stationary():
            return 'robot not stationary'
        return None

    def refine_entry(self, _request):
        """Correct a confidently wrong AMCL pose before stair entry.

        A bounded local scan-to-map search around the current AMCL pose. When it
        finds a clearly better, unambiguous pose, AMCL is re-initialized there
        (the automatic 2D Pose Estimate). Otherwise nothing changes; the caller
        proceeds exactly as before. Never a gate, never a motion command.
        """
        try:
            # The robot has just stopped: allow a moment to settle and for a fresh scan.
            settle = time.monotonic()+float(rospy.get_param('~entry_refine_settle_sec', 2.0))
            while True:
                with self.lock:
                    blocker = self.entry_refine_blocker()
                    grid, scan, pose, odom = self.latest_map, self.scan, self.pose, self.odom
                transient = blocker in ('robot not stationary', 'no fresh map, scan, or AMCL pose')
                if not blocker or not transient or time.monotonic() >= settle:
                    break
                time.sleep(.1)
            if blocker:
                return TriggerResponse(success=False, message='skipped: '+blocker)
            identity = fingerprint_occupancy_grid(grid, Nanoseconds(rospy.Time.now().to_nsec())).identity()
            if identity != self.runtime.map_state.current_fingerprint.identity():
                return TriggerResponse(success=False, message='skipped: observed map does not match selected floor')
            if self._entry_matcher is None or self._entry_matcher[0] != identity:
                origin = grid.info.origin
                self._entry_matcher = (identity, ScanMatcher(
                    np.array(grid.data).reshape(grid.info.height, grid.info.width), grid.info.resolution,
                    (origin.position.x, origin.position.y, yaw(origin.orientation)),
                    **rospy.get_param('~startup_matching', {})))
            matcher = self._entry_matcher[1]
            p, q = pose.pose.pose.position, pose.pose.pose.orientation
            match = matcher.local_refine(self.scan_points(scan), (p.x, p.y, yaw(q)),
                                         span=float(rospy.get_param('~entry_refine_span_m', 1.0)))
            detail = 'shift %.2fm score %.2f->%.2f margin %.2f' % (match.shift_m, match.current_score, match.score, match.margin)
            reason = match.correction(matcher.min_hit, matcher.min_margin)
            if reason:
                return TriggerResponse(success=False, message='unchanged: '+reason)
            p0, p1 = odom.pose.pose.position, self.odom.pose.pose.position
            turn = yaw(odom.pose.pose.orientation)-yaw(self.odom.pose.pose.orientation)
            if math.hypot(p0.x-p1.x, p0.y-p1.y) > .05 or abs(math.atan2(math.sin(turn), math.cos(turn))) > .03:
                return TriggerResponse(success=False, message='skipped: robot moved during search')
            corrected = PoseWithCovarianceStamped()
            corrected.header.frame_id = 'map'
            corrected.pose.pose.position.x, corrected.pose.pose.position.y = match.pose[:2]
            corrected.pose.pose.orientation.z = math.sin(match.pose[2]/2)
            corrected.pose.pose.orientation.w = math.cos(match.pose[2]/2)
            corrected.pose.covariance[0] = corrected.pose.covariance[7] = .04
            corrected.pose.covariance[35] = .03
            with self.lock:
                blocker = self.entry_refine_blocker()
                if blocker:
                    return TriggerResponse(success=False, message='skipped: '+blocker)
                corrected.header.stamp = rospy.Time.now()
                self.node.initialpose_publisher.publish(corrected)
            # AMCL is already re-initialized: report success even if what follows fails.
            try:
                rospy.logwarn('pre-stair AMCL correction: %s from (%.2f, %.2f) to (%.2f, %.2f)',
                              detail, p.x, p.y, match.pose[0], match.pose[1])
                self.publish('READY', 'entry AMCL corrected: '+detail, source='entry',
                             x=match.pose[0], y=match.pose[1], yaw=match.pose[2], score=match.score, margin=match.margin)
                # Let AMCL take the new pose and a few stationary scan updates.
                self._await_corrected_pose(corrected, match.pose)
            except Exception as error:
                rospy.logwarn('pre-stair AMCL correction settle wait: %s', error)
            return TriggerResponse(success=True, message='corrected: '+detail)
        except Exception as error:
            rospy.logwarn('pre-stair AMCL check skipped: %s', error)
            return TriggerResponse(success=False, message='skipped: '+str(error))

    def _await_corrected_pose(self, corrected, target):
        deadline = time.monotonic()+3.
        while time.monotonic() < deadline:
            try:
                self.node.services.call(self.node.nomotion_name, self.node.nomotion_update)
            except Exception:
                pass
            with self.lock:
                current = self.pose
            if (current is not None and current.header.stamp >= corrected.header.stamp
                    and math.hypot(current.pose.pose.position.x-target[0],
                                   current.pose.pose.position.y-target[1]) < .25):
                break
            time.sleep(.2)

    def current(self, generation):
        return generation == self.generation and not rospy.is_shutdown()

    def fresh(self, message, future_tolerance_ns=CLOCK_SKEW_TOLERANCE_NS):
        age = int(DEFAULT_READINESS_POLICY.max_age_ns)/1e9
        return (message is not None
                and -future_tolerance_ns/1e9 <= (rospy.Time.now()-message.header.stamp).to_sec() <= age)

    def fresh_scan(self, message):
        return self.fresh(message, SCAN_CLOCK_SKEW_TOLERANCE_NS)

    def map_to_base_tf_available(self):
        try:
            return self.node.tf_buffer.can_transform(
                'map', 'base_Link', rospy.Time(0), rospy.Duration(.05))
        except Exception:
            return False

    def readiness_gaps(self, mode):
        evidence = self.runtime.localization_evidence(require_scan_tf=(mode == 'auto'))
        if evidence is None:
            return ['fresh localization samples']
        gaps = []
        if not evidence.pose_samples:
            gaps.append('post-pose AMCL samples')
        if not evidence.fresh_pose:
            gaps.append('fresh AMCL pose')
        if not evidence.fresh_scan:
            gaps.append('fresh scan')
        if mode == 'auto' and not evidence.scan_tf:
            gaps.append('scan-time TF')
        if not evidence.fresh_odom:
            gaps.append('fresh wheel odometry')
        if not evidence.stationary_odom:
            gaps.append('stationary wheel odometry')
        if mode == 'manual' and not self.map_to_base_tf_available():
            gaps.append('current map-to-base TF')
        return gaps

    def stationary(self):
        if not self.fresh(self.odom):
            return False
        v, w = self.odom.twist.twist.linear, self.odom.twist.twist.angular
        return (all(math.isfinite(x) for x in (v.x,v.y,w.z))
                and math.hypot(v.x,v.y) <= DEFAULT_READINESS_POLICY.max_linear_speed
                and abs(w.z) <= DEFAULT_READINESS_POLICY.max_angular_speed)

    def scan_points(self, scan):
        transform = self.node.tf_buffer.lookup_transform('base_Link', scan.header.frame_id,
                                                        scan.header.stamp, rospy.Duration(.2)).transform
        q, t = transform.rotation, transform.translation
        rotation = np.array([[1-2*(q.y*q.y+q.z*q.z), 2*(q.x*q.y-q.z*q.w)],
                             [2*(q.x*q.y+q.z*q.w), 1-2*(q.x*q.x+q.z*q.z)]])
        ranges = np.asarray(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges))*scan.angle_increment
        valid = np.isfinite(ranges) & (ranges >= max(.3, scan.range_min)) & (ranges < min(12., scan.range_max))
        points = np.column_stack((ranges[valid]*np.cos(angles[valid]), ranges[valid]*np.sin(angles[valid])))
        return points @ rotation.T + [t.x,t.y]

    def refresh_idle(self):
        # Keep a confirmed flat-floor pose current. No global search, pose reset,
        # velocity command, or new localization gate is introduced here.
        with self.lock:
            scan=self.scan
            if (self.request is not None or self.runtime.state != FloorState.READY
                    or self.supervisor is None or self.supervisor.state != SupervisorState.NAV
                    or self.busy() or not self.fresh_scan(scan)):
                return
            stamp=scan.header.stamp.to_nsec()
            now=time.monotonic()
            if now-self._idle_last_attempt < self.idle_refresh_sec or stamp == self._idle_scan_stamp:
                return
            self._idle_last_attempt=now
            self._idle_scan_stamp=stamp
        try:
            self.node.services.call(self.node.nomotion_name,self.node.nomotion_update)
        except Exception as error:
            # A transient refresh error alone must not cancel an otherwise valid
            # mission or falsely report a map change. Retry on a later scan.
            rospy.logwarn_throttle(5.,'idle AMCL refresh failed: %s',error)

    def run(self):
        while not rospy.is_shutdown():
            self.wake.wait(.2)
            self.wake.clear()
            with self.lock:
                request, generation = self.request, self.generation
                grid, scan, odom = self.latest_map, self.scan, self.odom
            if request is None:
                self.refresh_idle()
                continue
            if grid is None or not self.fresh_scan(scan) or not self.stationary():
                continue
            if self.runtime.map_state.current_fingerprint is None or self.busy():
                continue
            if self.node.initialpose_publisher.get_num_connections() == 0:
                continue
            with self.lock:
                if not self.current(generation):
                    continue
                self.request = None
            try:
                self.localize(generation, request, grid, scan, odom)
            except InterruptedError:
                pass
            except Exception as error:
                if self.current(generation):
                    self.publish('NEEDS_POSE', str(error))
                    with self.runtime.condition:
                        if self.runtime.state == FloorState.UNKNOWN:
                            self.runtime.publish_floor(
                                FloorState.UNKNOWN,
                                str(error),
                                self.runtime.current_floor or self.runtime.initial_floor,
                            )
                    rospy.logwarn('startup localization: %s', error)

    def localize(self, generation, request, grid, scan, odom):
        identity = fingerprint_occupancy_grid(grid, Nanoseconds(rospy.Time.now().to_nsec())).identity()
        if identity != self.runtime.map_state.current_fingerprint.identity():
            raise ValueError('observed map does not match selected floor')
        origin = grid.info.origin
        mode, pose = request
        matcher = None
        if mode == 'auto':
            matcher = ScanMatcher(np.array(grid.data).reshape(grid.info.height,grid.info.width), grid.info.resolution,
                                  (origin.position.x,origin.position.y,yaw(origin.orientation)),
                                  **rospy.get_param('~startup_matching', {}))
        if mode == 'auto':
            self.publish('SEARCHING', 'comparing scan with selected floor')
            match = matcher.search(self.scan_points(scan), lambda: not self.current(generation))
            if not self.current(generation):
                return
            if not match.unique:
                self.publish('AMBIGUOUS', 'use 2D Pose Estimate or retry automatic search',
                             score=match.score, hit_fraction=match.hit_fraction, margin=match.margin,
                             candidate=list(match.pose))
                return
            p0, p1 = odom.pose.pose.position, self.odom.pose.pose.position
            turn = yaw(odom.pose.pose.orientation)-yaw(self.odom.pose.pose.orientation)
            if (not self.stationary() or math.hypot(p0.x-p1.x,p0.y-p1.y) > .05
                    or abs(math.atan2(math.sin(turn),math.cos(turn))) > .03):
                raise ValueError('robot moved during search; retry while stationary')
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id = 'map'
            pose.pose.pose.position.x, pose.pose.pose.position.y = match.pose[:2]
            pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(match.pose[2]/2), math.cos(match.pose[2]/2)
            pose.pose.covariance[0] = pose.pose.covariance[7] = .04
            pose.pose.covariance[35] = .03
        with self.lock, self.runtime.condition:
            if not self.current(generation) or self.busy():
                return
            pose.header.stamp = rospy.Time.now()
            self.runtime.epoch += 1
            self.runtime.active_epoch = self.runtime.epoch
            self.runtime.arm_localization(pose.header.stamp.to_nsec())
            self.runtime.publish_floor(FloorState.UNKNOWN, 'checking '+mode+' localization',
                                       self.runtime.current_floor or self.runtime.initial_floor)
            self.node.initialpose_publisher.publish(pose)
            wait_reason = ('waiting for fresh AMCL pose, recent scan, and current map-to-base TF'
                           if mode == 'manual'
                           else 'waiting for fresh AMCL pose, scan agreement, and TF')
            self.publish('VERIFYING', wait_reason, source=mode,
                         scan_match_required=(mode == 'auto'))
        deadline = time.monotonic()+self.node.transaction_timeout
        marker = pose.header.stamp.to_nsec()
        while self.current(generation) and time.monotonic() < deadline:
            if self.busy():
                raise ValueError('action became active during localization')
            self.node.services.call(self.node.nomotion_name, self.node.nomotion_update)
            fence = max(marker, rospy.Time.now().to_nsec())
            # AMCL can consume the request before the RPC response reaches us.
            # Reissue on fresh scans instead of waiting the entire transaction
            # for an update that a stationary AMCL will not produce by itself.
            update_deadline = min(deadline, time.monotonic()+.5)
            while self.current(generation) and time.monotonic() < update_deadline:
                with self.runtime.condition:
                    if self.runtime.has_pose_newer_than(fence):
                        marker = self.runtime.pose_high_water_ns(fence)
                        break
                self.wake.wait(.05)
                self.wake.clear()
            with self.lock, self.runtime.condition:
                evidence = self.runtime.localization_evidence(require_scan_tf=(mode == 'auto'))
                current_pose, current_scan = self.pose, self.scan
                if not self.current(generation):
                    return
                if (evidence is None or not evidence.ready or not self.fresh(current_pose)
                        or not self.fresh_scan(current_scan)):
                    continue
                if mode == 'manual' and not self.map_to_base_tf_available():
                    continue
                p, q = current_pose.pose.pose.position, current_pose.pose.pose.orientation
                scan_score = scan_hit = None
                if mode == 'auto':
                    scores, hit = matcher.score(
                        [(p.x,p.y,yaw(q))], matcher.points(self.scan_points(current_scan)))
                    if hit[0] < matcher.min_hit or scores[0] < matcher.min_hit:
                        raise ValueError('pose and scan do not match map; adjust position/direction')
                    scan_score, scan_hit = float(scores[0]), float(hit[0])
            # No map change: clear obsolete costmap data once, then release READY.
            self.node.services.call(self.node.clear_costmaps_name, self.node.clear_costmaps)
            with self.lock, self.runtime.condition:
                if not self.current(generation) or self.busy():
                    return
                evidence = self.runtime.localization_evidence(require_scan_tf=(mode == 'auto'))
                if evidence is None or not evidence.ready:
                    continue
                if mode == 'manual' and not self.map_to_base_tf_available():
                    continue
                self.runtime.finish_transition(FloorState.READY, mode+' localization ready', self.runtime.current_floor)
                self.publish('READY', 'localization ready', source=mode, x=p.x, y=p.y, yaw=yaw(q),
                             scan_match_required=(mode == 'auto'),
                             scan_match_verified=(mode == 'auto'),
                             hit_fraction=scan_hit, score=scan_score)
            return
        if self.current(generation):
            gaps = self.readiness_gaps(mode)
            detail = ', '.join(gaps) if gaps else 'localization did not converge'
            raise ValueError('localization timeout; still waiting for {}'.format(detail))
