import json
import math
import struct 
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32, Header, String, Bool
from nav2_msgs.msg import CollisionMonitorState
from smart_delivery_core.atomic_wheel_feedback import AtomicWheelReceiver
from smart_delivery_core.odom_transport import LOCAL_ODOM_QOS

from hailo_vision.semantic_protocol import (
    closest_timestamped_item,
    parse_semantic_payload,
    scan_sync_safety_multiplier,
    semantic_data_age,
    semantic_health_state,
)
from hailo_vision.pipeline_metrics import PipelineMetrics
from hailo_vision.recovery_lease import LocalizationSpeedLimit, RecoveryLease
from smart_delivery_core.wheel_feedback import WheelStopEvidence
from hailo_vision.semantic_association import TargetRangeHistory, range_association

class SensorFusionNode(Node):
    def __init__(self):
        super().__init__('sensor_fusion_node')
        
        self.latest_semantic_data = []
        self.latest_semantic_stamp_ns = None
        self.latest_semantic_received_at = None
        self.last_semantic_source_stamp_ns = None
        self.semantic_started_at = time.monotonic()
        self.semantic_health_state = 'starting'
        self.last_semantic_error_at = 0.0
        self.last_sync_warning_at = 0.0
        self.scan_unmatched_since = None
        self.scan_history = deque()
        self.last_person_limit_at = None
        self.held_person_multiplier = 1.0
        self.person_safety_state = 'clear'
        self.target_ranges = TargetRangeHistory()
        self.association_diagnostics = {}
        self.last_stop_association = {}
        self.pipeline_metrics = PipelineMetrics(time.monotonic())
        self.last_pipeline_report_at = time.monotonic()
        self.semantic_sequence = None
        self.recovery_lease = RecoveryLease()
        self.recovery_stop = WheelStopEvidence(time.monotonic())
        self.recovery_odom_at = None
        self.recovery_odom_stamp_ns = None
        self.recovery_odom_stopped = False
        self.recovery_last_nonzero_cmd_at = time.monotonic()
        self.recovery_handoff = False
        self.recovery_last_release = {}
        self.recovery_action_status = {}
        self.recovery_cancel_pending = {}
        self.recovery_cancel_confirmed = {}
        self.recovery_cancel_probe_at = 0.0
        self.localization_speed_limit = LocalizationSpeedLimit()

        self.declare_parameter('semantic_timeout_sec', 0.80)
        self.declare_parameter('semantic_recovery_timeout_sec', 0.40)
        self.declare_parameter('semantic_max_sync_skew_sec', 0.20)
        self.declare_parameter('semantic_stale_speed_multiplier', 0.50)
        self.declare_parameter('semantic_hard_stop_timeout_sec', 2.00)
        self.declare_parameter('semantic_scan_history_sec', 1.00)
        self.declare_parameter('semantic_scan_miss_grace_sec', 0.60)
        self.declare_parameter('person_clear_hold_sec', 0.50)
        self.semantic_timeout_sec = float(
            self.get_parameter('semantic_timeout_sec').value
        )
        self.semantic_recovery_timeout_sec = float(
            self.get_parameter('semantic_recovery_timeout_sec').value
        )
        self.semantic_max_sync_skew_sec = float(
            self.get_parameter('semantic_max_sync_skew_sec').value
        )
        self.semantic_stale_speed_multiplier = float(
            self.get_parameter('semantic_stale_speed_multiplier').value
        )
        self.semantic_hard_stop_timeout_sec = float(
            self.get_parameter('semantic_hard_stop_timeout_sec').value
        )
        self.semantic_scan_history_sec = float(
            self.get_parameter('semantic_scan_history_sec').value
        )
        self.semantic_scan_miss_grace_sec = float(
            self.get_parameter('semantic_scan_miss_grace_sec').value
        )
        self.person_clear_hold_sec = float(
            self.get_parameter('person_clear_hold_sec').value
        )
        if not (
            0 < self.semantic_recovery_timeout_sec
            < self.semantic_timeout_sec
            < self.semantic_hard_stop_timeout_sec
        ):
            raise ValueError(
                '語意逾時門檻須符合 0 < recovery < soft timeout < hard-stop timeout'
            )
        if self.semantic_max_sync_skew_sec < 0:
            raise ValueError('語意與雷達最大時間差不得小於 0')
        if not 0 <= self.semantic_stale_speed_multiplier <= 1:
            raise ValueError('語意逾時速度乘數必須介於 0 到 1')
        if self.semantic_scan_history_sec <= self.semantic_max_sync_skew_sec:
            raise ValueError('雷達歷史長度必須大於語意與雷達最大時間差')
        if self.semantic_scan_miss_grace_sec < 0:
            raise ValueError('語意與雷達同步缺漏寬限不得小於 0')
        if self.person_clear_hold_sec < 0:
            raise ValueError('人員減速保持時間不得小於 0')
        
        # 🌟 速度控制乘數
        self.speed_multiplier = 1.0

        # 🌟 玻璃專屬防護機制 (連續計數器)
        self.glass_hit_count = 0
        self.GLASS_HIT_MAX = 5    # 最高累積信任度
        self.GLASS_HIT_THRESH = 3 # 達標門檻：連續看到才發布

        # 1. 訂閱情報與點雲
        self.sub_vision = self.create_subscription(String, '/vision/semantic_info', self.vision_callback, 10)
        self.sub_scan = self.create_subscription(LaserScan, '/scan_filtered', self.scan_callback, 10)
        
        # 2. 訂閱與發布速度 (確保 cmd_vel_to_serial 訂閱的是 /chassis_cmd_vel！)
        self.sub_nav2_cmd = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.pub_safe_cmd = self.create_publisher(Twist, '/chassis_cmd_vel', 10)
        self.station_inhibited=False
        self.create_subscription(Bool,'/delivery/station_motion_inhibited',self.station_pause_callback,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.recovery_guard_pub = self.create_publisher(
            String, '/localization/recovery_motion_guard', 1
        )
        self.create_subscription(
            String, '/localization/recovery_motion_lease', self.recovery_lease_callback, 1
        )
        self.atomic_wheels = AtomicWheelReceiver(None, self.recovery_stop)
        self.create_subscription(String, '/chassis/wheel_sample', self.atomic_wheel_callback, LOCAL_ODOM_QOS)
        self.near_stop_until = 0.
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state', self.collision_state_callback, 10)
        self.create_subscription(Odometry, '/odom', self.recovery_odom_callback, 20)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        for action in ('navigate_to_pose', 'navigate_through_poses', 'spin'):
            self.create_subscription(
                GoalStatusArray, f'/{action}/_action/status',
                self.recovery_status_callback(action), status_qos
            )
        self.recovery_cancel_clients = {
            name: self.create_client(CancelGoal, f'/{name}/_action/cancel_goal')
            for name in ('navigate_to_pose', 'navigate_through_poses', 'spin')
        }
        self.pub_speed_multiplier = self.create_publisher(
            Float32, '/semantic/speed_multiplier', 10
        )
        self.create_subscription(Float32, '/localization/speed_limit', self.localization_limit_callback, 1)

        # 3. 發布虛擬玻璃點雲給 Nav2 代價地圖
        self.pub_virtual_glass = self.create_publisher(PointCloud2, '/visual_glass', 10)
        self.pipeline_pub = self.create_publisher(String, '/semantic/pipeline_health', 1)
        self.semantic_watchdog_timer = self.create_timer(
            0.1, self.semantic_watchdog_callback
        )

        self.get_logger().info('🧠 融合節點啟動：極速煞車攔截器與虛擬牆壁建造者已上線！')

    def vision_callback(self, msg):
        self.pipeline_metrics.observe('semantic', time.monotonic())
        try:
            packet = parse_semantic_payload(msg.data)
            self.semantic_sequence = packet.sequence
            if packet.stamp_ns is not None:
                self.pipeline_metrics.measure(
                    'source_age_at_receive_sec',
                    (self.get_clock().now().nanoseconds - packet.stamp_ns) / 1e9,
                )
            if (
                packet.stamp_ns is not None
                and self.last_semantic_source_stamp_ns is not None
                and packet.stamp_ns <= self.last_semantic_source_stamp_ns
            ):
                return
            self.latest_semantic_data = packet.detections
            self.latest_semantic_stamp_ns = packet.stamp_ns
            self.latest_semantic_received_at = time.monotonic()
            if packet.stamp_ns is not None:
                self.last_semantic_source_stamp_ns = packet.stamp_ns
            matching_scan = self._matching_scan(packet.stamp_ns)
            if matching_scan is None:
                now = time.monotonic()
                if self.scan_unmatched_since is None:
                    self.scan_unmatched_since = now
                unmatched_age = now - self.scan_unmatched_since
                next_multiplier = scan_sync_safety_multiplier(
                    self.speed_multiplier,
                    unmatched_age,
                    self.semantic_scan_miss_grace_sec,
                    self.semantic_stale_speed_multiplier,
                )
                if (
                    unmatched_age >= self.semantic_scan_miss_grace_sec
                    and now - self.last_sync_warning_at >= 10.0
                ):
                    self.get_logger().warning(
                        '語意影像與雷達持續無法同步 '
                        f'{unmatched_age:.2f}s，採保守半速'
                    )
                    self.last_sync_warning_at = now
                if next_multiplier < self.speed_multiplier:
                    self._set_speed_multiplier(
                        next_multiplier,
                        reason='scan_unmatched_persistent',
                    )
                return
            self.scan_unmatched_since = None
            self._process_semantic_data(packet.detections, matching_scan)
        except (TypeError, ValueError, json.JSONDecodeError) as exc:
            now = time.monotonic()
            if now - self.last_semantic_error_at >= 10.0:
                self.get_logger().warning(f'無效的語意資料，已忽略: {exc}')
                self.last_semantic_error_at = now

    def semantic_age(self, now=None):
        now = time.monotonic() if now is None else now
        reference = self.latest_semantic_received_at
        if reference is None:
            reference = self.semantic_started_at
        receipt_age = max(0.0, now - reference)
        return semantic_data_age(
            receipt_age,
            source_stamp_ns=self.latest_semantic_stamp_ns,
            now_ns=self.get_clock().now().nanoseconds,
        )

    def semantic_speed_limit(self, now=None):
        state = semantic_health_state(
            self.semantic_age(now),
            self.semantic_health_state,
            self.semantic_timeout_sec,
            self.semantic_recovery_timeout_sec,
            self.semantic_hard_stop_timeout_sec,
        )
        if state == 'stopped':
            return 0.0
        if state == 'stale':
            return self.semantic_stale_speed_multiplier
        return 1.0

    def semantic_watchdog_callback(self):
        now = time.monotonic()
        if self.localization_speed_limit.limit(now) == 0.0:
            self.pub_safe_cmd.publish(Twist())
        if self.recovery_lease.enabled:
            if self.recovery_lease.blocked(now):
                self.pub_safe_cmd.publish(Twist())
            self.recovery_handoff_probe(now)
            self.publish_recovery_guard(now)
        self.pipeline_metrics.observe('watchdog', now)
        if now - self.last_pipeline_report_at >= 1.0:
            payload = self.pipeline_metrics.snapshot(now)
            payload['sequence'] = self.semantic_sequence
            payload['source_age_sec'] = round(self.semantic_age(now), 3)
            payload['effective_speed_multiplier'] = min(
                self.speed_multiplier, self.semantic_speed_limit(now),
                self.localization_speed_limit.limit(now),
            )
            payload['localization_speed_limit'] = self.localization_speed_limit.limit(now)
            payload['recovery_guard_blocked'] = self.recovery_lease.blocked(now)
            payload['association'] = getattr(self,'association_diagnostics',{})
            payload['last_stop_association'] = getattr(self,'last_stop_association',{})
            if payload['recovery_guard_blocked']:
                payload['effective_speed_multiplier'] = 0.0
            message = String()
            message.data = json.dumps(payload)
            self.pipeline_pub.publish(message)
            self.last_pipeline_report_at = now
        next_state = semantic_health_state(
            self.semantic_age(),
            self.semantic_health_state,
            self.semantic_timeout_sec,
            self.semantic_recovery_timeout_sec,
            self.semantic_hard_stop_timeout_sec,
        )
        if self.latest_semantic_received_at is None and next_state == 'healthy':
            next_state = 'starting'

        if next_state == self.semantic_health_state:
            return
        if next_state == 'healthy':
            self.get_logger().info('語意資料已恢復為即時狀態')
        elif next_state == 'stale':
            speed_percent = round(self.semantic_stale_speed_multiplier * 100)
            self.get_logger().warning(
                f'語意資料已逾時，停止使用舊偵測並限制車速為 {speed_percent}%'
            )
        else:
            self.get_logger().error('語意資料持續逾時，已輸出零速命令')
            self.pub_safe_cmd.publish(Twist())
        self.semantic_health_state = next_state

    def cmd_vel_callback(self, msg):
        if getattr(self,'station_inhibited',False):
            self.pub_safe_cmd.publish(Twist());return
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        if any(not math.isfinite(v) or abs(v) > 1e-6 for v in values):
            self.recovery_last_nonzero_cmd_at = time.monotonic()
        if not all(math.isfinite(v) for v in values):
            self.pub_safe_cmd.publish(Twist())
            return
        lease = self.recovery_lease
        if lease.blocked(time.monotonic()) or time.monotonic() < getattr(self, 'near_stop_until', 0.):
            self.pub_safe_cmd.publish(Twist())
            return
        effective_multiplier = min(
            self.speed_multiplier,
            self.semantic_speed_limit(),
            self.localization_speed_limit.limit(time.monotonic()),
        )
        real_cmd = Twist()
        real_cmd.linear.x = msg.linear.x * effective_multiplier
        real_cmd.linear.y = msg.linear.y * effective_multiplier
        real_cmd.angular.z = msg.angular.z * effective_multiplier
        if 0 < self.localization_speed_limit.limit(time.monotonic()) <= .4:
            norm = math.hypot(real_cmd.linear.x, real_cmd.linear.y)
            if norm > .20:
                real_cmd.linear.x *= .20/norm
                real_cmd.linear.y *= .20/norm
        if lease.enabled:
            # Translation permission never authorizes other motion or a speed
            # above the agreed cap; semantic stop/reduction still applies.
            real_cmd.linear.x = real_cmd.angular.z = 0.0
            real_cmd.linear.y = max(-0.25, min(0.25, msg.linear.y)) * effective_multiplier
        self.pub_safe_cmd.publish(real_cmd)

    def station_pause_callback(self, message):
        self.station_inhibited=bool(message.data)
        if self.station_inhibited:self.pub_safe_cmd.publish(Twist())

    def localization_limit_callback(self, message):
        self.localization_speed_limit.observe(message.data, time.monotonic())
        if self.localization_speed_limit.value == 0.0:
            self.pub_safe_cmd.publish(Twist())

    def recovery_lease_callback(self, message):
        try:
            payload = json.loads(message.data)
            now = time.monotonic()
            if payload.get('active') is False and self.recovery_lease.enabled:
                if self.recovery_disarm_blockers(now):
                    self.pub_safe_cmd.publish(Twist())
                    self.publish_recovery_guard(now)
                    return
            was_enabled = self.recovery_lease.enabled
            previous_owner = self.recovery_lease.owner
            if self.recovery_lease.receive(payload, now):
                # Flush any preceding spin/navigation velocity before arming.
                if payload.get('active') is True and not was_enabled:
                    self.pub_safe_cmd.publish(Twist())
                    self.recovery_stop.reset()
                    self.recovery_last_nonzero_cmd_at = now
                if (payload.get('handoff') is True
                        and previous_owner != self.recovery_lease.owner):
                    self.recovery_handoff = True
                    self.recovery_cancel_confirmed = {}
                    self.recovery_stop.reset()
                    self.recovery_last_nonzero_cmd_at = now
                    self.pub_safe_cmd.publish(Twist())
                    self.recovery_handoff_probe(now)
                if not self.recovery_lease.enabled:
                    self.recovery_handoff = False
                    self.recovery_last_release = {'released_token': payload.get('token'),
                                                  'released_owner': payload.get('owner')}
                self.publish_recovery_guard(time.monotonic())
        except (ValueError, TypeError, AttributeError):
            self.pub_safe_cmd.publish(Twist())

    def publish_recovery_guard(self, now):
        message = String()
        message.data = json.dumps({
            'token': self.recovery_lease.token,
            'active': self.recovery_lease.enabled,
            'blocked': self.recovery_lease.blocked(now),
            'faulted': self.recovery_lease.faulted,
            'owner': self.recovery_lease.owner,
            'producer_age_sec': (None if self.recovery_lease.received_at is None
                                 else round(now - self.recovery_lease.received_at, 3)),
            'zero_wheel_groups': self.recovery_stop.zero_groups,
            'disarm_blockers': self.recovery_disarm_blockers(now),
            **self.recovery_last_release,
            'handoff_action_confirmations': {
                name: round(now - item[1], 3)
                for name, item in self.recovery_cancel_confirmed.items()},
        })
        self.recovery_guard_pub.publish(message)

    def recovery_feedback_callback(self, message):
        self.recovery_stop.observe(message.data, time.monotonic())

    def atomic_wheel_callback(self, message):
        try:
            self.atomic_wheels.observe(json.loads(message.data),
                self.get_clock().now().nanoseconds, time.monotonic())
        except (ValueError, TypeError):
            return

    def collision_state_callback(self, message):
        if message.action_type == 1 and message.polygon_name == 'NearFootprintStop':
            self.near_stop_until = time.monotonic()+.75
            self.pub_safe_cmd.publish(Twist())

    def recovery_odom_callback(self, message):
        self.recovery_odom_at = time.monotonic()
        self.recovery_odom_stamp_ns = (message.header.stamp.sec * 1_000_000_000
                                      + message.header.stamp.nanosec)
        t = message.twist.twist
        values = (t.linear.x, t.linear.y, t.angular.z)
        self.recovery_odom_stopped = (all(math.isfinite(v) for v in values)
                                     and math.hypot(*values[:2]) <= .01
                                     and abs(values[2]) <= .02)
        if not self.recovery_odom_stopped:
            self.recovery_stop.reset()

    def recovery_status_callback(self, name):
        def callback(message, info):
            publishers = self.get_publishers_info_by_topic(f'/{name}/_action/status')
            if len(publishers) != 1:
                self.recovery_action_status.pop(name, None)
                return
            gid = tuple(publishers[0].endpoint_gid)
            # Jazzy MessageInfo is a dictionary without publisher_gid. Capture
            # graph generation and reject out-of-order status source timestamps.
            stamp = info.get('source_timestamp', 0)
            previous = self.recovery_action_status.get(name)
            if previous and previous[1] == gid and len(previous) > 2 and stamp < previous[2]:
                return
            self.recovery_action_status[name] = (
                any(s.status in (1, 2, 3) for s in message.status_list),
                gid, stamp,
            )
        return callback

    def recovery_handoff_probe(self, now):
        """Confirm cancel-all independently; an unused action may have no status.

        Nav2 SimpleActionServer accepts cancellation of every active goal.
        A fresh empty cancel response is required even with cached idle status;
        a known CANCELING goal still waits for its terminal status event.
        """
        if not self.recovery_handoff or now - self.recovery_cancel_probe_at < .5:
            return
        self.recovery_cancel_probe_at = now
        for name, client in self.recovery_cancel_clients.items():
            pending = self.recovery_cancel_pending.get(name)
            if pending:
                if now - pending[1] <= 2.0:
                    continue
                client.remove_pending_request(pending[0])
                self.recovery_cancel_pending.pop(name, None)
            publishers = self.get_publishers_info_by_topic(f'/{name}/_action/status')
            if not client.service_is_ready() or len(publishers) != 1:
                self.recovery_cancel_confirmed.pop(name, None)
                continue
            gid = tuple(publishers[0].endpoint_gid)
            future = client.call_async(CancelGoal.Request())
            self.recovery_cancel_pending[name] = (future, now)
            future.add_done_callback(self.recovery_cancel_callback(name, gid, self.recovery_lease.owner))

    def recovery_cancel_callback(self, name, gid, owner):
        def callback(future):
            pending = self.recovery_cancel_pending.get(name)
            if pending is None or pending[0] is not future:
                return
            self.recovery_cancel_pending.pop(name, None)
            if not self.recovery_handoff or self.recovery_lease.owner != owner:
                return
            try:
                response = future.result()
                if response.return_code == 0 and not response.goals_canceling:
                    self.recovery_cancel_confirmed[name] = (gid, time.monotonic())
                else:
                    self.recovery_cancel_confirmed.pop(name, None)
            except Exception:
                self.recovery_cancel_confirmed.pop(name, None)
        return callback

    def recovery_disarm_blockers(self, now):
        blockers = []
        stamp = self.recovery_odom_stamp_ns
        age = None if stamp is None else (self.get_clock().now().nanoseconds - stamp) / 1e9
        if (self.recovery_odom_at is None or not 0 <= now - self.recovery_odom_at <= .25
                or age is None or not -.1 <= age <= .25 or not self.recovery_odom_stopped):
            blockers.append('odom_not_fresh_stopped')
            self.recovery_stop.reset()
        if not self.recovery_stop.ready(now):
            blockers.append('need_three_independent_zero_wheel_groups_over_1s')
        if now - self.recovery_last_nonzero_cmd_at < 1.0:
            blockers.append('input_velocity_not_quiet_for_1s')
        if self.recovery_handoff:
            for name in ('navigate_to_pose', 'navigate_through_poses', 'spin'):
                status = self.recovery_action_status.get(name)
                publishers = self.get_publishers_info_by_topic(f'/{name}/_action/status')
                confirmation = self.recovery_cancel_confirmed.get(name)
                gid = tuple(publishers[0].endpoint_gid) if len(publishers) == 1 else None
                active = status is not None and status[1] == gid and status[0]
                if (gid is None or confirmation is None or confirmation[0] != gid
                        or not 0 <= now - confirmation[1] <= 2.0 or active):
                    blockers.append(f'{name}_not_confirmed_idle')
        return blockers

    def scan_callback(self, scan_msg):
        self.pipeline_metrics.observe('scan_filtered', time.monotonic())
        scan_stamp_ns = (
            scan_msg.header.stamp.sec * 1_000_000_000
            + scan_msg.header.stamp.nanosec
        )
        self.scan_history.append((scan_stamp_ns, scan_msg))
        oldest_allowed = scan_stamp_ns - int(self.semantic_scan_history_sec * 1e9)
        while self.scan_history and self.scan_history[0][0] < oldest_allowed:
            self.scan_history.popleft()

    def _matching_scan(self, semantic_stamp_ns):
        match = closest_timestamped_item(
            self.scan_history,
            semantic_stamp_ns,
            self.semantic_max_sync_skew_sec,
        )
        return None if match is None else match[1]

    def _apply_person_clear_hold(self, detected_multiplier):
        now = time.monotonic()
        if detected_multiplier < 1.0:
            self.last_person_limit_at = now
            self.held_person_multiplier = detected_multiplier
            return detected_multiplier
        if (
            self.last_person_limit_at is not None
            and now - self.last_person_limit_at <= self.person_clear_hold_sec
        ):
            return self.held_person_multiplier
        self.last_person_limit_at = None
        self.held_person_multiplier = 1.0
        return 1.0

    def _set_speed_multiplier(self, multiplier, reason='clear'):
        multiplier = max(0.0, min(1.0, float(multiplier)))
        previous_state = self.person_safety_state
        if multiplier <= 0.0:
            next_state = 'stopped'
        elif multiplier < 1.0:
            next_state = 'slowed'
        else:
            next_state = 'clear'

        self.speed_multiplier = multiplier
        status = Float32()
        status.data = multiplier
        self.pub_speed_multiplier.publish(status)

        if next_state == previous_state:
            return
        if next_state == 'stopped':
            self.get_logger().warning(f'🛑 語意安全煞停（{reason}）')
            self.pub_safe_cmd.publish(Twist())
        elif next_state == 'slowed':
            self.get_logger().info(
                f'⚠️ 語意安全減速至 {round(multiplier * 100)}%（{reason}）'
            )
        else:
            self.get_logger().info('✅ 語意安全區域已清空，恢復導航速度')
        self.person_safety_state = next_state

    def _process_semantic_data(self, detections, scan_msg):
        if self.semantic_age() > self.semantic_timeout_sec:
            self.latest_semantic_data = []
            self._set_speed_multiplier(
                min(self.speed_multiplier, self.semantic_stale_speed_multiplier),
                reason='semantic_stale',
            )
            self._update_glass_tracker([], scan_msg.header)
            return

        now = time.monotonic()
        self.target_ranges.begin_frame(now)
        scan_ns = scan_msg.header.stamp.sec*1_000_000_000+scan_msg.header.stamp.nanosec
        self.association_diagnostics = dict(sequence=self.semantic_sequence,
            semantic_stamp_ns=self.latest_semantic_stamp_ns,scan_stamp_ns=scan_ns,
            sync_skew_sec=(round((scan_ns-self.latest_semantic_stamp_ns)/1e9,4)
                if self.latest_semantic_stamp_ns is not None else None),targets=[])
        if not detections:
            self._set_speed_multiplier(self._apply_person_clear_hold(1.0))
            self._update_glass_tracker([], scan_msg.header)
            return

        current_multiplier = 1.0
        person_limit_reason = 'clear'
        glass_points_this_frame = [] # 記錄這幀看到的有效玻璃座標

        for target in detections:
            cls_id = target['id']
            display_angle_deg = target['angle']

            # 鏡像修正與 Index 計算
            LIDAR_DIR_MULTIPLIER = -1.0  
            lidar_target_angle_deg = 180.0 + (display_angle_deg * LIDAR_DIR_MULTIPLIER)
            lidar_target_angle_rad = math.radians(lidar_target_angle_deg % 360.0)
            
            raw_dist, diagnostic = range_association(target,scan_msg)
            diagnostic.update(class_id=cls_id,score=target.get('score'),
                angle_deg=display_angle_deg,bbox_width=target['bbox_width'])
            if len(self.association_diagnostics['targets']) < 16:
                self.association_diagnostics['targets'].append(diagnostic)
            if raw_dist is None:
                continue

            # ==========================================
            # 🛡️ 玻璃專屬處理 (ID: 10)
            # ==========================================
            if cls_id == 10:
                # 防護一：面積與深度交集 (太遠或 Bbox 太小，視為幻覺)
                if raw_dist > 2.0 or target['bbox_width'] < 100:
                    continue 
                
                # 計算出玻璃相對於雷達的 X, Y 座標
                glass_x = raw_dist * math.cos(lidar_target_angle_rad)
                glass_y = raw_dist * math.sin(lidar_target_angle_rad)
                glass_points_this_frame.append((glass_x, glass_y))
                continue # 玻璃不參與減速邏輯，交給 Costmap 處理

            # 紀錄其他目標的歷史
            smooth_dist, track = self.target_ranges.observe(target,raw_dist,now)
            diagnostic.update(track=track,held_distance_m=round(smooth_dist,3))
            diagnostic.update(self.target_ranges.diagnostics(track))

            # 禮讓邏輯 (人、車等)
            if cls_id in [0, 2, 3, 4]:
                if smooth_dist < 0.6:
                    current_multiplier = 0.0
                    person_limit_reason = f'優先禮讓目標距離 {smooth_dist:.2f} m'
                elif smooth_dist < 1.5:
                    current_multiplier = min(current_multiplier, 0.5)
                    if current_multiplier > 0.0:
                        person_limit_reason = f'優先禮讓目標距離 {smooth_dist:.2f} m'

        # 更新全局速度與玻璃追蹤
        current_multiplier = self._apply_person_clear_hold(current_multiplier)
        self.association_diagnostics['detected_multiplier'] = current_multiplier
        if current_multiplier == 0.:
            self.last_stop_association = dict(self.association_diagnostics)
        self._set_speed_multiplier(current_multiplier, person_limit_reason)
        self._update_glass_tracker(glass_points_this_frame, scan_msg.header)

    def _update_glass_tracker(self, glass_points, header=None):
        """🛡️ 防護二與三：連續計數器與動態權重衰減"""
        if glass_points:
            # Hit (命中)：一次加 2 分，快速建立信任
            self.glass_hit_count = min(self.glass_hit_count + 2, self.GLASS_HIT_MAX)
        else:
            # Miss (丟失)：一次扣 1 分，容許模型偶爾眨眼
            self.glass_hit_count = max(self.glass_hit_count - 1, 0)

        # 如果沒有 header (例如沒收到語意資訊時)，建立一個預設的
        if header is None:
            header = Header()
            header.frame_id = "laser"
            header.stamp = self.get_clock().now().to_msg()

        # 當計數器達標，發布虛擬牆壁
        if self.glass_hit_count >= self.GLASS_HIT_THRESH and glass_points:
            self._publish_pointcloud(glass_points, header)
        else:
            # 未達標或衰減歸零，發布「空點雲」
            self._publish_pointcloud([], header)

    def _publish_pointcloud(self, points_2d, header):
        """將 2D 座標轉換為一堵寬度 40cm 的虛擬 3D 牆壁發布"""
        msg = PointCloud2()
        msg.header = header 
        msg.height = 1
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1)
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.is_dense = True

        if not points_2d:
            msg.width = 0
            msg.row_step = 0
            msg.data = b''
            self.pub_virtual_glass.publish(msg)
            return

        packed_points = []
        for (x, y) in points_2d:
            # 在中心點的左右各延伸 20cm，確保 Costmap 能畫出一道實體牆壁，不會漏縫
            angle = math.atan2(y, x)
            for offset in np.linspace(-0.2, 0.2, 5): 
                px = x - offset * math.sin(angle)
                py = y + offset * math.cos(angle)
                pz = 0.0 # 高度貼齊雷達平面
                packed_points.append(struct.pack('fff', px, py, pz))
        
        msg.width = len(packed_points)
        msg.row_step = msg.point_step * msg.width
        msg.data = b''.join(packed_points)
        
        self.pub_virtual_glass.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SensorFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == '__main__':
    main()
