#!/usr/bin/env python3
"""Capture MoveIt / controller error snapshots to disk immediately (unbuffered).

Subscribes to /rosout, trajectory action status topics, and /joint_states.
Whenever MoveIt, jearm_controller, controller_manager, or JeZmqSystemHardware
logs an ERROR/FATAL (or key execution-failure WARN), or when a trajectory
action goal transitions to ABORTED/CANCELED, this node immediately flushes an
incident report (recent context + joint state + 2 s of follow-up logs) to
<log_dir>/moveit_errors_YYYY-MM-DD.log so failures are never lost to terminal
scrollback or spdlog 4 KB buffering.
"""

from collections import deque
from datetime import datetime
from pathlib import Path
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from rcl_interfaces.msg import Log
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState


LEVEL_NAMES = {
    10: 'DEBUG',
    20: 'INFO',
    30: 'WARN',
    40: 'ERROR',
    50: 'FATAL',
}

STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}

WATCHED_LOGGER_PREFIXES = (
    'move_group',
    'moveit',
    'jearm_controller',
    'controller_manager',
    'JeZmqSystemHardware',
    'mk2_shared_clock_control_node',
    'mk2_state_bridge',
    'mk2_control_owner',
    'cartesian_path_diagnoser',
    'je_arm_pcb_inspection_sm',
)

WARN_FAILURE_KEYWORDS = (
    'aborted',
    'abort',
    'failed',
    'fail',
    'timeout',
    'timed out',
    'timed_out',
    'tolerance',
    'violated',
    'rejected',
    'fault',
    'control_failed',
    'invalid',
    'stale',
    'bad_time',
    'dropped',
    'disab',
)


def _format_stamp(sec: int, nanosec: int) -> str:
    if sec <= 0:
        return datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
    dt = datetime.fromtimestamp(sec + nanosec * 1e-9)
    return dt.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]


def _format_uuid(uuid_bytes) -> str:
    return ''.join(f'{b:02x}' for b in uuid_bytes)


class MoveItErrorLogger(Node):
    def __init__(self) -> None:
        super().__init__('moveit_error_logger')

        default_dir = str(Path.home() / 'ros2_ws' / 'log' / 'moveit_errors')
        self._log_dir = Path(self.declare_parameter('log_dir', default_dir).value)
        self._context_lines = int(self.declare_parameter('context_lines', 80).value)
        self._trailing_sec = float(self.declare_parameter('trailing_sec', 2.5).value)
        self._log_dir.mkdir(parents=True, exist_ok=True)

        self._ring: deque[str] = deque(maxlen=max(self._context_lines, 20))
        self._latest_joint_state: str = '<no /joint_states received>'
        self._goal_status: dict[str, int] = {}
        self._incident_active_until: float = 0.0
        self._active_file = None
        self._active_date: str = ''

        self.create_subscription(Log, '/rosout', self._on_rosout, 200)
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)

        status_qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            GoalStatusArray,
            '/jearm_controller/follow_joint_trajectory/_action/status',
            lambda msg: self._on_goal_status('jearm_controller', msg),
            status_qos,
        )
        self.create_subscription(
            GoalStatusArray,
            '/execute_trajectory/_action/status',
            lambda msg: self._on_goal_status('execute_trajectory', msg),
            status_qos,
        )

        self.get_logger().info(
            f'MoveIt error logger active; incident snapshots -> {self._log_dir}'
        )

    def _get_log_file(self):
        today = datetime.now().strftime('%Y-%m-%d')
        if self._active_file is not None and self._active_date == today:
            return self._active_file
        if self._active_file is not None:
            try:
                self._active_file.close()
            except OSError:
                pass
        path = self._log_dir / f'moveit_errors_{today}.log'
        self._active_file = path.open('a', encoding='utf-8', buffering=1)
        self._active_date = today
        return self._active_file

    def _on_joint_state(self, msg: JointState) -> None:
        parts = []
        for idx, name in enumerate(msg.name):
            pos = msg.position[idx] if idx < len(msg.position) else float('nan')
            vel = msg.velocity[idx] if idx < len(msg.velocity) else None
            if vel is not None:
                parts.append(f'{name}={pos:.4f}(v={vel:.3f})')
            else:
                parts.append(f'{name}={pos:.4f}')
        self._latest_joint_state = ', '.join(parts)

    def _is_watched_logger(self, logger_name: str) -> bool:
        return any(logger_name.startswith(prefix) for prefix in WATCHED_LOGGER_PREFIXES)

    def _should_trigger_on_log(self, msg: Log) -> bool:
        if msg.name == 'moveit_error_logger':
            return False
        if msg.level >= 40:  # ERROR or FATAL
            return self._is_watched_logger(msg.name)
        if msg.level == 30 and self._is_watched_logger(msg.name):
            lowered = msg.msg.lower()
            return any(kw in lowered for kw in WARN_FAILURE_KEYWORDS)
        return False

    def _trigger_incident(self, reason: str) -> None:
        now_mono = time.monotonic()
        fp = self._get_log_file()
        if now_mono <= self._incident_active_until:
            # Extend trailing capture window inside the current incident block.
            self._incident_active_until = now_mono + self._trailing_sec
            fp.write(f'  [TRIGGER+] {datetime.now().strftime("%H:%M:%S.%f")[:-3]} {reason}\n')
            fp.flush()
            return

        self._incident_active_until = now_mono + self._trailing_sec
        ts = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
        fp.write('\n' + '=' * 80 + '\n')
        fp.write(f'INCIDENT @ {ts}\n')
        fp.write(f'TRIGGER  : {reason}\n')
        fp.write(f'JOINTS   : {self._latest_joint_state}\n')
        fp.write(f'--- Context (last {len(self._ring)} lines) ---\n')
        for line in self._ring:
            fp.write(f'  {line}\n')
        fp.write(f'--- Trailing logs ({self._trailing_sec:.1f}s) ---\n')
        fp.flush()
        self.get_logger().warn(
            f'Captured MoveIt/controller error snapshot ({reason}) -> {fp.name}'
        )

    def _on_rosout(self, msg: Log) -> None:
        if msg.name == 'moveit_error_logger':
            return
        # Skip periodic arm_state_logger chatter so it does not evict useful context.
        if msg.name == 'arm_state_logger' and '[periodic]' in msg.msg:
            return

        level = LEVEL_NAMES.get(msg.level, str(msg.level))
        ts = _format_stamp(msg.stamp.sec, msg.stamp.nanosec)
        line = f'[{ts}] [{level}] [{msg.name}]: {msg.msg}'
        self._ring.append(line)

        if time.monotonic() <= self._incident_active_until:
            fp = self._get_log_file()
            fp.write(f'  {line}\n')
            fp.flush()

        if self._should_trigger_on_log(msg):
            self._trigger_incident(f'ROSOUT {level} [{msg.name}]: {msg.msg[:200]}')

    def _on_goal_status(self, action_name: str, msg: GoalStatusArray) -> None:
        for st in msg.status_list:
            key = f'{action_name}:{_format_uuid(st.goal_info.goal_id.uuid)}'
            prev = self._goal_status.get(key)
            self._goal_status[key] = st.status
            if prev == st.status:
                continue
            if st.status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                status_str = STATUS_NAMES.get(st.status, str(st.status))
                self._trigger_incident(f'ACTION {status_str} [{action_name}] goal={key.split(":", 1)[1][:12]}')
        # Bound memory on long runs.
        if len(self._goal_status) > 512:
            for k in list(self._goal_status.keys())[:256]:
                self._goal_status.pop(k, None)

    def destroy_node(self) -> bool:
        if self._active_file is not None:
            try:
                self._active_file.flush()
                self._active_file.close()
            except OSError:
                pass
            self._active_file = None
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = MoveItErrorLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
