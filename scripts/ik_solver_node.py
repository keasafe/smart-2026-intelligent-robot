#!/usr/bin/env python3
import math
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import (
    ConfigureController,
    ListControllers,
    SwitchController,
)
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (Constraints, MotionPlanRequest, MoveItErrorCodes,
                             JointConstraint, OrientationConstraint,
                             PositionConstraint)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint


START = (-0.015, -0.15, 1.05)    # 최초 IK 위치
GOAL = (-0.15, -0.15, 0.91)      # 원호 종점
# 원호 중심과 위치 회전각입니다. 각도의 부호로 회전 방향을 바꿀 수 있습니다.
ARC_CENTER = (-0.00525862068965479, -0.15, 0.9055172413793114)
ARC_ANGLE = math.radians(-90.0)
LEFT_RPY = (-math.pi/2, 0.0, -math.pi/2)
RIGHT_RPY = (-math.pi, 0.0, 0.0)
CTRL_DUAL = "dual_arm_controller"
CTRL_LEFT = "left_arm_controller"
CTRL_RIGHT = "right_arm_controller"
CTRL_LEFT_GRIPPER = "left_gripper_controller"
CTRL_RIGHT_GRIPPER = "right_gripper_controller"
GRIPPER_CLOSE_POSITION = -0.015
GRIPPER_OPEN_POSITION = 0.000
GRIPPER_MOVE_DURATION = 2.0
GRIPPER_OPEN_DURATION = 2.0
GRIPPER_OPEN_WALL_TIMEOUT = 12.0
# 원호가 XZ 평면에서 진행하므로 밸브 회전축은 base_link의 Y축입니다.
# START -> INTERIM -> GOAL 방향은 +Y축 기준 시계 방향(-90도)입니다.
VALVE_TURN_ANGLE = -math.pi / 2
ARC_STEPS = 40
SPINE_JOINT = "spine_joint"
SPINE_MIN_HEIGHT = 0.0
SPINE_MAX_HEIGHT = 0.25
LEFT_ARM_JOINTS = (
    "L_shoulder_joint1", "L_shoulder_joint2", "L_elbow_joint",
    "L_arm_joint", "L_wrist_joint1", "L_wrist_joint2",
    "L_wrist_joint3",
)
RIGHT_ARM_JOINTS = (
    "R_shoulder_joint1", "R_shoulder_joint2", "R_elbow_joint",
    "R_arm_joint", "R_wrist_joint1", "R_wrist_joint2",
    "R_wrist_joint3",
)
ARM_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
MOTION_LIBRARY_DIRECTORY = Path("config") / "motion_library"

# Dual-arm attention 자세: spine + 양팔의 모든 구동 관절을 0 rad로 이동합니다.
attention = {
    "spine_joint": 0.0,
    "L_shoulder_joint1": 0.0,
    "L_shoulder_joint2": 0.0,
    "L_elbow_joint": 0.0,
    "L_arm_joint": 0.0,
    "L_wrist_joint1": 0.0,
    "L_wrist_joint2": 0.0,
    "L_wrist_joint3": 0.0,
    "R_shoulder_joint1": 0.0,
    "R_shoulder_joint2": 0.0,
    "R_elbow_joint": 0.0,
    "R_arm_joint": 0.0,
    "R_wrist_joint1": 0.0,
    "R_wrist_joint2": 0.0,
    "R_wrist_joint3": 0.0,
}
standby = {
    "spine_joint": 0.150,
    "L_shoulder_joint1": 0.87266463,
    "L_shoulder_joint2": 0.0,
    "L_elbow_joint": 0.08726646,
    "L_arm_joint": 1.57079633,
    "L_wrist_joint1": 0.0,
    "L_wrist_joint2": -0.87266463,
    "L_wrist_joint3": -0.17453293,
    "R_shoulder_joint1": 0.87266463,
    "R_shoulder_joint2": 0.0,
    "R_elbow_joint": 0.08726646,
    "R_arm_joint": -1.57079633,
    "R_wrist_joint1": 0.0,
    "R_wrist_joint2": -0.87266463,
    "R_wrist_joint3": -0.17453293,
}
standby2 = {
    "spine_joint": 0.150,
    "L_shoulder_joint1": 0.6981317,
    "L_shoulder_joint2": 0.6981317,
    "L_elbow_joint": 0.52359878,
    "L_arm_joint": 1.74532925,
    "L_wrist_joint1": -0.17453293,
    "L_wrist_joint2": -0.78539816,
    "L_wrist_joint3": 0.34906585,
    "R_shoulder_joint1": 0.6981317,
    "R_shoulder_joint2": -0.6981317,
    "R_elbow_joint": 0.52359878,
    "R_arm_joint": -1.74532925,
    "R_wrist_joint1": -0.17453293,
    "R_wrist_joint2": -0.78539816,
    "R_wrist_joint3": 0.34906585,
}


def quaternion(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2),
                              math.sin(p / 2), math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def quaternion_multiply(lhs, rhs):
    """두 quaternion을 xyzw 순서로 합성합니다."""
    lx, ly, lz, lw = lhs
    rx, ry, rz, rw = rhs
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def quaternion_slerp(start, goal, ratio):
    """최단 회전 방향으로 quaternion을 보간합니다."""
    dot = sum(a * b for a, b in zip(start, goal))
    if dot < 0.0:
        goal = tuple(-value for value in goal)
        dot = -dot
    dot = max(-1.0, min(1.0, dot))
    if dot > 0.9995:
        result = tuple(a + ratio * (b - a) for a, b in zip(start, goal))
        norm = math.sqrt(sum(value * value for value in result))
        return tuple(value / norm for value in result)
    angle = math.acos(dot)
    scale_start = math.sin((1.0 - ratio) * angle) / math.sin(angle)
    scale_goal = math.sin(ratio * angle) / math.sin(angle)
    return tuple(scale_start * a + scale_goal * b
                 for a, b in zip(start, goal))


def valve_goal_quaternion():
    """초기 그리퍼 자세를 밸브 축(base_link Y) 주위로 90도 회전합니다."""
    start_q = quaternion(*RIGHT_RPY)
    world_y_turn_q = quaternion(0.0, VALVE_TURN_ANGLE, 0.0)
    # 월드/base_link 축 회전이므로 회전 quaternion을 왼쪽에 곱합니다.
    return quaternion_multiply(world_y_turn_q, start_q)


def seconds_to_duration(seconds):
    """초 단위 실수를 ROS Duration 메시지로 변환합니다."""
    seconds = max(0.0, float(seconds))
    sec = int(seconds)
    nanosec = int(round((seconds - sec) * 1.0e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return DurationMsg(sec=sec, nanosec=nanosec)


class IKSolver(Node):
    def __init__(self):
        super().__init__("ik_solver")
        self.client = ActionClient(self, MoveGroup, "/move_action")
        self.get_logger().info("/move_action 서버 대기 중...")
        if not self.client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("/move_action 서버가 없습니다. MoveIt launch를 먼저 실행하세요.")
        self.get_logger().info("/move_action 서버 연결됨")

        self.list_controllers_client = self.create_client(
            ListControllers, "/controller_manager/list_controllers")
        self.switch_controller_client = self.create_client(
            SwitchController, "/controller_manager/switch_controller")
        self.configure_controller_client = self.create_client(
            ConfigureController, "/controller_manager/configure_controller")
        for client, service_name in (
                (self.list_controllers_client, "list_controllers"),
                (self.configure_controller_client, "configure_controller"),
                (self.switch_controller_client, "switch_controller")):
            self.get_logger().info(f"/controller_manager/{service_name} 서비스 대기 중...")
            if not client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(
                    f"/controller_manager/{service_name} 서비스가 없습니다.")

        self.gripper_clients = {
            CTRL_LEFT_GRIPPER: ActionClient(
                self, FollowJointTrajectory,
                f"/{CTRL_LEFT_GRIPPER}/follow_joint_trajectory"),
            CTRL_RIGHT_GRIPPER: ActionClient(
                self, FollowJointTrajectory,
                f"/{CTRL_RIGHT_GRIPPER}/follow_joint_trajectory"),
        }
        self.arm_trajectory_client = ActionClient(
            self, FollowJointTrajectory,
            f"/{CTRL_DUAL}/follow_joint_trajectory")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.current_joint_positions = {}
        self.joint_state_subscription = self.create_subscription(
            JointState, "/joint_states", self._joint_state_callback, 10)

    def _joint_state_callback(self, message):
        """최신 관절 위치를 이름 기준으로 저장합니다."""
        self.current_joint_positions.update(
            (name, float(position))
            for name, position in zip(message.name, message.position)
        )

    def _wait_for_joint_positions(self, joint_names, timeout_sec=3.0):
        """요청한 모든 관절의 최신 위치를 기다려 복사본으로 반환합니다."""
        deadline = time.monotonic() + float(timeout_sec)
        missing = list(joint_names)
        while rclpy.ok() and time.monotonic() < deadline:
            missing = [name for name in joint_names
                       if name not in self.current_joint_positions]
            if not missing:
                return {name: self.current_joint_positions[name]
                        for name in joint_names}
            rclpy.spin_once(self, timeout_sec=0.05)
        self.get_logger().error(
            "/joint_states에서 관절 위치를 받지 못했습니다: "
            + ", ".join(missing))
        return None

    @staticmethod
    def _motion_file_path(motion_name):
        """설치 공간 또는 소스 공간에서 모션 YAML 경로를 찾습니다."""
        filename = f"{motion_name}.yaml"
        try:
            package_share = Path(
                get_package_share_directory("smart_moveit_config"))
            installed_path = package_share / MOTION_LIBRARY_DIRECTORY / filename
            if installed_path.is_file():
                return installed_path
        except PackageNotFoundError:
            pass

        source_path = (
            Path(__file__).resolve().parent
            / "smart_moveit_config" / MOTION_LIBRARY_DIRECTORY / filename
        )
        return source_path

    def play_motion(self, motion_name):
        """모션 라이브러리 YAML을 dual-arm trajectory로 실행합니다."""
        motion_path = self._motion_file_path(motion_name)
        if not motion_path.is_file():
            self.get_logger().error(f"모션 파일이 없습니다: {motion_path}")
            return False

        try:
            with motion_path.open("r", encoding="utf-8") as motion_file:
                motion = yaml.safe_load(motion_file)
        except (OSError, yaml.YAMLError) as error:
            self.get_logger().error(f"모션 파일을 읽지 못했습니다: {error}")
            return False

        joint_names = motion.get("joints") if isinstance(motion, dict) else None
        points = motion.get("points") if isinstance(motion, dict) else None
        if not isinstance(joint_names, list) or not joint_names:
            self.get_logger().error("모션 YAML의 joints가 비어 있거나 잘못되었습니다.")
            return False
        if tuple(joint_names) != (SPINE_JOINT,) + ARM_JOINTS:
            self.get_logger().error(
                "모션 YAML 조인트가 dual_arm_controller 순서와 다릅니다.")
            return False
        if not isinstance(points, list) or not points:
            self.get_logger().error("모션 YAML의 points가 비어 있거나 잘못되었습니다.")
            return False

        trajectory_points = []
        previous_time = -1.0
        try:
            for index, source_point in enumerate(points):
                point_time = float(source_point["time"])
                positions = [float(value)
                             for value in source_point["positions"]]
                if (not math.isfinite(point_time) or point_time < 0.0
                        or point_time <= previous_time):
                    raise ValueError(
                        f"points[{index}].time은 이전 값보다 커야 합니다.")
                if len(positions) != len(joint_names):
                    raise ValueError(
                        f"points[{index}].positions는 "
                        f"{len(joint_names)}개여야 합니다.")
                if not all(math.isfinite(value) for value in positions):
                    raise ValueError(
                        f"points[{index}].positions에 유효하지 않은 값이 있습니다.")
                trajectory_point = JointTrajectoryPoint()
                trajectory_point.positions = positions
                trajectory_point.time_from_start = seconds_to_duration(point_time)
                trajectory_points.append(trajectory_point)
                previous_time = point_time
        except (KeyError, TypeError, ValueError) as error:
            self.get_logger().error(f"모션 YAML 형식 오류: {error}")
            return False

        if not self.activate_arm_controller(CTRL_DUAL):
            return False
        if not self.arm_trajectory_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                f"{CTRL_DUAL} trajectory 액션 서버를 찾지 못했습니다.")
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_names
        goal.trajectory.points = trajectory_points
        self.get_logger().info(
            f"[{motion_name}] 모션 실행: {len(trajectory_points)}개 포인트, "
            f"{previous_time:.1f}초")
        send_future = self.arm_trajectory_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
        goal_handle = send_future.result() if send_future.done() else None
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"[{motion_name}] 모션 목표가 거부되었습니다.")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=previous_time + 10.0)
        if not result_future.done() or result_future.result() is None:
            self.get_logger().error(f"[{motion_name}] 모션 완료 대기시간 초과")
            goal_handle.cancel_goal_async()
            return False
        result = result_future.result().result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(
                f"[{motion_name}] 모션 실패: error_code={result.error_code}, "
                f"error_string={result.error_string}")
            return False
        self.get_logger().info(f"[{motion_name}] 모션 완료")
        return True

    def _move_grippers(self, definitions, position, duration, timeout):
        """여러 그리퍼에 같은 위치 trajectory를 보내고 완료를 기다립니다."""
        goal_handles = {}
        for controller_name, joint_names in definitions.items():
            client = self.gripper_clients[controller_name]
            if not client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error(
                    f"{controller_name} 액션 서버를 찾지 못했습니다.")
                return False

            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = joint_names
            point = JointTrajectoryPoint()
            point.positions = [float(position), float(position)]
            point.velocities = [0.0, 0.0]
            point.time_from_start = seconds_to_duration(duration)
            goal.trajectory.points = [point]

            send_future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
            goal_handle = send_future.result() if send_future.done() else None
            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().error(
                    f"{controller_name} 그리퍼 목표가 거부되었습니다.")
                return False
            goal_handles[controller_name] = goal_handle

        for controller_name, goal_handle in goal_handles.items():
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(
                self, result_future, timeout_sec=timeout)
            if not result_future.done():
                self.get_logger().error(
                    f"{controller_name} 그리퍼 이동 완료 대기시간 초과")
                goal_handle.cancel_goal_async()
                return False
            wrapped_result = result_future.result()
            if wrapped_result is None or (
                    wrapped_result.result.error_code
                    != FollowJointTrajectory.Result.SUCCESSFUL):
                self.get_logger().error(
                    f"{controller_name} 그리퍼 trajectory 실패")
                return False
        return True

    def _close_left_gripper(self):
        """왼쪽 그리퍼를 -0.015 m까지 닫습니다."""
        self.get_logger().info(
            "왼쪽 그리퍼 닫기 시작: "
            f"target={GRIPPER_CLOSE_POSITION:.3f} m")
        success = self._move_grippers(
            {CTRL_LEFT_GRIPPER: ["L_gripper_joint1", "L_gripper_joint2"]},
            GRIPPER_CLOSE_POSITION, GRIPPER_MOVE_DURATION,
            GRIPPER_OPEN_WALL_TIMEOUT)
        if success:
            self.get_logger().info("왼쪽 그리퍼 닫기 완료")
        return success

    def _close_right_gripper(self):
        """오른쪽 그리퍼를 -0.015 m까지 닫습니다."""
        self.get_logger().info(
            "오른쪽 그리퍼 닫기 시작: "
            f"target={GRIPPER_CLOSE_POSITION:.3f} m")
        success = self._move_grippers(
            {CTRL_RIGHT_GRIPPER:
             ["R_gripper_joint1", "R_gripper_joint2"]},
            GRIPPER_CLOSE_POSITION, GRIPPER_MOVE_DURATION,
            GRIPPER_OPEN_WALL_TIMEOUT)
        if success:
            self.get_logger().info("오른쪽 그리퍼 닫기 완료")
        return success

    def _open_right_gripper(self):
        """오른쪽 그리퍼를 0.000 m까지 완전히 엽니다."""
        success = self._move_grippers(
            {CTRL_RIGHT_GRIPPER:
             ["R_gripper_joint1", "R_gripper_joint2"]},
            GRIPPER_OPEN_POSITION, GRIPPER_OPEN_DURATION,
            GRIPPER_OPEN_WALL_TIMEOUT)
        if success:
            self.get_logger().info("오른쪽 그리퍼 열기 완료")
        return success

    def _open_left_gripper(self):
        """왼쪽 그리퍼를 0.000 m까지 완전히 엽니다."""
        success = self._move_grippers(
            {CTRL_LEFT_GRIPPER: ["L_gripper_joint1", "L_gripper_joint2"]},
            GRIPPER_OPEN_POSITION, GRIPPER_OPEN_DURATION,
            GRIPPER_OPEN_WALL_TIMEOUT)
        if success:
            self.get_logger().info("왼쪽 그리퍼 열기 완료")
        return success

    def controller_states(self):
        future = self.list_controllers_client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done() or future.result() is None:
            return None
        return {controller.name: controller.state.lower()
                for controller in future.result().controller}

    def activate_arm_controller(self, selected):
        """공유 관절을 점유한 컨트롤러를 내리고 선택한 팔을 활성화합니다."""
        states = self.controller_states()
        if states is None:
            self.get_logger().error("컨트롤러 상태를 조회하지 못했습니다.")
            return False
        if selected not in states:
            self.get_logger().error(f"{selected}가 로드되어 있지 않습니다.")
            return False

        # switch_controller는 inactive 컨트롤러만 activate할 수 있습니다.
        # Gazebo 시작 직후 spawner가 load까지만 끝낸 경우에는 상태가
        # unconfigured이므로 먼저 configure하여 inactive로 전환합니다.
        if states.get(selected) == "unconfigured":
            self.get_logger().info(f"{selected} configure 요청")
            configure_request = ConfigureController.Request()
            configure_request.name = selected
            configure_future = self.configure_controller_client.call_async(
                configure_request)
            rclpy.spin_until_future_complete(
                self, configure_future, timeout_sec=10.0)
            configure_response = (
                configure_future.result() if configure_future.done() else None
            )
            if configure_response is None or not bool(
                    getattr(configure_response, "ok", False)):
                self.get_logger().error(
                    f"{selected} configure 서비스가 실패했습니다. "
                    "Gazebo의 controller_manager 로그를 확인하세요.")
                return False
            states = self.controller_states()
            self.get_logger().info(f"configure 후 컨트롤러 상태: {states}")
            if states is None or states.get(selected) != "inactive":
                self.get_logger().error(
                    f"{selected}가 configure 후 inactive가 되지 않았습니다.")
                return False

        arm_controllers = (CTRL_DUAL, CTRL_LEFT, CTRL_RIGHT)
        deactivate = [name for name in arm_controllers
                      if name != selected and states.get(name) == "active"]
        activate = [] if states.get(selected) == "active" else [selected]
        self.get_logger().info(
            f"컨트롤러 전환 전: {states}; "
            f"activate={activate}, deactivate={deactivate}")

        if activate or deactivate:
            request = SwitchController.Request()
            request.activate_controllers = activate
            request.deactivate_controllers = deactivate
            request.strictness = getattr(SwitchController.Request, "STRICT", 2)
            request.activate_asap = False
            request.timeout = DurationMsg(sec=10)
            future = self.switch_controller_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=12.0)
            response = future.result() if future.done() else None
            if response is None or not bool(getattr(response, "ok", False)):
                self.get_logger().error("컨트롤러 전환 서비스가 실패했습니다.")
                return False

        states = self.controller_states()
        success = (states is not None and states.get(selected) == "active"
                   and all(states.get(name) != "active"
                           for name in arm_controllers if name != selected))
        self.get_logger().info(f"컨트롤러 전환 후: {states}")
        if not success:
            self.get_logger().error(f"{selected} 활성 상태 확인에 실패했습니다.")
        return success

    def make_arc_waypoints(self, start=START, center=ARC_CENTER,
                           angle=ARC_ANGLE, rpy=RIGHT_RPY,
                           rotate_tcp=True, steps=ARC_STEPS):
        """중심을 기준으로 Y축 회전하는 XZ 원호 waypoint를 생성합니다."""
        if steps <= 0:
            self.get_logger().error("steps는 1 이상이어야 합니다.")
            return []
        c_x, c_y, c_z = center
        dx = start[0] - c_x
        dz = start[2] - c_z
        radius = math.hypot(dx, dz)
        if radius < 1e-9:
            self.get_logger().error("시작점과 원 중심이 같아서 원호를 만들 수 없습니다.")
            return []
        start_q = rpy if len(rpy) == 4 else quaternion(*rpy)
        waypoints = []
        for index in range(1, steps + 1):
            ratio = index / steps
            theta = angle * ratio
            if rotate_tcp:
                q = quaternion_multiply(
                    quaternion(0.0, theta, 0.0), start_q)
            else:
                q = start_q
            pose = Pose()
            pose.position.x = c_x + dx * math.cos(theta) + dz * math.sin(theta)
            pose.position.y = c_y + (start[1] - c_y)
            pose.position.z = c_z - dx * math.sin(theta) + dz * math.cos(theta)
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = q
            waypoints.append(pose)
        self.get_logger().info(
            f"원호 waypoint 생성: center=({c_x:.4f}, {c_y:.4f}, {c_z:.4f}), "
            f"radius={radius:.4f}, angle={math.degrees(angle):.1f}도, "
            f"TCP 회전={'사용' if rotate_tcp else '고정'}")
        return waypoints

    def _arm_config(self, arm):
        """선택된 팔의 controller, MoveIt group, EE link를 반환합니다."""
        arm = str(arm).strip().lower()
        if arm == "left":
            return CTRL_DUAL, "left_arm", "L_end_link"
        if arm == "right":
            return CTRL_DUAL, "right_arm", "R_end_link"
        self.get_logger().error("arm은 'left' 또는 'right'여야 합니다.")
        return None

    def _arm_from_x(self, x):
        """base_link X 좌표 부호에 따라 사용할 팔을 선택합니다."""
        arm = "right" if float(x) < 0.0 else "left"
        self.get_logger().info(
            f"X 좌표 기반 팔 자동 선택: x={float(x):.4f} -> {arm}")
        return arm

    @staticmethod
    def _rpy_for_arm(arm):
        """자동 선택된 팔에 맞는 기본 TCP 자세를 반환합니다."""
        return RIGHT_RPY if arm == "right" else LEFT_RPY

    def ik_plan_excute(self, target=START, rpy=None, stage="IK 이동",
                       pipeline="ompl", planner="RRTConnectkConfigDefault",
                       plan_only=False, arm=None):
        """Cartesian pose 목표를 계획하고 실행합니다."""
        x, y, z = target
        if arm is None:
            arm = self._arm_from_x(x)
        if rpy is None:
            rpy = self._rpy_for_arm(arm)
            self.get_logger().info(f"{arm} 기본 RPY 자동 선택: {rpy}")
        arm_config = self._arm_config(arm)
        if arm_config is None:
            return False
        _, group, link = arm_config
        # rpy 대신 이미 계산한 quaternion도 받을 수 있게 하여 밸브 축 회전을
        # 정확히 base_link 좌표계에서 합성합니다.
        q = rpy if len(rpy) == 4 else quaternion(*rpy)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q

        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.001] * 3)
        pc = PositionConstraint(link_name=link, weight=1.0)
        pc.header.frame_id = "base_link"
        pc.constraint_region.primitives = [box]
        pc.constraint_region.primitive_poses = [pose]
        oc = OrientationConstraint(link_name=link, orientation=pose.orientation,
                                   absolute_x_axis_tolerance=0.01,
                                   absolute_y_axis_tolerance=0.01,
                                   absolute_z_axis_tolerance=0.01, weight=1.0)
        oc.header.frame_id = "base_link"

        goal = MoveGroup.Goal()
        req: MotionPlanRequest = goal.request
        req.group_name, req.pipeline_id, req.planner_id = group, pipeline, planner
        req.num_planning_attempts, req.allowed_planning_time = 10, 10.0
        is_pilz_cartesian = planner in ("LIN", "CIRC")
        req.max_velocity_scaling_factor = 0.05 if is_pilz_cartesian else 1.0
        req.max_acceleration_scaling_factor = 0.01 if is_pilz_cartesian else 1.0
        req.start_state.is_diff = True
        req.goal_constraints = [Constraints(position_constraints=[pc], orientation_constraints=[oc])]
        goal.planning_options.plan_only = plan_only
        goal.planning_options.planning_scene_diff.is_diff = True

        self.get_logger().info(f"[{stage}] 요청 전송")
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
        if not future.done():
            self.get_logger().error(f"[{stage}] goal 응답 시간 초과")
            return False
        handle = future.result()
        if not handle or not handle.accepted:
            self.get_logger().error(f"[{stage}] MoveGroup가 goal을 거절함")
            return False
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        if not future.done():
            self.get_logger().error(f"[{stage}] 계획/실행 결과 시간 초과")
            return False
        wrapped = future.result()
        if not wrapped:
            self.get_logger().error(f"[{stage}] 결과 없음")
            return False
        result, code = wrapped.result, wrapped.result.error_code.val
        names = {getattr(MoveItErrorCodes, n): n for n in dir(MoveItErrorCodes)
                 if n.isupper() and isinstance(getattr(MoveItErrorCodes, n), int)}
        points = len(result.planned_trajectory.joint_trajectory.points)
        self.get_logger().info(
            f"[{stage}] error={names.get(code, 'UNKNOWN')}({code}), "
            f"trajectory_points={points}, planning_time={result.planning_time:.3f}s")
        return code == MoveItErrorCodes.SUCCESS

    ik_plan_execute = ik_plan_excute




    def _current_tcp_pose(self, link, timeout_sec=3.0):
        """base_link 기준 현재 TCP 위치와 quaternion을 TF에서 읽습니다."""
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok():
            try:
                transform = self.tf_buffer.lookup_transform(
                    "base_link", link, Time())
                translation = transform.transform.translation
                rotation = transform.transform.rotation
                return (
                    (translation.x, translation.y, translation.z),
                    (rotation.x, rotation.y, rotation.z, rotation.w),
                )
            except TransformException:
                if time.monotonic() >= deadline:
                    self.get_logger().error(
                        f"base_link -> {link} 현재 TF를 읽지 못했습니다.")
                    return None
                rclpy.spin_once(self, timeout_sec=0.05)
        return None

    def linear_move(self, start=START, goal=GOAL, rpy=None, steps=40,
                    max_step=0.003, offset=None):
        """시작점의 X 부호로 팔을 선택하여 Pilz LIN 이동합니다."""
        # start=None이면 아직 어느 TCP를 읽을지 정할 좌표가 없으므로 절대
        # goal의 X 부호를 선택 기준으로 사용합니다.
        selection_x = goal[0] if start is None else start[0]
        arm = self._arm_from_x(selection_x)
        if rpy is None:
            rpy = self._rpy_for_arm(arm)
            self.get_logger().info(f"{arm} 기본 RPY 자동 선택: {rpy}")
        arm_config = self._arm_config(arm)
        if arm_config is None:
            return False
        selected_controller, group, link = arm_config
        if not self.activate_arm_controller(selected_controller):
            return False

        if start is None:
            current_pose = self._current_tcp_pose(link)
            if current_pose is None:
                return False
            start, q = current_pose
            if offset is not None:
                if len(offset) != 3:
                    self.get_logger().error("offset은 (x, y, z) 세 값이어야 합니다.")
                    return False
                goal = tuple(
                    start[index] + float(offset[index]) for index in range(3))
            self.get_logger().info(
                "현재 TCP에서 Linear 이동: "
                f"start={start}, goal={goal}, arm={arm}")
        else:
            if offset is not None:
                self.get_logger().error("offset은 start=None일 때만 사용할 수 있습니다.")
                return False
            if not self.ik_plan_excute(
                    start, rpy, stage="Linear 시작점 IK", arm=arm):
                return False
            q = rpy if len(rpy) == 4 else quaternion(*rpy)

        self.get_logger().info(
            f"Pilz LIN 이동: goal=({goal[0]:.4f}, {goal[1]:.4f}, "
            f"{goal[2]:.4f}), arm={arm}")
        return self.ik_plan_excute(
            target=goal,
            rpy=q,
            stage="Pilz LIN 이동",
            pipeline="pilz_industrial_motion_planner",
            planner="LIN",
            arm=arm,
        )




    def move_c(self, start=START, angle=ARC_ANGLE,
               rpy=None, rotate_tcp=True,
               steps=ARC_STEPS, max_step=0.03, arm="right"):
        """start 바로 아래 0.07 m를 중심으로 Pilz CIRC 원호를 실행합니다."""
        center = (start[0], start[1], start[2] - 0.07)
        arm = self._arm_from_x(start[0])
        if rpy is None:
            rpy = self._rpy_for_arm(arm)
            self.get_logger().info(f"{arm} 기본 RPY 자동 선택: {rpy}")
        self.get_logger().info(
            "CIRC 중심 자동 계산: "
            f"start={start}, center={center} (Z - 0.07 m)")
        arm_config = self._arm_config(arm)
        if arm_config is None:
            return False
        selected_controller, group, link = arm_config
        if not self.activate_arm_controller(selected_controller):
            return False
        if not self.ik_plan_excute(
                start, rpy, stage="CIRC 시작점 IK", arm=arm):
            return False
        self.get_logger().info(
            f"Pilz CIRC 이동: base_link Y축 기준 {math.degrees(angle):.1f}도")
        waypoints = self.make_arc_waypoints(
            start, center, angle, rpy, rotate_tcp, steps)
        if not waypoints:
            return False
        target_pose = waypoints[-1]

        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.001] * 3)
        target_pc = PositionConstraint(link_name=link, weight=1.0)
        target_pc.header.frame_id = "base_link"
        target_pc.constraint_region.primitives = [box]
        target_pc.constraint_region.primitive_poses = [target_pose]
        target_oc = OrientationConstraint(
            link_name=link,
            orientation=target_pose.orientation,
            absolute_x_axis_tolerance=0.01,
            absolute_y_axis_tolerance=0.01,
            absolute_z_axis_tolerance=0.01,
            weight=1.0,
        )
        target_oc.header.frame_id = "base_link"

        center_pose = Pose()
        (center_pose.position.x, center_pose.position.y,
         center_pose.position.z) = center
        center_pose.orientation.w = 1.0
        center_pc = PositionConstraint(link_name=link, weight=1.0)
        center_pc.header.frame_id = "base_link"
        center_pc.constraint_region.primitives = [box]
        center_pc.constraint_region.primitive_poses = [center_pose]

        goal = MoveGroup.Goal()
        req: MotionPlanRequest = goal.request
        req.group_name = group
        req.pipeline_id = "pilz_industrial_motion_planner"
        req.planner_id = "CIRC"
        req.num_planning_attempts = 1
        req.allowed_planning_time = 10.0
        req.max_velocity_scaling_factor = 0.1
        req.max_acceleration_scaling_factor = 0.05
        req.start_state.is_diff = True
        req.goal_constraints = [Constraints(
            position_constraints=[target_pc],
            orientation_constraints=[target_oc],
        )]
        req.path_constraints = Constraints(
            name="center", position_constraints=[center_pc])
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        return self._send_move_group_goal(goal, "Pilz CIRC 이동")




    def joint_move(self, joint_names=(), joint_positions=(),
                   group_name="right_arm", stage="Joint 이동",
                   tolerance=0.01, pipeline="ompl",
                   planner="RRTConnectkConfigDefault", plan_only=False):
        """
        현재 활성화된 arm controller를 유지한 채 joint-space 이동을 실행합니다.

        호출 전에 activate_arm_controller()로 사용할 controller를 선택하고,
        group_name에는 그 controller에 맞는 MoveIt planning group을 지정합니다.
        """
        if not joint_names or len(joint_names) != len(joint_positions):
            self.get_logger().error("joint_names와 joint_positions 길이가 같아야 합니다.")
            return False
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group_name
        req.pipeline_id = pipeline
        req.planner_id = planner
        req.num_planning_attempts = 10
        req.allowed_planning_time = 10.0
        req.max_velocity_scaling_factor = 1.0
        req.max_acceleration_scaling_factor = 1.0
        req.start_state.is_diff = True
        req.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(position),
                            tolerance_above=tolerance,
                            tolerance_below=tolerance, weight=1.0)
            for name, position in zip(joint_names, joint_positions)
        ])]
        goal.planning_options.plan_only = plan_only
        goal.planning_options.planning_scene_diff.is_diff = True
        return self._send_move_group_goal(goal, stage)

    def move_spine(self, height, plan_only=False,
                             arm_tolerance=0.0001,
                             stage="Spine 높이 이동"):
        """
        양팔 관절각을 현재값으로 유지하면서 spine만 지정 높이로 이동합니다.

        height는 spine_joint의 위치이며 단위는 m, 허용 범위는 0~0.25입니다.
        양팔 전체를 고정하므로 planning group과 실행 controller는 dual_arm을
        사용합니다.
        """
        try:
            height = float(height)
        except (TypeError, ValueError):
            self.get_logger().error("spine 높이는 숫자여야 합니다.")
            return False
        if not math.isfinite(height) or not (
                SPINE_MIN_HEIGHT <= height <= SPINE_MAX_HEIGHT):
            self.get_logger().error(
                f"spine 높이는 {SPINE_MIN_HEIGHT:.2f}~"
                f"{SPINE_MAX_HEIGHT:.2f} m 범위여야 합니다: {height}")
            return False
        if arm_tolerance <= 0.0:
            self.get_logger().error("arm_tolerance는 0보다 커야 합니다.")
            return False
        if not self.activate_arm_controller(CTRL_DUAL):
            return False

        current = self._wait_for_joint_positions(ARM_JOINTS)
        if current is None:
            return False

        arm_constraints = [
            JointConstraint(
                joint_name=name,
                position=current[name],
                tolerance_above=float(arm_tolerance),
                tolerance_below=float(arm_tolerance),
                weight=1.0,
            )
            for name in ARM_JOINTS
        ]
        spine_constraint = JointConstraint(
            joint_name=SPINE_JOINT,
            position=height,
            tolerance_above=0.001,
            tolerance_below=0.001,
            weight=1.0,
        )

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "dual_arm"
        req.pipeline_id = "ompl"
        req.planner_id = "RRTConnectkConfigDefault"
        req.num_planning_attempts = 10
        req.allowed_planning_time = 10.0
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2
        req.start_state.is_diff = True
        req.goal_constraints = [Constraints(
            name="spine_target_with_arms_held",
            joint_constraints=[spine_constraint] + arm_constraints,
        )]
        req.path_constraints = Constraints(
            name="hold_both_arms",
            joint_constraints=arm_constraints,
        )
        goal.planning_options.plan_only = bool(plan_only)
        goal.planning_options.planning_scene_diff.is_diff = True

        self.get_logger().info(
            f"[{stage}] 양팔 현재 각도 고정, spine 목표={height:.4f} m")
        return self._send_move_group_goal(goal, stage)


    def _send_move_group_goal(self, goal, stage):
        """구성된 MoveGroup goal을 전송하고 성공 여부를 반환합니다."""
        self.get_logger().info(f"[{stage}] 요청 전송")
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
        handle = future.result() if future.done() else None
        if handle is None or not handle.accepted:
            self.get_logger().error(f"[{stage}] MoveGroup가 goal을 거절함")
            return False
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        wrapped = future.result() if future.done() else None
        if wrapped is None:
            self.get_logger().error(f"[{stage}] 결과 없음 또는 시간 초과")
            return False
        code = wrapped.result.error_code.val
        self.get_logger().info(f"[{stage}] error_code={code}")
        return code == MoveItErrorCodes.SUCCESS


def main():
    rclpy.init()
    node = IKSolver()
    try:
        # success = node.play_motion("hello")
        # success = node.joint_move(
        #     joint_names=tuple(standby.keys()),
        #     joint_positions=tuple(standby.values()),
        #     group_name="dual_arm",
        #     stage="Standby 자세 이동",
        # )
        # if success:
        #     success = node._open_left_gripper()
        # if success:
        #     success = node._open_right_gripper()

        success = node.ik_plan_excute(
            target=(0.15, -0.10, 0.95),
            stage="IK 이동",
        )
        # if success:
        #     success = node.linear_move(
        #         start=(-0.15, -0.10, 1.05),
        #         goal=(-0.15, -0.15, 1.05),
        #     )
        # if success:
        #     success = node._close_right_gripper()

        # if success:
        #     success = node.move_c(
        #         start=START,
        #         angle=ARC_ANGLE,
        #         rotate_tcp=True,
        #     )
        #     node.get_logger().info("CIRC 이동 성공" if success else "CIRC 이동 실패")
        # if success:
        #     success = node._open_right_gripper()
        # if success:
        #     success = node.linear_move(
        #         start=None,
        #         offset=(-0.05, 0.0, 0.0),
        #     )
        # if success:
        #     success = node.move_spine(
        #     height=0.0,
        #     plan_only=False,
        #     )
        # if success:
        #     success = node.joint_move(
        #         joint_names=tuple(standby2.keys()),
        #         joint_positions=tuple(standby2.values()),
        #         group_name="dual_arm",
        #         stage="Standby 자세 이동",
        #     )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
