#!/usr/bin/env python3
import math
import time
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointJog
import rclpy
from pathlib import Path

from builtin_interfaces.msg import Duration as DurationMsg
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
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from moveit_msgs.msg import PlanningScene, CollisionObject
# ---------------------------------------------------------
# [추가] RViz 마커 출력을 위한 메시지 임포트
# ---------------------------------------------------------
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import yaml

START = (-0.015, -0.15, 1.05)    
GOAL = (-0.15, -0.15, 0.91)      
ARC_CENTER = (-0.00525862068965479, -0.15, 0.9055172413793114)
ARC_ANGLE = math.radians(-90.0)
ARC_RADIUS = 0.07
LEFT_RPY = (0.0, math.pi/2, math.pi)
# LEFT_RPY = (-math.pi/2, 0.0, math.pi/2)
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
MOTION_LIBRARY_DIRECTORY = Path("config") / "motion_library"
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
OMPL_PLANNER = "LazyPRMstarkConfigDefault"
attention = {
    "spine_joint": 0.2,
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

standby1 = {
    "spine_joint": 0.100,
    "L_shoulder_joint1": 1.2217304764,   
    "L_shoulder_joint2": 0.5235987756,    
    "L_elbow_joint": 0.3490658504,     
    "L_arm_joint": 1.7453292520,       
    "L_wrist_joint1": 0.1745329252,     
    "L_wrist_joint2": -0.0872664626,    
    "L_wrist_joint3": 1.1344640138,      
    "R_shoulder_joint1": 1.2217304764,    
    "R_shoulder_joint2": -0.5235987756,   
    "R_elbow_joint": 0.3490658504,       
    "R_arm_joint": -1.7453292520,        
    "R_wrist_joint1": 0.1745329252,      
    "R_wrist_joint2": -0.0872664626,     
    "R_wrist_joint3": 1.1344640138,       
}
standby2 = {
    "spine_joint": 0.2,
    "L_shoulder_joint1": 0.0,
    "L_shoulder_joint2": 0.0,
    "L_elbow_joint": 0.0,
    "L_arm_joint": 0.0,
    "L_wrist_joint1": 0.0,
    "L_wrist_joint2": 0.0,
    "L_wrist_joint3": 0.0,
    "R_shoulder_joint1": 10.0,
    "R_shoulder_joint2": -60.0,
    "R_elbow_joint": 0.0,
    "R_arm_joint": -100.0,
    "R_wrist_joint1": -50.0,
    "R_wrist_joint2": -40.0,
    "R_wrist_joint3": 0.0,
}
standby3 = {
    "spine_joint": 0.2,
    "L_shoulder_joint1": 0.0,
    "L_shoulder_joint2": 0.0,
    "L_elbow_joint": 0.0,
    "L_arm_joint": 120.0,
    "L_wrist_joint1": 0.0,
    "L_wrist_joint2": 0.0,
    "L_wrist_joint3": 0.0,
    "R_shoulder_joint1": 0.0,
    "R_shoulder_joint2": 0.0,
    "R_elbow_joint": 0.0,
    "R_arm_joint": -120.0,
    "R_wrist_joint1": 0.0,
    "R_wrist_joint2": 0.0,
    "R_wrist_joint3": 0.0,
}
def quaternion(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2),
                              math.sin(p / 2), math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)

def quaternion_multiply(lhs, rhs):
    lx, ly, lz, lw = lhs
    rx, ry, rz, rw = rhs
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )

def quaternion_slerp(start, goal, ratio):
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
    start_q = quaternion(*RIGHT_RPY)
    world_y_turn_q = quaternion(0.0, VALVE_TURN_ANGLE, 0.0)
    return quaternion_multiply(world_y_turn_q, start_q)

def seconds_to_duration(seconds):
    seconds = max(0.0, float(seconds))
    sec = int(seconds)
    nanosec = int(round((seconds - sec) * 1.0e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return DurationMsg(sec=sec, nanosec=nanosec)


def moveit_error_name(code):
    """MoveItErrorCodes 숫자를 사람이 읽을 수 있는 이름으로 변환합니다."""
    for name in dir(MoveItErrorCodes):
        if name.isupper() and getattr(MoveItErrorCodes, name, None) == code:
            return name
    return "UNKNOWN"

# ---------------------------------------------------------
# [추가] 시각화용 마커 제어 클래스
# ---------------------------------------------------------
class MarkerGenerator:
    """RViz에 IK 목표점과 궤적을 마커로 표시하는 클래스"""
    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(MarkerArray, '/ik_markers', 10)
        self.marker_id = 0

    def clear_all(self):
        """이전 마커들을 모두 지워 화면을 깨끗하게 정리합니다."""
        ma = MarkerArray()
        m = Marker()
        m.action = Marker.DELETEALL
        ma.markers.append(m)
        self.pub.publish(ma)
        self.marker_id = 0

    def publish_pose(self, pose, label="target", r=1.0, g=0.0, b=0.0, scale=0.03):
        """특정 Pose 위치에 구슬과 방향 화살표 마커를 생성합니다."""
        ma = MarkerArray()
        
        # 위치 구슬 (Sphere)
        m_sphere = Marker()
        m_sphere.header.frame_id = "base_link"
        m_sphere.header.stamp = self.node.get_clock().now().to_msg()
        m_sphere.ns = f"{label}_pos"
        m_sphere.id = self.marker_id
        self.marker_id += 1
        m_sphere.type = Marker.SPHERE
        m_sphere.action = Marker.ADD
        m_sphere.pose = pose
        m_sphere.scale.x = scale
        m_sphere.scale.y = scale
        m_sphere.scale.z = scale
        m_sphere.color = ColorRGBA(r=float(r), g=float(g), b=float(b), a=0.8)
        ma.markers.append(m_sphere)
        
        # 방향 화살표 (Arrow)
        m_arrow = Marker()
        m_arrow.header.frame_id = "base_link"
        m_arrow.header.stamp = self.node.get_clock().now().to_msg()
        m_arrow.ns = f"{label}_rot"
        m_arrow.id = self.marker_id
        self.marker_id += 1
        m_arrow.type = Marker.ARROW
        m_arrow.action = Marker.ADD
        m_arrow.pose = pose
        m_arrow.scale.x = scale * 2.0
        m_arrow.scale.y = scale * 0.2
        m_arrow.scale.z = scale * 0.2
        m_arrow.color = ColorRGBA(r=float(r), g=float(g), b=float(b), a=0.8)
        ma.markers.append(m_arrow)
        
        self.pub.publish(ma)

    def publish_path(self, poses, label="path", r=0.0, g=0.5, b=1.0, scale=0.015):
        """연속된 Waypoint 궤적을 작은 구슬들로 표시합니다."""
        ma = MarkerArray()
        for pose in poses:
            m = Marker()
            m.header.frame_id = "base_link"
            m.header.stamp = self.node.get_clock().now().to_msg()
            m.ns = label
            m.id = self.marker_id
            self.marker_id += 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose = pose
            m.scale.x = scale
            m.scale.y = scale
            m.scale.z = scale
            m.color = ColorRGBA(r=float(r), g=float(g), b=float(b), a=0.6)
            ma.markers.append(m)
        self.pub.publish(ma)

class IKSolver(Node):
    def __init__(self):
        super().__init__("ik_solver")
        
        # [추가] 마커 제너레이터 초기화
        self.marker_gen = MarkerGenerator(self)
        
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
        #-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
        self.arm_trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            f"/{CTRL_DUAL}/follow_joint_trajectory",
        )
        #--------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.current_joint_positions = {}
        self.joint_state_subscription = self.create_subscription(
            JointState, "/joint_states", self._joint_state_callback, 10)
        
    def _init_attention(self):
        # box_size=(2.0, 0.5 , 0.02)
        # box_xyz=(0.0,-0.2,0.73)

        # obsticle = ObstacleManager(self)
        # obsticle.remove_all()
        # time.sleep(0.1)
        # obsticle.add_box("desk",box_size,box_xyz)
        # time.sleep(0.1)

        success = self.activate_arm_controller(CTRL_DUAL)
        if success:
            success = self.joint_move(
                joint_names=tuple(attention.keys()),
                joint_positions=tuple(attention.values()),
                tolerance=0.005,
                group_name="dual_arm",      
                stage="양팔 Attention"
            )
        time.sleep(1.0)
        # obsticle.remove_all()
        return success

    def _init_standby(self):
        # box_size=(2.0, 0.5 , 0.02)
        # box_xyz=(0.0,-0.2,0.73)
        # obsticle = ObstacleManager(self)
        # obsticle.remove_all()
        # time.sleep(0.1)
        # obsticle.add_box("desk",box_size,box_xyz)
        # time.sleep(0.1)
        success = self.activate_arm_controller(CTRL_DUAL)
        if success:
            success = self.joint_move(
                joint_names=tuple(standby.keys()),
                joint_positions=tuple(standby.values()),
                group_name="dual_arm",      
                stage="양팔 standby"
            )
        time.sleep(1.0)
        # obsticle.remove_all()
        return success

    def _joint_state_callback(self, message):
        self.current_joint_positions.update(
            (name, float(position))
            for name, position in zip(message.name, message.position)
        )

    def _wait_for_joint_positions(self, joint_names, timeout_sec=3.0):
        deadline = time.monotonic() + float(timeout_sec)
        missing = list(joint_names)
        while rclpy.ok() and time.monotonic() < deadline:
            missing = [name for name in joint_names
                       if name not in self.current_joint_positions]
            if not missing:
                return {name: self.current_joint_positions[name]
                        for name in joint_names}
            rclpy.spin_once(self, timeout_sec=0.11)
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
        success = self._move_grippers(
            {CTRL_RIGHT_GRIPPER:
             ["R_gripper_joint1", "R_gripper_joint2"]},
            GRIPPER_OPEN_POSITION, GRIPPER_OPEN_DURATION,
            GRIPPER_OPEN_WALL_TIMEOUT)
        if success:
            self.get_logger().info("오른쪽 그리퍼 열기 완료")
        return success

    def _open_left_gripper(self):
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
        states = self.controller_states()
        if states is None:
            self.get_logger().error("컨트롤러 상태를 조회하지 못했습니다.")
            return False
        if selected not in states:
            self.get_logger().error(f"{selected}가 로드되어 있지 않습니다.")
            return False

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
                    f"{selected} configure 서비스가 실패했습니다.")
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
        arm = str(arm).strip().lower()
        if arm == "left":
            return CTRL_DUAL, "left_arm", "L_end_link"
        if arm == "right":
            return CTRL_DUAL, "right_arm", "R_end_link"
        self.get_logger().error("arm은 'left' 또는 'right'여야 합니다.")
        return None

    def _arm_from_x(self, x):
        arm = "right" if float(x) < 0.0 else "left"
        self.get_logger().info(
            f"X 좌표 기반 팔 자동 선택: x={float(x):.4f} -> {arm}")
        return arm

    @staticmethod
    def _rpy_for_arm(arm):
        return RIGHT_RPY if arm == "right" else LEFT_RPY

    def turn_rpy(self, center_angle_deg):
        """오른팔 TCP 위치를 유지하면서 Y축 자세만 회전한다."""
        try:
            center_angle_deg = float(center_angle_deg)
        except (TypeError, ValueError):
            self.get_logger().error("center_angle_deg는 숫자여야 합니다.")
            return False
        if not math.isfinite(center_angle_deg):
            self.get_logger().error("center_angle_deg는 유한한 숫자여야 합니다.")
            return False

        arm = "right"
        arm_config = self._arm_config(arm)
        if arm_config is None:
            return False
        selected_controller, _, link = arm_config
        if not self.activate_arm_controller(selected_controller):
            return False

        current_pose = self._current_tcp_pose(link)
        if current_pose is None:
            return False
        position, current_q = current_pose
        turn_angle = math.radians(center_angle_deg)
        target_q = quaternion_multiply(
            quaternion(0.0, -turn_angle, 0.0), current_q)
        self.get_logger().info(
            "현재 오른팔 TCP 위치에서 자세 회전: "
            f"position={position}, Y축 회전={-center_angle_deg:.1f}도")
        return self.ik_plan_excute(
            target=position,
            rpy=target_q,
            stage="오른팔 TCP 제자리 자세 회전",
            arm=arm,
        )

    def ik_plan_excute(self, target=START, rpy=None, stage="IK 이동",
                       pipeline="ompl", planner=OMPL_PLANNER,
                       plan_only=False, arm=None):
        x, y, z = target
        if arm is None:
            arm = self._arm_from_x(x)
        if rpy is None:
            rpy = self._rpy_for_arm(arm)
            self.get_logger().info(f"{arm} 기본 RPY 자동 선택: {rpy}")
        arm_config = self._arm_config(arm)
        if arm_config is None:
            return False, arm
        _, group, link = arm_config
        q = rpy if len(rpy) == 4 else quaternion(*rpy)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q

        # ---------------------------------------------------------
        # [추가] 마커 퍼블리시 (시작점: 녹색 / 목표점: 빨간색)
        # ---------------------------------------------------------
        self.marker_gen.clear_all()  # 새 명령이 들어오면 이전 마커 제거
        
        # 현재 위치를 읽어와 녹색으로 표시
        current_pose_tuple = self._current_tcp_pose(link)
        if current_pose_tuple:
            c_pos, c_q = current_pose_tuple
            c_pose = Pose()
            c_pose.position.x, c_pose.position.y, c_pose.position.z = c_pos
            c_pose.orientation.x, c_pose.orientation.y, c_pose.orientation.z, c_pose.orientation.w = c_q
            self.marker_gen.publish_pose(c_pose, label="start", r=0.0, g=1.0, b=0.0)
            
        # 요청된 목표 위치를 빨간색으로 표시
        self.marker_gen.publish_pose(pose, label="target", r=1.0, g=0.0, b=0.0)

        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.01] * 3)
        pc = PositionConstraint(link_name=link, weight=1.0)
        pc.header.frame_id = "base_link"
        pc.constraint_region.primitives = [box]
        pc.constraint_region.primitive_poses = [pose]
        tolerance_rad = math.radians(2.0)
        oc = OrientationConstraint(
            link_name=link,
            orientation=pose.orientation,
            absolute_x_axis_tolerance=tolerance_rad,
            absolute_y_axis_tolerance=tolerance_rad,
            absolute_z_axis_tolerance=tolerance_rad,
            weight=1.0,
        )
        oc.header.frame_id = "base_link"

        goal = MoveGroup.Goal()
        req: MotionPlanRequest = goal.request
        req.workspace_parameters.header.frame_id = "base_link"
        req.workspace_parameters.min_corner.x = -2.0
        req.workspace_parameters.min_corner.y = -2.0
        req.workspace_parameters.min_corner.z = 0.0
        req.workspace_parameters.max_corner.x = 2.0
        req.workspace_parameters.max_corner.y = 2.0
        req.workspace_parameters.max_corner.z = 4.0
        
        req.group_name, req.pipeline_id, req.planner_id = group, pipeline, planner
        req.num_planning_attempts= 8
        req.allowed_planning_time = 8.0
        is_pilz_cartesian = planner in ("LIN", "CIRC")
        req.max_velocity_scaling_factor = 0.04 if is_pilz_cartesian else 0.18
        req.max_acceleration_scaling_factor = 0.02 if is_pilz_cartesian else 0.5
        req.start_state.is_diff = True
        req.goal_constraints = [Constraints(position_constraints=[pc], orientation_constraints=[oc])]
        goal.planning_options.plan_only = plan_only
        goal.planning_options.planning_scene_diff.is_diff = True

        self.get_logger().info(f"[{stage}] 요청 전송")
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
        if not future.done():
            self.get_logger().error(f"[{stage}] goal 응답 시간 초과")
            return False, arm
        handle = future.result()
        if not handle or not handle.accepted:
            self.get_logger().error(f"[{stage}] MoveGroup가 goal을 거절함")
            return False, arm
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        if not future.done():
            self.get_logger().error(f"[{stage}] 계획/실행 결과 시간 초과")
            return False
        wrapped = future.result()
        if not wrapped:
            self.get_logger().error(f"[{stage}] 결과 없음")
            return False, arm
        result, code = wrapped.result, wrapped.result.error_code.val
        points = len(result.planned_trajectory.joint_trajectory.points)
        self.get_logger().info(
            f"[{stage}] error={moveit_error_name(code)}({code}), "
            f"trajectory_points={points}, planning_time={result.planning_time:.3f}s")
        self._log_moveit_failure_details(stage, result)
        return code == MoveItErrorCodes.SUCCESS, arm

    def _log_moveit_failure_details(self, stage, result):
        """MoveGroup 응답으로 확인 가능한 실패 정보를 이 노드 로그에 표시합니다."""
        code = result.error_code.val
        if code == MoveItErrorCodes.SUCCESS:
            return

        trajectory = result.planned_trajectory.joint_trajectory
        points = trajectory.points
        self.get_logger().error(
            f"[{stage}] MoveIt 실패: {moveit_error_name(code)}({code}), "
            f"planning_time={result.planning_time:.3f}s, "
            f"trajectory_points={len(points)}")

        if code == MoveItErrorCodes.INVALID_MOTION_PLAN:
            self.get_logger().error(
                f"[{stage}] 생성된 경로가 최종 유효성 검사를 통과하지 못했습니다. "
                "주요 원인: 경로 중 충돌, 관절 위치/속도/가속도 제한 위반, "
                "시작 상태 불일치, 또는 trajectory 시간값 오류. "
                "정확한 충돌 링크 등은 move_group 로그를 함께 확인하세요.")

        if not points:
            self.get_logger().error(
                f"[{stage}] 반환된 joint trajectory가 비어 있습니다.")
            return

        previous_time = -1.0
        for index, point in enumerate(points):
            point_time = (float(point.time_from_start.sec)
                          + float(point.time_from_start.nanosec) * 1e-9)
            values = list(point.positions) + list(point.velocities) + list(point.accelerations)
            if not math.isfinite(point_time) or any(not math.isfinite(v) for v in values):
                self.get_logger().error(
                    f"[{stage}] trajectory point {index}에 NaN/Inf가 있습니다.")
            if point_time <= previous_time:
                self.get_logger().error(
                    f"[{stage}] trajectory 시간이 증가하지 않습니다: "
                    f"point={index}, time={point_time:.6f}s, previous={previous_time:.6f}s")
            previous_time = point_time

    ik_plan_execute = ik_plan_excute

    def _current_tcp_pose(self, link, timeout_sec=3.0):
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
                rclpy.spin_once(self, timeout_sec=0.11)
        return None

    def linear_move(self, start=START, goal=GOAL, rpy=None, steps=40,
                    max_step=0.03, offset=None):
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

    def move_c(self, start=START, center_angle_deg=0.0,
               turn_angle_deg=math.degrees(ARC_ANGLE),
               rpy=None, rotate_tcp=True,
               steps=ARC_STEPS, max_step=0.003, arm="right"):
        """점 ``start``에서 0.07 m 떨어진 중심을 기준으로 원호 이동한다.

        ``center_angle_deg``는 X-Z 평면에서 -Z 방향을 0도로 하며,
        양수일 때 +X 방향으로 기울어진다. ``turn_angle_deg``는 중심을
        기준으로 실제 회전할 각도이며, 부호로 회전 방향을 선택한다.
        """
        try:
            center_angle_deg = float(center_angle_deg)
            turn_angle_deg = float(turn_angle_deg)
        except (TypeError, ValueError):
            self.get_logger().error(
                "center_angle_deg와 turn_angle_deg는 숫자여야 합니다.")
            return False
        if not (math.isfinite(center_angle_deg)
                and math.isfinite(turn_angle_deg)):
            self.get_logger().error(
                "center_angle_deg와 turn_angle_deg는 유한한 숫자여야 합니다.")
            return False

        # CIRC 이동은 오른팔 전용이다. start=None이면 오른팔 TCP의 현재
        # 위치와 자세를 원호의 시작 pose로 사용한다.
        arm = "right"
        arm_config = self._arm_config(arm)
        if arm_config is None:
            return False
        selected_controller, group, link = arm_config
        if start is None:
            current_pose = self._current_tcp_pose(link)
            if current_pose is None:
                return False
            start, current_q = current_pose
            if rpy is None:
                rpy = current_q
            self.get_logger().info(
                f"현재 오른팔 TCP에서 CIRC 이동: start={start}")

        center_angle = math.radians(center_angle_deg)
        turn_angle = math.radians(turn_angle_deg)
        center = (
            start[0] + ARC_RADIUS * math.sin(center_angle),
            start[1],
            start[2] - ARC_RADIUS * math.cos(center_angle),
        )
        if rpy is None:
            rpy = self._rpy_for_arm(arm)
            self.get_logger().info(f"{arm} 기본 RPY 자동 선택: {rpy}")
        self.get_logger().info(
            "CIRC 중심 자동 계산: "
            f"start={start}, center={center}, radius={ARC_RADIUS:.3f} m, "
            f"center_angle={center_angle_deg:.1f}도 (-Z 기준, +X 방향 양수)")
        self.get_logger().info(
            "CIRC TCP 자세: "
            "시작 자세 추가 보정 없음, "
            f"원호 중 TCP 회전={'사용' if rotate_tcp else '고정'}")
        if not self.activate_arm_controller(selected_controller):
            return False
        if not self.ik_plan_excute(
                start, rpy, stage="CIRC 시작점 IK", arm=arm):
            return False
        self.get_logger().info(
            f"Pilz CIRC 이동: base_link Y축 기준 {turn_angle_deg:.1f}도")
        
        waypoints = self.make_arc_waypoints(
            start, center, turn_angle, rpy, rotate_tcp, steps)
        if not waypoints:
            return False

        # ---------------------------------------------------------
        # [추가] 마커 퍼블리시 (원호 이동 궤적점: 파란색)
        # ---------------------------------------------------------
        self.marker_gen.publish_path(waypoints, label="circ_path", r=0.0, g=0.5, b=1.0)

        target_pose = waypoints[-1]
        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.01] * 3)
        target_pc = PositionConstraint(link_name=link, weight=1.0)
        target_pc.header.frame_id = "base_link"
        target_pc.constraint_region.primitives = [box]
        target_pc.constraint_region.primitive_poses = [target_pose]
        tolerance_rad = math.radians(2.0)
        target_oc = OrientationConstraint(
            link_name=link,
            orientation=target_pose.orientation,
            absolute_x_axis_tolerance=tolerance_rad,
            absolute_y_axis_tolerance=tolerance_rad,
            absolute_z_axis_tolerance=tolerance_rad,
            weight=1.0,
        )
        target_oc.header.frame_id = "base_link"

        center_pose = Pose()
        (center_pose.position.x, center_pose.position.y,
         center_pose.position.z) = center
        center_pose.orientation.w = 1.0
        center_pc = PositionConstraint(link_name=link, weight=1.0)
        center_pc.header.frame_id = "base_link"
        # Pilz CIRC는 path_constraints의 primitive_pose를 원 중심으로
        # 사용한다. 여기에 primitive까지 넣으면 ValidateSolution이 이를
        # 실제 TCP 경로 제약으로 해석해 원호상의 모든 점을 거부한다.
        center_pc.constraint_region.primitive_poses = [center_pose]

        goal = MoveGroup.Goal()
        req: MotionPlanRequest = goal.request
        req.group_name = group
        req.pipeline_id = "pilz_industrial_motion_planner"
        req.planner_id = "CIRC"
        req.num_planning_attempts = 8
        req.allowed_planning_time = 4.0
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.08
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
                   tolerance=0.005, pipeline="ompl",
                   planner="OMPL_PLANNER", plan_only=False):
        if not joint_names or len(joint_names) != len(joint_positions):
            self.get_logger().error("joint_names와 joint_positions 길이가 같아야 합니다.")
            return False
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group_name
        req.pipeline_id = pipeline
        req.planner_id = planner
        req.num_planning_attempts = 8
        req.allowed_planning_time = 4.0
        req.max_velocity_scaling_factor = 0.18
        req.max_acceleration_scaling_factor = 0.5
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
        req.planner_id = "OMPL_PLANNER"
        req.num_planning_attempts = 8
        req.allowed_planning_time = 4.0
        req.max_velocity_scaling_factor = 0.18
        req.max_acceleration_scaling_factor = 0.5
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
        result = wrapped.result
        code = result.error_code.val
        self.get_logger().info(
            f"[{stage}] error={moveit_error_name(code)}({code})")
        self._log_moveit_failure_details(stage, result)
        return code == MoveItErrorCodes.SUCCESS

class ObstacleManager:
    """MoveIt이 경로 계획 시 회피할 수 있도록 3D 장애물을 생성/삭제하는 클래스"""
    def __init__(self, node):
        self.node = node
        # Planning Scene 업데이트를 위한 퍼블리셔 (큐 사이즈 10)
        self.scene_pub = node.create_publisher(PlanningScene, '/planning_scene', 10)
        self.active_obstacles = []

    def add_box(self, name, size_xyz, pose_xyz, rpy=(0.0, 0.0, 0.0), frame_id="base_link"):
        """
        지정된 위치와 크기로 박스 형태의 장애물을 소환합니다.
        - name: 장애물 고유 이름 (예: "desk")
        - size_xyz: (가로, 세로, 높이) 크기 m단위 (예: [0.5, 0.5, 0.11])
        - pose_xyz: 중심점 좌표 (예: [0.2, -0.2, 0.5])
        """
        scene_msg = PlanningScene()
        scene_msg.is_diff = True  # 기존 환경을 유지한 채 덮어쓰기 허용

        obj = CollisionObject()
        obj.id = name
        obj.header.frame_id = frame_id
        
        # 형태 및 크기
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(size_xyz[0]), float(size_xyz[1]), float(size_xyz[2])]
        
        # 위치 및 회전
        pose = Pose()
        pose.position.x = float(pose_xyz[0])
        pose.position.y = float(pose_xyz[1])
        pose.position.z = float(pose_xyz[2])
        
        # 기존에 정의된 전역 quaternion 함수 사용
        q = quaternion(rpy[0], rpy[1], rpy[2])
        pose.orientation.x = q[0]
        pose.orientation.y = q[1]
        pose.orientation.z = q[2]
        pose.orientation.w = q[3]

        obj.primitives.append(primitive)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD

        scene_msg.world.collision_objects.append(obj)
        self.scene_pub.publish(scene_msg)
        
        if name not in self.active_obstacles:
            self.active_obstacles.append(name)
        self.node.get_logger().info(f"[장애물 생성] '{name}' (크기: {size_xyz}, 위치: {pose_xyz})")

    def remove_obstacle(self, name):
        """특정 이름의 장애물만 삭제합니다."""
        scene_msg = PlanningScene()
        scene_msg.is_diff = True

        obj = CollisionObject()
        obj.id = name
        obj.operation = CollisionObject.REMOVE

        scene_msg.world.collision_objects.append(obj)
        self.scene_pub.publish(scene_msg)
        
        if name in self.active_obstacles:
            self.active_obstacles.remove(name)
        self.node.get_logger().info(f"[장애물 삭제] '{name}'")

    def remove_all(self):
        """소환된 모든 장애물을 일괄 삭제합니다."""
        if not self.active_obstacles:
            return
            
        scene_msg = PlanningScene()
        scene_msg.is_diff = True

        for name in self.active_obstacles:
            obj = CollisionObject()
            obj.id = name
            obj.operation = CollisionObject.REMOVE
            scene_msg.world.collision_objects.append(obj)
            
        self.scene_pub.publish(scene_msg)
        self.node.get_logger().info(f"[장애물 전체 삭제] {self.active_obstacles}")
        self.active_obstacles.clear()

def main():
    rclpy.init()
    node = IKSolver()
    try:
        success = node._init_attention()
        if success:
            success = node.play_motion("bad")
        # if success:
        #     success = node.play_motion("hello")

        # if success:
        #             success = node.play_motion("hello2")
#         success = node.ik_plan_excute(
#                 target=(-0.234, -0.1, 0.975),
#                 stage="IK 이동",
#             )
#         time.sleep(1.0)
# # target=(0.045, -0.163, 1.02),
#         # if success:
#         #     success = node.linear_move(
#         #         start=None,
#         #         goal=(0.234, -0.2, 0.975),
#         #     )
#         # time.sleep(1.0)
#         if success:
#             success = node.move_c(
#                 start=None,
#                 center_angle_deg=0.0,
#                 turn_angle_deg=90.0,
#             )
        # 1. 하드웨어 전원 스위치는 처음에 '듀얼 암'으로 딱 한 번만 켭니다.
        # box_size=(2.0,0.5,0.11)
        # box_xyz=(0.0,-0.2,0.73)

        # obsticle.remove_all()
        # time.sleep(0.1)
        # obsticle.add_box("desk",box_size,box_xyz)

        # success = node.activate_arm_controller(CTRL_DUAL)

        # # # 2. 전원이 켜졌다면, 왼팔 먼저 궤적을 계산하고 이동합니다. (컨트롤러 변경 안 함)
        # if success:
        #     success = node.joint_move(
        #         joint_names=LEFT_ARM_JOINTS, 
        #         joint_positions=[0.0] * 7,   
        #         group_name="left_arm",       # 머리(MoveIt)에게 왼팔만 계산하라고 지시
        #         stage="왼팔 Attention"
        #     )
        # 3. 왼팔 이동이 끝났다면, 오른팔 궤적을 계산하고 이동합니다. (컨트롤러 변경 안 함)
        # if success:
        #     success = node.joint_move(
        #         joint_names=RIGHT_ARM_JOINTSs,
        #         joint_positions=[0.0] * 7,
        #         group_name="right_arm",      # 머리(MoveIt)에게 오른팔만 계산하라고 지시
        #         stage="오른팔 Attention"
        #     )
        # if success:
        #     success = node.joint_move(
        #         joint_names=tuple(attention.keys()),
        #         joint_positions=tuple(attention.values()),
        #         group_name="dual_arm",      
        #         stage="양팔 Attention"
        #     )
        # time.sleep(2)
        
        # 4. 양팔이 모두 0도가 되었다면, 지정된 IK 타겟으로 왼팔을 뻗습니다.
        

        # success = node.ik_plan_excute(
        #         target=(-0.159, -0.08, 0.956),
        #         stage="IK 이동",
        #     )

        # time.sleep(2)
        # if success:
        #     success = node.linear_move(
        #         start=None,
        #         goal=(-0.159, -0.35, 0.956),
        #     )
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
