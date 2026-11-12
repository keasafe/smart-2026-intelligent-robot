#!/usr/bin/env python3
# ROS 2 Humble + MoveIt2

import math
import time
from typing import List

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
)

from controller_manager_msgs.srv import SwitchController, ListControllers
from builtin_interfaces.msg import Duration as DurationMsg


PLANNER_ID = "RRTConnectkConfigDefault"
PIPELINE_ID = "ompl"
PLANNING_TIME = 10.0
PLANNING_ATTEMPTS = 3
JOINT_TOL_RAD = math.radians(0.5)

CTRL_LEFT = "left_arm_controller"
CTRL_RIGHT = "right_arm_controller"
CTRL_DUAL = "dual_arm_controller"


JOINT_GROUPS = {
    "dual_arm": [
        "spine_joint",

        "L_shoulder_joint1",
        "L_shoulder_joint2",
        "L_elbow_joint",
        "L_arm_joint",
        "L_wrist_joint1",
        "L_wrist_joint2",
        "L_wrist_joint3",

        "R_shoulder_joint1",
        "R_shoulder_joint2",
        "R_elbow_joint",
        "R_arm_joint",
        "R_wrist_joint1",
        "R_wrist_joint2",
        "R_wrist_joint3",
    ],
}


class JointSpaceMoveGroupExecutor(Node):
    def __init__(self):
        super().__init__("joint_space_movegroup_executor")

        self.client = ActionClient(self, MoveGroup, "/move_action")

        self.get_logger().info("MoveGroup 액션 서버 연결 대기 중...")
        while not self.client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info("... /move_action 준비 대기")
        self.get_logger().info("MoveGroup 액션 서버 연결됨.")

        self.cm_ns = "/controller_manager"

        self.cli_switch = self.create_client(
            SwitchController,
            f"{self.cm_ns}/switch_controller"
        )

        self.cli_list = self.create_client(
            ListControllers,
            f"{self.cm_ns}/list_controllers"
        )

        for c, name in [
            (self.cli_switch, "switch_controller"),
            (self.cli_list, "list_controllers")
        ]:
            while not c.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f"{self.cm_ns}/{name} 서비스 대기 중...")

        self.joint_names: List[str] = JOINT_GROUPS["dual_arm"]

        self._wait_for_controllers(
            [CTRL_DUAL],
            timeout_sec=12.0,
            poll=0.3
        )

    def _list_controllers(self):
        req = ListControllers.Request()
        fut = self.cli_list.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        return fut.result()

    def _known_controllers(self) -> set:
        res = self._list_controllers()

        if not res:
            return set()

        return {c.name for c in res.controller}

    def _is_active(self, name: str) -> bool:
        res = self._list_controllers()

        if not res:
            return False

        for c in res.controller:
            if c.name == name:
                return c.state.lower() == "active"

        return False

    def _wait_for_controllers(self, names, timeout_sec=10.0, poll=0.2) -> bool:
        deadline = time.time() + timeout_sec
        need = set(names)

        while time.time() < deadline:
            known = self._known_controllers()

            if need.issubset(known):
                return True

            time.sleep(poll)

        self.get_logger().warn(
            f"컨트롤러 로드 대기 시간 초과: 필요={need}, 현재={self._known_controllers()}"
        )

        return False

    def _to_duration(self, seconds: float) -> DurationMsg:
        s = int(seconds)
        ns = int((seconds - s) * 1e9)

        return DurationMsg(sec=s, nanosec=ns)

    def _switch_controllers(
        self,
        activate_list=None,
        deactivate_list=None,
        timeout=3.0,
        strict=False
    ) -> bool:

        if activate_list is None:
            activate_list = []

        if deactivate_list is None:
            deactivate_list = []

        req = SwitchController.Request()

        req.activate_controllers = list(activate_list)
        req.deactivate_controllers = list(deactivate_list)

        try:
            req.strictness = (
                SwitchController.Request.STRICT
                if strict
                else SwitchController.Request.BEST_EFFORT
            )
        except Exception:
            req.strictness = 2 if strict else 1

        if hasattr(req, "activate_asap"):
            req.activate_asap = True
        elif hasattr(req, "start_asap"):
            req.start_asap = True

        req.timeout = self._to_duration(float(timeout))

        fut = self.cli_switch.call_async(req)
        rclpy.spin_until_future_complete(self, fut)

        resp = fut.result()

        if resp is None:
            self.get_logger().warn("switch_controllers 응답 없음")
            return False

        if hasattr(resp, "ok"):
            return bool(resp.ok)

        if hasattr(resp, "success"):
            return bool(resp.success)

        if hasattr(resp, "return_code"):
            return int(resp.return_code) == 0

        return all(self._is_active(n) for n in activate_list)

    def _activate_dual_only(self) -> bool:
        self.get_logger().info("스위칭 확인: dual 활성화, left/right 비활성화")

        known = self._known_controllers()

        st_left = self._is_active(CTRL_LEFT)
        st_right = self._is_active(CTRL_RIGHT)
        st_dual = self._is_active(CTRL_DUAL)

        activate_list = []
        deactivate_list = []

        if CTRL_DUAL in known and not st_dual:
            activate_list.append(CTRL_DUAL)

        if CTRL_LEFT in known and st_left:
            deactivate_list.append(CTRL_LEFT)

        if CTRL_RIGHT in known and st_right:
            deactivate_list.append(CTRL_RIGHT)

        if not activate_list and not deactivate_list:
            self.get_logger().info(
                f"스위칭 불필요: left={st_left}, right={st_right}, dual={st_dual}"
            )
            return st_dual

        ok = self._switch_controllers(
            activate_list=activate_list,
            deactivate_list=deactivate_list,
            timeout=3.0,
            strict=False
        )

        time.sleep(0.5)

        st_left = self._is_active(CTRL_LEFT)
        st_right = self._is_active(CTRL_RIGHT)
        st_dual = self._is_active(CTRL_DUAL)

        self.get_logger().info(
            f"[현재 상태] left={st_left}, right={st_right}, dual={st_dual}"
        )

        if not ok:
            self.get_logger().warn("컨트롤러 스위칭 요청이 실패했습니다.")

        if not st_dual:
            self.get_logger().error("dual_arm_controller가 active가 아닙니다.")
            return False

        return True

    def build_goal_joint(
        self,
        group_name: str,
        joint_names: List[str],
        target_positions_rad: List[float],
        plan_only: bool = False,
        vel=0.1,
        acc=0.1
    ) -> MoveGroup.Goal:

        goal = MoveGroup.Goal()
        req: MotionPlanRequest = goal.request

        req.group_name = group_name
        req.pipeline_id = PIPELINE_ID
        req.planner_id = PLANNER_ID
        req.allowed_planning_time = PLANNING_TIME
        req.num_planning_attempts = PLANNING_ATTEMPTS

        req.max_velocity_scaling_factor = float(vel)
        req.max_acceleration_scaling_factor = float(acc)

        req.start_state.is_diff = True

        jcs: List[JointConstraint] = []

        for name, pos in zip(joint_names, target_positions_rad):
            jc = JointConstraint()

            jc.joint_name = name
            jc.position = float(pos)
            jc.tolerance_above = JOINT_TOL_RAD
            jc.tolerance_below = JOINT_TOL_RAD
            jc.weight = 1.0

            jcs.append(jc)

        cnst = Constraints()
        cnst.name = "joint_goal"
        cnst.joint_constraints = jcs

        req.goal_constraints = [cnst]

        goal.planning_options.plan_only = bool(plan_only)

        return goal

    def send_and_wait(self, goal: MoveGroup.Goal) -> bool:
        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)

        gh = send_future.result()

        if gh is None or not gh.accepted:
            self.get_logger().warn("MoveGroup 목표가 거부되었습니다.")
            return False

        res_future = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)

        res_wrap = res_future.result()

        if res_wrap is None:
            self.get_logger().warn("MoveGroup 결과 수신 실패")
            return False

        code = res_wrap.result.error_code.val

        if code == MoveItErrorCodes.SUCCESS:
            self.get_logger().info("플래닝/실행 성공")
            return True

        self.get_logger().warn(f"실패: MoveItErrorCodes={code}")
        return False

    def move_with_angle(self, arm_info_dict) -> bool:
        if not isinstance(arm_info_dict, dict):
            self.get_logger().error("arm_info_dict가 dict가 아닙니다.")
            return False

        speed = float(arm_info_dict.get("speed", 0.2))
        spine = float(arm_info_dict.get("spine", 0.125))

        left_vals = arm_info_dict.get("left", None)
        right_vals = arm_info_dict.get("right", None)

        if left_vals is None or right_vals is None:
            self.get_logger().error("arm_info_dict에 'left'와 'right'가 모두 필요합니다.")
            return False

        if len(left_vals) != 7:
            self.get_logger().error(f"left 개수 불일치: 기대=7 실제={len(left_vals)}")
            return False

        if len(right_vals) != 7:
            self.get_logger().error(f"right 개수 불일치: 기대=7 실제={len(right_vals)}")
            return False

        try:
            spine_rad = float(spine)
            
            left_rads = [
                math.radians(float(deg))
                for deg in left_vals
            ]

            right_rads = [
                math.radians(float(deg))
                for deg in right_vals
            ]

        except Exception as e:
            self.get_logger().error(f"deg→rad 변환 실패: {e}")
            return False

        targets_rad = [spine_rad] + left_rads + right_rads

        if len(targets_rad) != len(self.joint_names):
            self.get_logger().error(
                f"목표 개수 불일치: joint_names={len(self.joint_names)}, targets={len(targets_rad)}"
            )
            return False

        goal = self.build_goal_joint(
            group_name="dual_arm",
            joint_names=self.joint_names,
            target_positions_rad=targets_rad,
            plan_only=False,
            vel=speed,
            acc=speed
        )

        return self.send_and_wait(goal)

    def run(self):
        if not self._activate_dual_only():
            self.get_logger().error("dual_arm_controller 활성화 실패. 실행 중단.")
            return

        ready_dicts = [
            {
                "spine": 0.125,

                "left":  [0, 0, 0, 0, 0, 0, 0 ],
                "right": [0, 0, 0, 0, 0, 0, 0],

                "speed": 0.7
            },
        ]


        selected_dicts = ready_dicts

        for i, arm_info in enumerate(selected_dicts, start=1):
            self.get_logger().info(
                f"({i}/{len(selected_dicts)}) 번째 자세 실행 중..."
            )

            ok = self.move_with_angle(arm_info)

            if not ok:
                self.get_logger().warn("실패. 파라미터/충돌/도달범위 등을 점검하세요.")
            else:
                self.get_logger().info("동작 완료.")

            time.sleep(2.0)

        self.get_logger().info("모든 자세 완료.")


def main():
    rclpy.init()

    node = JointSpaceMoveGroupExecutor()

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()