#!/usr/bin/env python3
"""手臂位姿初始化节点。

启动后延迟等待系统就绪，发布预设的左右臂末端目标位姿到
``left_arm/target_pose`` / ``right_arm/target_pose``，由 ``plan_node`` 触发规划执行。

同时提供 ``/arm_init/trigger`` 服务（std_srvs/Trigger），
RL 环境在每次 reset 时调用此服务重新初始化手臂位姿。

参数:
    delay_s      (float, 默认 3.0)  — 启动后等待秒数
    config_file  (string)           — 位姿配置文件路径
"""

import os

from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion
from std_srvs.srv import Trigger
import rclpy
from rclpy.node import Node
import yaml


class ArmInitNode(Node):
    """发布双臂初始目标位姿，支持启动时自动执行和服务触发。"""

    def __init__(self):
        super().__init__("arm_init")

        # 默认配置文件路径（多项回退）
        this_file = os.path.abspath(__file__)
        default_config = ""
        for p in [
            # 1. 源码目录（__file__ → .../build/planner/planner → ws/src/planner/config/）
            os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
                os.path.dirname(this_file)))), "src", "planner", "config",
                "arm_init_poses.yaml"),
            # 2. ament share 目录
            os.path.join(
                os.path.dirname(os.path.dirname(this_file)),
                "share", "planner", "config", "arm_init_poses.yaml"),
        ]:
            if os.path.exists(p):
                default_config = p
                break
        if not default_config:
            self.get_logger().error(f"找不到 arm_init_poses.yaml! (file={this_file})")
        self.declare_parameter("config_file", default_config)
        self.declare_parameter("delay_s", 3.0)

        # 从 YAML 加载位姿并声明参数
        config_file = self.get_parameter("config_file").value
        with open(config_file, "r") as f:
            config = yaml.safe_load(f)
        params = config["arm_init"]["ros__parameters"]
        self._delay_s = float(params.get("delay_s",
                              self.get_parameter("delay_s").value))
        for key in ["left_pos_x", "left_pos_y", "left_pos_z",
                    "left_rot_x", "left_rot_y", "left_rot_z", "left_rot_w",
                    "right_pos_x", "right_pos_y", "right_pos_z",
                    "right_rot_x", "right_rot_y", "right_rot_z", "right_rot_w"]:
            self.declare_parameter(key, params[key])

        # ── 发布器 ──
        self._pub_left = self.create_publisher(
            PoseStamped, "left_arm/target_pose", 10)
        self._pub_right = self.create_publisher(
            PoseStamped, "right_arm/target_pose", 10)

        # ── 启动时自动执行一次 ──
        self._timer = self.create_timer(self._delay_s, self._publish_and_stop)
        self.get_logger().info(
            f"手臂初始化节点已就绪，{self._delay_s}s 后自动发布 | "
            f"服务: /arm_init/trigger")

        # ── 触发服务（RL reset 时调用）──
        self._srv = self.create_service(
            Trigger, "/arm_init/trigger", self._on_trigger)

    # ── 位姿构建 ──

    def _pose_from_params(self, side: str) -> Pose:
        return Pose(
            position=Point(
                x=float(self.get_parameter(f"{side}_pos_x").value),
                y=float(self.get_parameter(f"{side}_pos_y").value),
                z=float(self.get_parameter(f"{side}_pos_z").value),
            ),
            orientation=Quaternion(
                x=float(self.get_parameter(f"{side}_rot_x").value),
                y=float(self.get_parameter(f"{side}_rot_y").value),
                z=float(self.get_parameter(f"{side}_rot_z").value),
                w=float(self.get_parameter(f"{side}_rot_w").value),
            ),
        )

    # ── 发布 ──

    def _publish_targets(self):
        now = self.get_clock().now().to_msg()
        for side, pub in [("left", self._pub_left),
                          ("right", self._pub_right)]:
            msg = PoseStamped()
            msg.header.stamp = now
            msg.header.frame_id = "base"
            msg.pose = self._pose_from_params(side)
            pub.publish(msg)
            p = msg.pose.position
            self.get_logger().info(
                f"[{side}] 目标位姿: ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})")

    def _publish_and_stop(self):
        """启动时延迟发布一次后销毁定时器。"""
        self._publish_targets()
        self._timer.cancel()
        self.get_logger().info("双臂初始化位姿已发布（启动时）")

    # ── 服务回调 ──

    def _on_trigger(self, request, response):
        """收到 /arm_init/trigger 请求时重新发布位姿。"""
        self.get_logger().info("收到初始化请求，重新发布手臂位姿")
        self._publish_targets()
        response.success = True
        response.message = "手臂初始化位姿已发布"
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ArmInitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
