#!/usr/bin/env python3
"""手臂位姿初始化节点。

启动后延迟等待系统就绪，将预设的左右臂末端目标位姿发布到
``/moveit/<arm>/target_pose``，由 ``planning_node`` 触发规划执行。

参数:
    delay_s      (float, 默认 3.0)  — 启动后等待秒数
    left_pos_x/y/z, left_rot_x/y/z/w   — 左手目标位姿
    right_pos_x/y/z, right_rot_x/y/z/w — 右手目标位姿
"""

from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion
import rclpy
from rclpy.node import Node
import yaml

class ArmInitNode(Node):
    """发布双臂初始目标位姿。"""

    def __init__(self):
        super().__init__("arm_init")

        self.declare_parameter("config_file", "src/planner/config/arm_init_poses.yaml")
        # ── 参数 ──

        with open(self.get_parameter("config_file").value, "r") as f:
            config = yaml.safe_load(f)
            self.declare_parameter("delay_s", config["arm_init"]["ros__parameters"]["delay_s"])
            self.declare_parameter("left_pos_x", config["arm_init"]["ros__parameters"]["left_pos_x"])
            self.declare_parameter("left_pos_y", config["arm_init"]["ros__parameters"]["left_pos_y"])
            self.declare_parameter("left_pos_z", config["arm_init"]["ros__parameters"]["left_pos_z"])
            self.declare_parameter("left_rot_x", config["arm_init"]["ros__parameters"]["left_rot_x"])
            self.declare_parameter("left_rot_y", config["arm_init"]["ros__parameters"]["left_rot_y"])
            self.declare_parameter("left_rot_z", config["arm_init"]["ros__parameters"]["left_rot_z"])
            self.declare_parameter("left_rot_w", config["arm_init"]["ros__parameters"]["left_rot_w"])
            self.declare_parameter("right_pos_x", config["arm_init"]["ros__parameters"]["right_pos_x"])
            self.declare_parameter("right_pos_y", config["arm_init"]["ros__parameters"]["right_pos_y"])
            self.declare_parameter("right_pos_z", config["arm_init"]["ros__parameters"]["right_pos_z"])
            self.declare_parameter("right_rot_x", config["arm_init"]["ros__parameters"]["right_rot_x"])
            self.declare_parameter("right_rot_y", config["arm_init"]["ros__parameters"]["right_rot_y"])
            self.declare_parameter("right_rot_z", config["arm_init"]["ros__parameters"]["right_rot_z"])
            self.declare_parameter("right_rot_w", config["arm_init"]["ros__parameters"]["right_rot_w"])

        delay_s = self.get_parameter("delay_s").value

        # ── 发布器 ──
        self._pub_left = self.create_publisher(
            PoseStamped, "/moveit/left_arm/target_pose", 10)
        self._pub_right = self.create_publisher(
            PoseStamped, "/moveit/right_arm/target_pose", 10)

        # ── 延迟发布 ──
        self._delay_s = delay_s
        self._timer = self.create_timer(delay_s, self._publish_targets)
        self._published = False
        self.get_logger().info(f"手臂初始化节点已就绪，{delay_s}s 后发布目标位姿")

    def _pose_from_params(self, side: str) -> Pose:
        """从参数读取位姿。"""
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

    def _publish_targets(self):
        """发布左右臂目标位姿各一次后停止定时器。"""
        if self._published:
            return
        self._published = True
        self.destroy_timer(self._timer)

        now = self.get_clock().now().to_msg()

        for side, pub in [("left", self._pub_left), ("right", self._pub_right)]:
            msg = PoseStamped()
            msg.header.stamp = now
            msg.header.frame_id = "base"
            msg.pose = self._pose_from_params(side)
            pub.publish(msg)
            p = msg.pose.position
            o = msg.pose.orientation
            self.get_logger().info(
                f"[{side}] 目标位姿已发布 | "
                f"pos=({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) "
                f"rot=({o.x:.3f}, {o.y:.3f}, {o.z:.3f}, {o.w:.3f})"
            )

        self.get_logger().info("双臂初始化目标位姿发布完毕")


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
