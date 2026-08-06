#!/usr/bin/env python3
"""
MuJoCo 仿真引擎 ROS 2 节点
============================
加载机器人+场景 MJCF 模型，以固定频率执行 mj_step() 物理循环。
持有 model / data / renderer，并组合 JointController 和 CameraPublisher。

参数 (ROS 2 params):
    model_path    - MJCF 模型文件路径
    physics_rate  - 物理仿真频率 Hz (默认: 500)
    gui           - 是否启用 MuJoCo 图形界面 (默认: true)
    enable_camera - 是否启用摄像头渲染与发布 (默认: true, false 时不开渲染器不发布 /camera/*)
    camera_name   - MuJoCo 相机名 (默认: "head_rgbd")
    camera_width  - 渲染宽度 (默认: 640)
    camera_height - 渲染高度 (默认: 480)
    depth_near    - 深度近平面 m (默认: 0.2)
    depth_far     - 深度远平面 m (默认: 3.0)
"""

import os

import mujoco
from mujoco import viewer as mujoco_viewer
import rclpy
from rclpy.node import Node
import yaml
from ament_index_python.packages import get_package_share_directory

from sim.camera import DepthRenderer, CameraPublisher
from sim.joint import JointController
from sim.object_publisher import ObjectPublisher
from sim.contact_publisher import ContactPublisher

from std_srvs.srv import Trigger


class SimNode(Node):
    """MuJoCo 仿真引擎节点

    持有:
      - model / data  — MuJoCo 仿真对象
      - renderer       — 离屏深度渲染器
      - joint_ctrl     — 关节指令接收器 (订阅 /joint_command)
      - camera_pub     — RGB-D 摄像头发布器
    """

    def __init__(self):
        super().__init__("sim_node")

        # ---- 从 YAML 加载参数默认值 ----
        sim_share = get_package_share_directory("sim")
        yaml_path = os.path.join(sim_share, "config", "sim_params.yaml")
        yaml_params = {}
        if os.path.exists(yaml_path):
            with open(yaml_path, "r") as f:
                yaml_params = yaml.safe_load(f) or {}
            self.get_logger().info(f"已加载配置文件: {yaml_path}")
        else:
            self.get_logger().warn(f"配置文件不存在: {yaml_path}，使用内置默认值")

        # 声明所有参数（优先使用 YAML 值，回退到内置默认值）
        # --- 仿真核心 ---
        self.declare_parameter("model_path",
            yaml_params.get("model_path", ""))
        self.declare_parameter("physics_rate",
            yaml_params.get("physics_rate", 500))
        self.declare_parameter("gui",
            yaml_params.get("gui", True))

        # --- 摄像头 ---
        self.declare_parameter("enable_camera",
            yaml_params.get("enable_camera", True))
        self.declare_parameter("camera_name",
            yaml_params.get("camera_name", "head_rgbd"))
        self.declare_parameter("camera_width",
            yaml_params.get("camera_width", 640))
        self.declare_parameter("camera_height",
            yaml_params.get("camera_height", 480))
        self.declare_parameter("depth_near",
            yaml_params.get("depth_near", 0.2))
        self.declare_parameter("depth_far",
            yaml_params.get("depth_far", 3.0))
        self.declare_parameter("publish_rate",
            yaml_params.get("publish_rate", 30))
        self.declare_parameter("frame_id",
            yaml_params.get("frame_id", "head_rgbd"))
        self.declare_parameter("display",
            yaml_params.get("display", True))

        # --- 关节状态 ---
        self.declare_parameter("joint_state_rate",
            yaml_params.get("joint_state_rate", 50))

        model_path    = self.get_parameter("model_path").value
        physics_rate  = self.get_parameter("physics_rate").value
        gui           = self.get_parameter("gui").value
        enable_camera = self.get_parameter("enable_camera").value
        camera_name   = self.get_parameter("camera_name").value
        camera_width  = self.get_parameter("camera_width").value
        camera_height = self.get_parameter("camera_height").value
        depth_near    = self.get_parameter("depth_near").value
        depth_far     = self.get_parameter("depth_far").value

        # ---- 加载模型 ----
        if not model_path:
            # 默认路径：workspace 根目录下的 robot_model/scene_with_robot.xml
            ws_root = os.path.abspath(
                os.path.join(sim_share, "..", "..", "..", "..")
            )
            model_path = os.path.join(ws_root, "robot_model", "scene_with_robot.xml")
            self.get_logger().info(f"未指定模型路径，使用默认: {model_path}")
        if not os.path.exists(model_path):
            self.get_logger().error(f"模型文件不存在: {model_path}")
            self.get_logger().error("请先运行: python3 src/convert/merge_scene.py")
            raise FileNotFoundError(model_path)

        self.get_logger().info(f"加载模型: {model_path}")
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data  = mujoco.MjData(self.model)

        # ---- MuJoCo 图形界面 (被动 viewer, 独立线程) ----
        self._viewer = None
        if gui:
            try:
                self._viewer = mujoco_viewer.launch_passive(self.model, self.data)
                self.get_logger().info("MuJoCo GUI 已启动")
            except Exception as e:
                self.get_logger().warn(f"MuJoCo GUI 启动失败: {e}")

        # ---- 深度渲染器 ----
        self.renderer = None
        if enable_camera:
            self.renderer = DepthRenderer(
                self.model, camera_name=camera_name,
                width=camera_width, height=camera_height,
                depth_near=depth_near, depth_far=depth_far,
            )

        # ---- 关节控制器 (订阅 /joint_command) ----
        self.joint_ctrl = JointController(self.model, self.data, self)

        # ---- 摄像头发布器 ----
        self.camera_pub = None
        if enable_camera:
            self.camera_pub = CameraPublisher(self.model, self.data, self.renderer, self)
        else:
            self.get_logger().info("摄像头已禁用 (enable_camera=false)")

        # ---- 物体位姿发布器 ----
        self.object_pub = ObjectPublisher(self.model, self.data, self)

        # ---- 接触力发布器 ----
        self.contact_pub = ContactPublisher(self.model, self.data, self)

        # ---- 场景重置服务 ----
        self._initial_qpos = self.data.qpos.copy()
        self._initial_qvel = self.data.qvel.copy()
        self._reset_srv = self.create_service(
            Trigger, "/sim/reset", self._on_reset)

        # ---- 物理步进定时器 ----
        period = 1.0 / physics_rate
        self._timer = self.create_timer(period, self._physics_step)
        self._step_counter = 0

        # 日志
        n_joints = self.model.njnt
        n_bodies = self.model.nbody
        if enable_camera:
            cam_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
            fov_msg = f"{self.model.cam_fovy[cam_id]:.1f}°" if cam_id >= 0 else "N/A"
            camera_msg = f"camera={camera_name} fov={fov_msg} {camera_width}x{camera_height}"
        else:
            camera_msg = "camera=off"

        self.get_logger().info(
            f"仿真已启动 | {n_bodies} bodies, {n_joints} joints, "
            f"{physics_rate} Hz | {camera_msg}"
        )

    # ---- 场景重置 ----

    def _on_reset(self, request, response):
        """重置 MuJoCo 仿真到初始状态。"""
        self.data.qpos[:] = self._initial_qpos
        self.data.qvel[:] = self._initial_qvel
        self.data.time = 0.0
        mujoco.mj_forward(self.model, self.data)
        self._step_counter = 0
        self.get_logger().info("场景已重置")
        response.success = True
        response.message = "场景已重置到初始状态"
        return response

    # ---- 物理步进 ----

    def _physics_step(self):
        """定时回调: mj_step + viewer 同步"""
        mujoco.mj_step(self.model, self.data)
        if self._viewer is not None:
            self._viewer.sync()
        self._step_counter += 1


def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node._viewer is not None:
            node._viewer.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()