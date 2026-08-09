#!/usr/bin/env python3
"""arm_track_node — MediaPipe 人体姿态 → 手臂末端差值遥操节点。

订阅对齐后的 RGB/深度（orbbec_node 发布），流程：

    mediapipe pose 检测肩/腕/食指指尖
    → 像素 + 深度反投影得到相机系 3D（肩、腕、指尖）
    → 人体臂向量 v = wrist − shoulder，臂长 |v|
    → 机器人末端目标 = robot_shoulder + R_cam2robot·(robot_len/human_len)·v
      （robot_shoulder / robot_len 启动时从机器人 MJCF 零位 FK 计算，YAML 可覆盖）
    → 朝向 = Rz(腕→指尖方位角映射) · q_fixed（q_fixed / yaw_offset 来自 YAML）
    → tf2 查当前末端位姿 → 位置差 + 四元数差
    → 发布 left_arm/delta_pose_joint / right_arm/delta_pose_joint
      （DeltaPoseJoint，joints 留空 → ik_node 退化为纯位姿增量 IK，零修改复用）

闭环说明：差值始终相对 TF 实际位姿计算（人不动但机器人未跟上时差值
非零会继续修正）；目标未变化且机器人已跟上时差值趋零，不发帧避免
ik_node 空转。检测丢失（可见度/深度无效）连续超过阈值帧后停止发送。

配置从 ``config/cam_teleop.yaml`` 读取（camera 段 + arm_track 段）。

用法:
    ros2 run cam_teleop arm_track_node
"""

import math
import os
import threading
import time

import cv2
import mujoco
import mediapipe as mp
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Quaternion
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from cv_bridge import CvBridge
from msgs.msg import DeltaPoseJoint

import tf2_ros


# ── MediaPipe Pose 关键点索引（33 点模型）──
LM_SHOULDER = {"left": 11, "right": 12}   # 肩
LM_WRIST = {"left": 15, "right": 16}      # 腕
LM_INDEX = {"left": 19, "right": 20}      # 食指指尖（方位角参考）

# ── 机器人臂关节（零位 FK 用，与 moveit_bridge ARM_MSG_FIELDS 一致）──
ARM_JOINT_FIELDS = [
    "shoulder_pitch", "shoulder_roll", "shoulder_yaw",
    "elbow_pitch", "elbow_yaw", "wrist_pitch", "wrist_roll",
]


def _load_config() -> dict:
    """从 cam_teleop share 目录加载 cam_teleop.yaml。"""
    path = os.path.join(
        get_package_share_directory("cam_teleop"), "config", "cam_teleop.yaml")
    with open(path, "r") as f:
        return yaml.safe_load(f)


def _depth_colormap(depth_mm: np.ndarray, max_mm: float = 2500.0) -> np.ndarray:
    """16 位深度 → 伪彩图（0~max_mm 线性映射，0 为无效显示为黑）。"""
    img = np.clip(depth_mm.astype(np.float32) / max_mm, 0.0, 1.0)
    img8 = (img * 255.0).astype(np.uint8)
    return cv2.applyColorMap(img8, cv2.COLORMAP_JET)


# ═══════════════════════════════════════════════════════════════
# 四元数 / 向量工具
# ═══════════════════════════════════════════════════════════════

def _quat_multiply(q1: tuple, q2: tuple) -> tuple:
    """四元数乘法 q1 * q2（先应用 q2 再应用 q1）。"""
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def _quat_conjugate(q: tuple) -> tuple:
    """四元数共轭（单位四元数的逆）。"""
    w, x, y, z = q
    return (w, -x, -y, -z)


def _quat_from_yaw(yaw: float) -> tuple:
    """绕 Z 轴旋转 yaw (rad) 的四元数 (w,x,y,z)。"""
    return (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))


def _quat_angle(q: tuple) -> float:
    """四元数旋转角 (rad)。"""
    w, x, y, z = q
    return 2.0 * math.acos(min(1.0, max(-1.0, abs(w))))


def _quat_to_msg(q: tuple) -> Quaternion:
    return Quaternion(x=q[1], y=q[2], z=q[3], w=q[0])


# ═══════════════════════════════════════════════════════════════
# RobotArmModel — 从 MJCF 零位 FK 计算肩部基座与臂长
# ═══════════════════════════════════════════════════════════════

class RobotArmModel:
    """机器人手臂几何（肩部基座位置 + 肩→TCP 臂长），零位 FK 计算。

    与 teleop_retarget_node 的 MasterArmFK 同思路：零位下 MJCF 中
    shoulder_pitch_{side}_link body 原点即肩部基座，wrist_roll body
    位置 + tcp mesh 偏移即腕部 TCP，臂长 = |TCP − 肩|。
    """

    def __init__(self, xml_path: str):
        self._model = mujoco.MjModel.from_xml_path(xml_path)
        self._data = mujoco.MjData(self._model)

        self.shoulder: dict[str, np.ndarray] = {}
        self.arm_length: dict[str, float] = {}

        # 零位 FK（默认 qpos 全 0 即伸直姿态）
        mujoco.mj_forward(self._model, self._data)

        for side in ("left", "right"):
            s = side[0]
            sb = mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_BODY, f"shoulder_pitch_{s}_link")
            wb = mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_BODY, f"wrist_roll_{s}_link")
            if sb < 0 or wb < 0:
                raise ValueError(f"MJCF 缺少肩/腕 body (side={side})")
            shoulder = self._data.xpos[sb].copy()
            wrist = self._data.xpos[wb].copy()
            self.shoulder[side] = shoulder
            self.arm_length[side] = float(np.linalg.norm(wrist - shoulder))


# ═══════════════════════════════════════════════════════════════
# ArmTrackNode
# ═══════════════════════════════════════════════════════════════

class ArmTrackNode(Node):
    """RGB-D → 人体手臂 → 机器人末端差值（delta_pose_joint）遥操节点。"""

    def __init__(self):
        super().__init__("arm_track_node")

        config = _load_config()
        cam_cfg = config.get("camera", {})

        # ── 相机内参（camera_info 到达前用 YAML 回退）──
        self._fx = float(cam_cfg.get("fx", 0.0))
        self._fy = float(cam_cfg.get("fy", 0.0))
        self._cx = float(cam_cfg.get("cx", 0.0))
        self._cy = float(cam_cfg.get("cy", 0.0))
        self._intr_ready = self._fx > 0

        # ── arm_track 配置 ──
        at = config.get("arm_track", {})
        self._arms_cfg = at.get("arms", {"left": {"enable": True},
                                         "right": {"enable": True}})
        self._axis_map = np.array(at.get("axis_map", [
            [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]),
            dtype=float).reshape(3, 3)
        fixed = at.get("fixed_orientation", [0.0, 0.0, 0.0, 1.0])
        q_fixed = (float(fixed[3]), float(fixed[0]), float(fixed[1]),
                   float(fixed[2]))  # (w,x,y,z)
        norm = math.sqrt(sum(v * v for v in q_fixed))
        self._q_fixed = tuple(v / norm for v in q_fixed) if norm > 0 else (1., 0, 0, 0)
        self._yaw_offset = math.radians(float(at.get("yaw_offset_deg", 0.0)))
        self._alpha = float(at.get("smoothing_alpha", 0.3))
        self._pos_thr = float(at.get("pos_change_threshold", 0.003))
        self._ang_thr = math.radians(float(at.get("ang_change_threshold_deg", 0.5)))
        self._min_send_interval = float(at.get("min_send_interval", 0.1))
        self._min_visibility = float(at.get("min_visibility", 0.5))
        self._min_human_len = float(at.get("min_human_arm_length", 0.15))
        self._max_depth_mm = float(at.get("max_depth_mm", 2500.0))
        self._max_lost_frames = int(at.get("max_lost_frames", 10))

        # ── 可视化（关键点 + 深度叠加，无 GUI 环境降级关闭）──
        self.declare_parameter("display", True)
        self._display = bool(self.get_parameter("display").value)
        self._overlay_alpha = float(at.get("overlay_alpha", 0.35))

        # ── 机器人臂几何（MJCF 零位 FK；YAML 可覆盖）──
        self._robot = RobotArmModel(self._locate_mjcf())
        rt = at.get("robot") or {}
        for side in ("left", "right"):
            s = side[0]
            pos = rt.get(f"shoulder_{s}", None)
            if pos is not None:
                self._robot.shoulder[side] = np.array(pos, dtype=float)
            length = rt.get(f"arm_length_{s}", None)
            if length is not None:
                self._robot.arm_length[side] = float(length)

        # ── mediapipe 姿态估计 ──
        self._pose = mp.solutions.pose.Pose(
            static_image_mode=False,
            model_complexity=1,
            smooth_landmarks=True,
            min_detection_confidence=0.5,
            min_tracking_confidence=0.5,
        )

        # ── TF（查当前末端位姿）──
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._tf_warn_time = 0.0

        # ── 订阅 ──
        self._bridge = CvBridge()
        self._latest_rgb = None
        self._latest_depth = None
        self._lock = threading.Lock()
        self.create_subscription(Image, "/camera/color/image_raw",
                                 self._on_color, 10)
        self.create_subscription(Image, "/camera/depth/image_raw",
                                 self._on_depth, 10)
        self.create_subscription(CameraInfo, "/camera/camera_info",
                                 self._on_camera_info, 10)

        # ── 发布器（差值 → ik_node 现有增量模式）──
        self._pubs: dict[str, rclpy.publisher.Publisher] = {}
        for side, cfg in self._arms_cfg.items():
            if cfg.get("enable", True):
                self._pubs[side] = self.create_publisher(
                    DeltaPoseJoint, f"{side}_arm/delta_pose_joint", 10)

        # ── 目标状态（每臂）──
        self._smoothed_target: dict[str, np.ndarray | None] = {}
        self._smoothed_yaw: dict[str, float | None] = {}
        self._lost_count: dict[str, int] = {}
        self._last_send_time: dict[str, float] = {}

        # ── 可视化：处理线程合成帧，主线程定时器显示 ──
        # OpenCV HighGUI（GTK 后端）在非主线程调用 imshow 会黑屏/尺寸异常，
        # 故合成放处理线程、imshow/waitKey 放主线程（与 orbbec_node 模式一致）
        self._latest_view = None
        if self._display:
            self.create_timer(0.033, self._show_view)

        # ── 处理线程（mediapipe 推理不阻塞 executor）──
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._process_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(
            f"arm_track_node 已就绪 | 订阅 RGB-D → 发布 "
            f"{', '.join(f'{s}_arm/delta_pose_joint' for s in self._pubs)} | "
            f"机器人肩/臂长(左): {np.round(self._robot.shoulder['left'], 3)} / "
            f"{self._robot.arm_length['left']:.3f} m")

    def _locate_mjcf(self) -> str:
        """定位机器人 MJCF：share 目录上溯 4 级到工作空间根（同 teleop_retarget）。"""
        share = get_package_share_directory("cam_teleop")
        ws_root = os.path.abspath(os.path.join(share, "..", "..", "..", ".."))
        path = os.path.join(ws_root, "robot_model", "tianyi2_with_camera.xml")
        if not os.path.exists(path):
            raise FileNotFoundError(f"机器人 MJCF 不存在: {path}")
        self.get_logger().info(f"机器人臂几何模型: {path}")
        return path

    # ── 订阅回调（只存最新帧，处理在独立线程）──

    def _on_color(self, msg: Image):
        try:
            rgb = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return
        with self._lock:
            self._latest_rgb = rgb

    def _on_depth(self, msg: Image):
        try:
            depth = self._bridge.imgmsg_to_cv2(msg, desired_encoding="16UC1")
        except Exception:
            return
        with self._lock:
            self._latest_depth = depth

    def _on_camera_info(self, msg: CameraInfo):
        if not self._intr_ready and msg.k[0] > 0:
            self._fx, self._fy = msg.k[0], msg.k[4]
            self._cx, self._cy = msg.k[2], msg.k[5]
            self._intr_ready = True
            self.get_logger().info(
                f"内参来自 camera_info: fx={self._fx:.2f} fy={self._fy:.2f} "
                f"cx={self._cx:.2f} cy={self._cy:.2f}")

    # ── 处理线程 ──────────────────────────────────────────

    def _process_loop(self):
        """取最新 RGB-D 帧对跑 mediapipe + 深度换算 + 差值发布 + 可视化。"""
        last_log = 0.0
        while not self._stop.is_set():
            with self._lock:
                rgb = self._latest_rgb
                depth = self._latest_depth
            if rgb is None or depth is None or not self._intr_ready:
                self._stop.wait(0.02)
                continue

            # 周期状态日志（每 2s 一条，用于定位输入异常/检测状态）
            now = time.monotonic()
            if now - last_log >= 2.0:
                last_log = now
                nonzero = float(np.count_nonzero(depth) / depth.size)
                self.get_logger().info(
                    f"输入状态: RGB {rgb.shape} 亮度均值 {rgb.mean():.1f} "
                    f"min {rgb.min()} max {rgb.max()} | "
                    f"深度 {depth.shape} 非零 {nonzero * 100:.1f}% "
                    f"范围 {depth.min()}~{depth.max()} mm")

            try:
                results = self._pose.process(cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB))
            except Exception as e:
                self.get_logger().warn(f"mediapipe 处理异常: {e}")
                self._stop.wait(0.05)
                continue

            landmarks = results.pose_landmarks.landmark if results.pose_landmarks else None
            if landmarks is None:
                # 未检测到人体：累计丢失，超过阈值后停止发送
                for side in self._pubs:
                    self._lost_count[side] = self._lost_count.get(side, 0) + 1
            else:
                for side in self._pubs:
                    self._process_side(side, landmarks, depth)

            if self._display:
                with self._lock:
                    self._latest_view = self._draw_overlay(rgb, landmarks, depth)
            self._stop.wait(0.005)

    def _show_view(self) -> None:
        """主线程定时器：显示最新合成帧（HighGUI 需在主线程调用）。"""
        with self._lock:
            view = self._latest_view
        if view is None:
            return
        try:
            cv2.imshow("arm_track | RGB | Depth | RGB+Depth+KP", view)
            cv2.waitKey(1)
        except cv2.error as e:
            self._display = False
            self.get_logger().warn(f"可视化窗口不可用，已关闭: {e}")

    def _draw_overlay(self, rgb: np.ndarray, landmarks, depth: np.ndarray) -> np.ndarray:
        """合成三图并排可视化帧：RGB | 深度伪彩 | RGB+深度叠加+关键点。

        叠加图：深度伪彩半透明叠加 + 检测关键点（肩/腕/食指 + 连线），
        无人体帧只叠加深度。由 _show_view 在 ROS 主线程显示。
        """
        cmap = _depth_colormap(depth, self._max_depth_mm)
        view = rgb.copy()
        h, w = depth.shape

        # 深度半透明叠加（仅有效深度像素）
        if self._overlay_alpha > 0:
            valid = (depth > 0) & (depth <= self._max_depth_mm)
            if valid.any():
                blend = (self._overlay_alpha * cmap.astype(np.float32)
                         + (1 - self._overlay_alpha) * view.astype(np.float32))
                view = np.where(valid[..., None], blend, view).astype(np.uint8)

        # 关键点（左臂绿、右臂红；肩→腕→食指连线）
        if landmarks is not None:
            for side, color in (("left", (0, 255, 0)), ("right", (0, 0, 255))):
                if side not in self._pubs:
                    continue
                pts = []
                for name, idx in (("shoulder", LM_SHOULDER[side]),
                                  ("wrist", LM_WRIST[side]),
                                  ("index", LM_INDEX[side])):
                    lm = landmarks[idx]
                    pts.append((int(lm.x * w), int(lm.y * h)))
                    cv2.circle(view, pts[-1], 5, color, -1)
                cv2.polylines(view, [np.array(pts, dtype=np.int32)],
                              False, color, 2)

        return np.hstack([rgb, cmap, view])

    def _process_side(self, side: str, landmarks, depth: np.ndarray) -> None:
        """单臂：关键点 → 3D → 目标位姿 → 差值 → 节流发布。"""
        h, w = depth.shape
        lms = {}
        for name, idx in (("shoulder", LM_SHOULDER[side]),
                          ("wrist", LM_WRIST[side]),
                          ("index", LM_INDEX[side])):
            lm = landmarks[idx]
            lms[name] = (lm.x, lm.y, lm.visibility)

        # 可见度检查（腕与肩必须可见，指尖要求放宽）
        if (lms["shoulder"][2] < self._min_visibility
                or lms["wrist"][2] < self._min_visibility):
            self._lost_count[side] = self._lost_count.get(side, 0) + 1
            return

        self._lost_count[side] = 0

        # 像素 → 深度（肩部深度无效时回退用腕部深度，尺度误差小）
        def depth_at(lm):
            u = min(w - 1, max(0, int(lm[0] * w)))
            v = min(h - 1, max(0, int(lm[1] * h)))
            return float(depth[v, u])

        z_shoulder = depth_at(lms["shoulder"])
        z_wrist = depth_at(lms["wrist"])
        if z_wrist <= 0 or z_wrist > self._max_depth_mm:
            self._lost_count[side] += 1
            return
        if z_shoulder <= 0 or z_shoulder > self._max_depth_mm:
            z_shoulder = z_wrist

        # 相机系 3D 反投影
        def to_3d(lm, z):
            u = lm[0] * w
            v = lm[1] * h
            return np.array([(u - self._cx) / self._fx * z,
                             (v - self._cy) / self._fy * z,
                             z], dtype=float)

        shoulder_c = to_3d(lms["shoulder"], z_shoulder)
        wrist_c = to_3d(lms["wrist"], z_wrist)
        vec_c = wrist_c - shoulder_c
        human_len = float(np.linalg.norm(vec_c))
        if human_len < self._min_human_len:
            return  # 手臂弯曲过度/手贴近肩，避免臂长比放大噪声

        # 臂长换算：机器人末端绝对位置（base 系）
        scale = self._robot.arm_length[side] / human_len
        robot_end = self._robot.shoulder[side] + self._axis_map @ (vec_c * scale)

        # 朝向：腕→指尖方向 → 机器人 xy 平面方位角（指尖不可见/深度无效时保持上次）
        hand_c = np.zeros(3)
        if lms["index"][2] >= self._min_visibility * 0.8:
            z_index = depth_at(lms["index"])
            if z_index > 0 and z_index <= self._max_depth_mm:
                index_c = to_3d(lms["index"], z_index)
                hand_c = self._axis_map @ (index_c - wrist_c)
        if np.linalg.norm(hand_c) > 1e-6:
            yaw_target = self._yaw_offset + math.atan2(hand_c[1], hand_c[0])
        else:
            yaw_target = self._smoothed_yaw.get(side, self._yaw_offset)

        # 低通平滑（首次直接赋值；yaw 按短弧差平滑）
        if self._smoothed_target.get(side) is None:
            self._smoothed_target[side] = robot_end
            self._smoothed_yaw[side] = yaw_target
        else:
            a = self._alpha
            self._smoothed_target[side] = (
                a * robot_end + (1 - a) * self._smoothed_target[side])
            sy = self._smoothed_yaw[side]
            d = (yaw_target - sy + math.pi) % (2 * math.pi) - math.pi
            self._smoothed_yaw[side] = sy + a * d
        target = self._smoothed_target[side]
        q_target = _quat_multiply(
            _quat_from_yaw(self._smoothed_yaw[side]), self._q_fixed)

        # TF 当前位姿 → 差值
        current = self._current_pose(side)
        if current is None:
            return
        cur_pos, cur_quat = current
        delta_pos = target - cur_pos
        delta_q = _quat_multiply(q_target, _quat_conjugate(cur_quat))

        # 节流：差值趋零（机器人已跟上且目标未变）→ 不发，避免 ik_node 空转；
        # 机器人滞后（IK 失败等）时差值非零，差值闭环自动持续修正
        if np.linalg.norm(delta_pos) < self._pos_thr and \
                _quat_angle(delta_q) < self._ang_thr:
            return
        now = time.monotonic()
        if now - self._last_send_time.get(side, 0.0) < self._min_send_interval:
            return  # 最小发送间隔（ik_node 无在途请求保护，限制 IK 请求频率）

        # 发布（ik_node 现有增量模式：锚点+差值 → IK → FK 校验 → 插值）
        msg = DeltaPoseJoint()
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.header.frame_id = "base"
        msg.pose.pose.position = Point(x=float(delta_pos[0]),
                                       y=float(delta_pos[1]),
                                       z=float(delta_pos[2]))
        msg.pose.pose.orientation = _quat_to_msg(delta_q)
        self._pubs[side].publish(msg)
        self._last_send_time[side] = now

    def _current_pose(self, side: str) -> tuple[np.ndarray, tuple] | None:
        """tf2 查 base→<side>_tcp_link 当前位姿；失败返回 None。"""
        link = f"{side}_tcp_link"
        try:
            t = self._tf_buffer.lookup_transform(
                "base", link, Time(), timeout=Duration(seconds=0.2))
        except Exception as e:
            now = self.get_clock().now().nanoseconds / 1e9
            if now - self._tf_warn_time > 5.0:
                self.get_logger().warn(f"TF 查询失败 ({side}_tcp_link): {e}")
                self._tf_warn_time = now
            return None
        pos = np.array([t.transform.translation.x,
                        t.transform.translation.y,
                        t.transform.translation.z], dtype=float)
        q = t.transform.rotation
        quat = (q.w, q.x, q.y, q.z)
        return pos, quat

    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        try:
            self._pose.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArmTrackNode()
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
