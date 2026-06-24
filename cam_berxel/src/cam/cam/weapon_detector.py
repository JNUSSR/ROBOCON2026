"""
weapon_detector.py — 纯武器检测逻辑类，无 ROS / MAVLink 依赖。
可直接被 py_trees Behaviour 或任意 Python 代码调用。
"""
import os
import numpy as np
from ultralytics import YOLO


class WeaponDetector:
    """武器检测器：接收 CV 图像 + 深度图，返回 3D 坐标列表"""

    def __init__(
        self,
        model_path: str = os.environ.get("WEAPON_MODEL_PATH", "/workspace/models/weapon.engine"),
        fx: float = 640.0,
        fy: float = 640.0,
        cx: float = 320.0,
        cy: float = 200.0,
        conf_threshold: float = 0.1,
        box_depth_ratio: float = 0.6,
    ):
        self.model = YOLO(model_path, task="detect")
        self.fx, self.fy = fx, fy
        self.cx, self.cy = cx, cy
        self.conf_threshold = conf_threshold
        self.box_depth_ratio = box_depth_ratio

    # ---------- 深度中值计算 ----------
    def get_median_depth_in_box(self, depth_img, x1, y1, x2, y2, sample_step=2):
        h, w = depth_img.shape
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(w - 1, x2), min(h - 1, y2)
        roi = depth_img[y1:y2, x1:x2]
        roi_sampled = roi[::sample_step, ::sample_step]
        valid = roi_sampled[(roi_sampled > 0) & (roi_sampled < 10000)]
        return int(np.median(valid)) if len(valid) > 0 else 0

    # ---------- 核心检测 ----------
    def detect(self, cv_img: np.ndarray, depth_img: np.ndarray):
        """
        参数:
            cv_img:     BGR 彩色图像 (H, W, 3)
            depth_img:  深度图 16UC1 (H, W)，单位 mm
        返回:
            found:      bool, 是否检测到武器
            targets:    list[dict], 每项 {"x","y","z","cx","cy","conf"}
            annotated:  np.ndarray, YOLO 绘制后的图像
        """
        results = self.model(cv_img, imgsz=640, conf=self.conf_threshold)
        annotated = results[0].plot()
        boxes = results[0].boxes
        targets = []

        if boxes is None or len(boxes) == 0:
            return False, targets, annotated

        for box in boxes:
            cls_id = int(box.cls[0])
            if cls_id != 0:  # 只取武器类
                continue

            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
            conf = float(box.conf[0])
            cx = (x1 + x2) / 2
            cy = (y1 + y2) / 2
            depth_mm = self.get_median_depth_in_box(
                depth_img, int(x1), int(y1), int(x2), int(y2)
            )
            if depth_mm <= 0:
                continue

            # 3D 坐标计算 + 体心修正
            depth_m = depth_mm / 1000.0
            Z = depth_m
            w = (x2 - x1) * depth_m / self.fx
            Zc = Z + w * self.box_depth_ratio / 2
            Xc = (cx - self.cx) * Zc / self.fx
            Yc = (cy - self.cy) * Zc / self.fy

            targets.append(
                {"x": Xc, "y": Yc, "z": Zc, "cx": cx, "cy": cy, "conf": conf}
            )

        return len(targets) > 0, targets, annotated
