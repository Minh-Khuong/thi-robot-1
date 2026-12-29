"""
Trung Tâm Điều Khiển Robot Thu Hoạch Thông Minh — Giao diện Sáng, Dễ Dùng (OFFLINE 100%).
Quy trình rõ ràng: 1. Chọn chế độ -> 2. Chọn quả -> 3. Kiểm tra thiết bị -> Bấm ▶ BẮT ĐẦU.

3 chế độ hoạt động (chỉ chạy khi bấm BẮT ĐẦU):
  1. MANUAL    : Điều khiển tay 2 bánh BTS7960 (WASD / D-Pad) + 6 servo PCA9685.
  2. SEMI-AUTO : Bạn lái xe; robot tự dừng & gắp khi thấy mã cây T1-T6 + quả đúng loại.
  3. FULL-AUTO : Robot tự chạy tìm cây T1-T6, tự soi quả, gắp vào rổ, đếm sản lượng rồi đi tiếp.

An toàn: Nút đỏ DỪNG KHẨN CẤP (hoặc phím Space) luôn hoạt động — bắn lặp 3 gói UDP + 1 HTTP ngắt sạch 2 motor & 6 servo.
"""
import argparse
import collections
import csv
import json
import math
import os
import re
import secrets
import socket
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import requests
from ultralytics import YOLO


CLASS_COLORS = {
    "xoai": (21, 204, 250),    # Vàng (BGR)
    "bi_ngo": (60, 146, 251),  # Cam (BGR)
    "hong": (94, 63, 244),     # Đỏ-hồng (BGR)
}

MODE_LABEL = {
    "MANUAL": "Điều khiển tay",
    "SEMI-AUTO": "Bán tự động",
    "FULL-AUTO": "Tự động hoàn toàn",
}

TARGET_LABEL = {
    "all": "Tất cả",
    "xoai": "Xoài",
    "bi_ngo": "Bí ngô",
    "hong": "Hồng",
}

REQUIRED = {
    "MANUAL": ["master"],
    "SEMI-AUTO": ["laptop", "cam1", "cam2", "master"],
    "FULL-AUTO": ["laptop", "cam1", "cam2", "master"],
}

BEACON_PORT = 8889
DEFAULT_CMD_PORT = 8888
JPEG_QUALITY = 78

# Giới hạn an toàn cơ khí & HOME chuẩn mới (30/12: CH0=90, CH1=97, CH2=90, CH3=95, CH4=5, CH5=105)
JOINT_LIMITS = [(0, 180), (35, 150), (20, 170), (15, 170), (0, 180), (105, 170)]
HOME_CH1 = 97.0
HOME_CH2 = 90.0
HOME_CH3 = 95.0
HOME_POSE = [90, 97, 90, 95, 5, 105]


def analyze_arm_pose(pose, with_fruit: bool = True) -> dict:
    """Tính tọa độ đầu kẹp (FK), mô-men trọng trường tĩnh (kg·cm) & kiểm tra an toàn cho cả Manual lẫn Full-Auto."""
    p = list(pose) if pose and len(pose) == 6 else list(HOME_POSE)
    l1, l2, l3 = 10.5, 15.0, 16.0  # cm
    m1, m2 = 0.11, 0.13            # kg
    m3 = 0.25 if with_fruit else 0.18
    t1_max, t2_max, t3_max = 20.0, 10.0, 10.0  # kg·cm an toàn @ 5.9V

    th1 = math.radians(HOME_CH1 - p[1])  # CH1 -> 0° nghiêng tới trước (quả)
    th2 = math.radians(p[2] - HOME_CH2)  # CH2 -> 180° nghiêng tới trước (quả)
    th3 = math.radians(HOME_CH3 - p[3])  # CH3 -> 0° chúi tới trước, 170° ngửa ra rổ sau
    phi1 = th1
    phi2 = th1 + th2
    phi3 = th1 + th2 + th3

    x1_end, y1_end = l1 * math.sin(phi1), l1 * math.cos(phi1)
    x2_end, y2_end = x1_end + l2 * math.sin(phi2), y1_end + l2 * math.cos(phi2)
    x_tip, y_tip = x2_end + l3 * math.sin(phi3), y2_end + l3 * math.cos(phi3)

    x1_c = 0.5 * l1 * math.sin(phi1)
    x2_c = x1_end + 0.5 * l2 * math.sin(phi2)
    x3_c = x2_end + 0.5 * l3 * math.sin(phi3)

    tau1 = abs(m1 * x1_c + m2 * x2_c + m3 * x3_c)
    tau2 = abs(m2 * (0.5 * l2 * math.sin(phi2)) + m3 * (l2 * math.sin(phi2) + 0.5 * l3 * math.sin(phi3)))
    tau3 = abs(m3 * (0.5 * l3 * math.sin(phi3)))

    load1_pct = min(150.0, tau1 / t1_max * 100.0)
    load2_pct = min(150.0, tau2 / t2_max * 100.0)
    load3_pct = min(150.0, tau3 / t3_max * 100.0)

    issues = []
    for i, (lo, hi) in enumerate(JOINT_LIMITS):
        if p[i] < lo or p[i] > hi:
            issues.append(f"CH{i} vượt giới hạn an toàn [{lo}°–{hi}°] (đang {p[i]}°).")
    if load1_pct >= 70.0:
        issues.append(f"Quá tải mô-men CH1 25kg ({tau1:.1f} kg·cm · {load1_pct:.0f}%).")
    if load2_pct >= 75.0:
        issues.append(f"Quá tải mô-men CH2 Khuỷu ({tau2:.1f} kg·cm · {load2_pct:.0f}%).")
    if load3_pct >= 70.0:
        issues.append(f"Quá tải mô-men CH3 Cổ tay ({tau3:.1f} kg·cm · {load3_pct:.0f}%).")
    if y_tip < -10.0:
        issues.append(f"Nguy cơ chạm mặt bàn: đầu kẹp quá thấp (Y={y_tip:.1f} cm).")

    return {
        "x_tip": round(x_tip, 1),
        "y_tip": round(y_tip, 1),
        "tau1": round(tau1, 1),
        "tau2": round(tau2, 1),
        "tau3": round(tau3, 1),
        "load1_pct": round(load1_pct, 1),
        "load2_pct": round(load2_pct, 1),
        "load3_pct": round(load3_pct, 1),
        "safe": len(issues) == 0,
        "issues": issues,
    }


# ===================== HIỆU CHUẨN 3D EYE-IN-HAND (3 ẢNH THƯỚC ĐO 29/12) =====================
# Sau khi lật ảnh CAM #1 180° (nhìn thẳng ra phía quả):
#   Hình 1 (ngang): ống kính lệch TRÁI 2.5cm -> tâm kẹp nằm BÊN PHẢI +2.5cm
#   Hình 2 (dọc)  : ống kính CAO hơn 3.5cm   -> tâm kẹp nằm BÊN DƯỚI -3.5cm
#   Hình 3 (sâu)  : ống kính LÙI sau 2.5cm   -> tâm kẹp ở L_cam + 2.5cm (= L3 = 16.0cm)
CAM_OFF_X = -2.5
CAM_OFF_Y = 3.5
CAM_OFF_Z = -2.5
GRIP_BELLY_BIAS_Y = 0.0   # YOLO bbox trên quả tròn đã ôm đúng bụng quả (bỏ bù -0.5cm gây chúi thấp)
GRAVITY_SAG_COMP_Y = 0.8  # Bù độ rơ/xệ trọng lực cơ khí khi vươn dài cánh tay tới trước
FX_NORM = 0.866    # OV2640 QVGA 320x240, HFOV ~60° thực tế: 1 / (2 * tan(30°))
FY_NORM = 1.180    # OV2640 QVGA 320x240, VFOV ~46° thực tế: 1 / (2 * tan(23°))
FOCAL_GEOM = 1.01  # sqrt(FX_NORM * FY_NORM)
# Đường kính quả thật hiệu chuẩn từ 2 video 02:42 (đối chiếu servo MG996R 4.0cm & khoảng hụt +2.5..3cm)
FRUIT_DIAM_CM = {"xoai": 4.8, "hong": 4.5, "bi_ngo": 4.8}
VISION_CALIB_FILE = Path(__file__).resolve().parent / "vision_calib.json"
ARUCO_CSV_FILE = Path(__file__).resolve().parent / "ket_qua_ma.csv"
ARUCO_TREE_CM = 7.5
ARUCO_FRUIT_CM = 1.5
ARUCO_CAM2_F = 0.866
VP_SCAN_TIERS = [(97, 112, 25), (110, 145, 20), (120, 145, 25), (97, 105, 55), (120, 160, 20)]
VP_JAW_WRAP_CM = 0.8      # Đưa quả lọt sâu thêm vào giữa ngàm dây thun thay vì dừng ngay mép vỏ
VP_RETRY_NUDGES = [(0.0, 0.0), (1.5, 0.0), (3.0, 0.0), (2.0, 1.0), (3.5, 0.8), (2.0, -0.8)]
VP_SCAN_CH0_CENTER_FIRST = [90, 70, 50, 110, 130]
VP_SCAN_CH0_SERP = [50, 70, 90, 110, 130]


class _VPStop(Exception):
    """Dừng mềm luồng Auto CAM 1 (giữ lực servo, không gửi STOP/ESTOP)."""


class _VPUnreachable(Exception):
    """Quả hiện tại ngoài tầm với hoặc mất dấu — thử quét quả khác."""


def default_vision_calib() -> dict:
    return {
        "fx_norm": FX_NORM,
        "fy_norm": FY_NORM,
        "diam": dict(FRUIT_DIAM_CM),
        "samples": {},
        "auto_measured": [],
    }


def load_vision_calib() -> dict:
    calib = default_vision_calib()
    try:
        if VISION_CALIB_FILE.exists():
            raw = json.loads(VISION_CALIB_FILE.read_text(encoding="utf-8"))
            if isinstance(raw, dict):
                if "fx_norm" in raw and 0.4 < float(raw["fx_norm"]) < 2.0:
                    calib["fx_norm"] = float(raw["fx_norm"])
                if "fy_norm" in raw and 0.5 < float(raw["fy_norm"]) < 2.5:
                    calib["fy_norm"] = float(raw["fy_norm"])
                if isinstance(raw.get("diam"), dict):
                    for k in FRUIT_DIAM_CM:
                        if k in raw["diam"] and 1.5 < float(raw["diam"][k]) < 15.0:
                            calib["diam"][k] = round(float(raw["diam"][k]), 3)
                if isinstance(raw.get("samples"), dict):
                    calib["samples"] = raw["samples"]
                if isinstance(raw.get("auto_measured"), list):
                    calib["auto_measured"] = [str(k) for k in raw["auto_measured"] if str(k) in FRUIT_DIAM_CM]
    except (OSError, ValueError, TypeError):
        pass
    return calib


def save_vision_calib(data: dict):
    tmp = VISION_CALIB_FILE.with_name(VISION_CALIB_FILE.stem + "_tmp.json")
    try:
        tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(VISION_CALIB_FILE)
    except OSError:
        pass


def fk_arm_points(pose):
    """Động học thuận trong mặt phẳng cánh tay (cm): trả về (khuỷu, cổ_tay, tâm_kẹp, (phi1, phi2, phi3))."""
    p = list(pose) if pose and len(pose) == 6 else list(HOME_POSE)
    l1, l2, l3 = 10.5, 15.0, 16.0
    phi1 = math.radians(HOME_CH1 - p[1])
    phi2 = phi1 + math.radians(p[2] - HOME_CH2)
    phi3 = phi2 + math.radians(HOME_CH3 - p[3])
    k = (l1 * math.sin(phi1), l1 * math.cos(phi1))
    w = (k[0] + l2 * math.sin(phi2), k[1] + l2 * math.cos(phi2))
    tip = (w[0] + l3 * math.sin(phi3), w[1] + l3 * math.cos(phi3))
    return k, w, tip, (phi1, phi2, phi3)


def cam_pose_in_arm(pose):
    """Vị trí ống kính CAM #1 (sau lật 180°) trong mặt phẳng cánh tay: (x_cam, y_cam, phi3)."""
    _, _, tip, (_, _, phi3) = fk_arm_points(pose)
    x_cam = tip[0] + CAM_OFF_Z * math.sin(phi3) - CAM_OFF_Y * math.cos(phi3)
    y_cam = tip[1] + CAM_OFF_Z * math.cos(phi3) + CAM_OFF_Y * math.sin(phi3)
    return x_cam, y_cam, phi3


def arm_to_vehicle(ch0_deg: float, x_arm: float, right_arm: float, y_arm: float) -> np.ndarray:
    """Chuyển tọa độ từ mặt phẳng cánh tay sang hệ xe cố định (+trước, +phải, +cao so với trục vai)."""
    q = math.radians(ch0_deg)
    return np.array([
        x_arm * math.sin(q) - right_arm * math.cos(q),
        x_arm * math.cos(q) + right_arm * math.sin(q),
        y_arm,
    ], dtype=float)


def vehicle_az_r(P):
    """Góc phương vị CH0 (°) và tầm ngang r (cm) của điểm P trong hệ xe."""
    return math.degrees(math.atan2(float(P[0]), float(P[1]))), math.hypot(float(P[0]), float(P[1]))


def fruit_distance_cm(cls_name: str, box_xyxy, w: float, h: float, calib: dict = None):
    """Ước lượng khoảng cách từ ống kính tới tâm quả (cm) và phát hiện chạm/cắt mép ảnh."""
    cal = calib or default_vision_calib()
    x1, y1, x2, y2 = box_xyxy
    clip_x = x1 < 3 or x2 > w - 4
    clip_y = y1 < 3 or y2 > h - 4
    clipped = clip_x or clip_y
    bw = max(1.0, float(x2 - x1))
    bh = max(1.0, float(y2 - y1))
    fx = float(cal["fx_norm"]) * max(1.0, float(w))
    fy = float(cal["fy_norm"]) * max(1.0, float(h))
    diam = float(cal["diam"].get(cls_name, 3.4))
    if clip_x and not clip_y:
        z_plane = fy * diam / bh
    elif clip_y and not clip_x:
        z_plane = fx * diam / bw
    else:
        z_plane = math.sqrt(fx * fy) * diam / math.sqrt(bw * bh)
    z_cm = max(5.0, min(45.0, math.hypot(z_plane, diam * 0.5)))
    return z_cm, clipped


def fruit_pos_vehicle(pose, cls_name: str, box_xyxy, w: float, h: float, calib: dict = None):
    """Tâm bụng quả 3D trong hệ xe (cm), khoảng cách Z từ ống kính (cm), và cờ cắt mép."""
    cal = calib or default_vision_calib()
    z, clipped = fruit_distance_cm(cls_name, box_xyxy, w, h, cal)
    x1, y1, x2, y2 = box_xyxy
    fx = float(cal["fx_norm"]) * max(1.0, float(w))
    fy = float(cal["fy_norm"]) * max(1.0, float(h))
    right_c = ((x1 + x2) * 0.5 - w * 0.5) / fx * z
    up_c = -((y1 + y2) * 0.5 - h * 0.5) / fy * z
    x_cam, y_cam, phi3 = cam_pose_in_arm(pose)
    x_f = x_cam + z * math.sin(phi3) - up_c * math.cos(phi3)
    y_f = y_cam + z * math.cos(phi3) + up_c * math.sin(phi3) + GRIP_BELLY_BIAS_Y
    right_f = CAM_OFF_X + right_c
    return arm_to_vehicle(pose[0], x_f, right_f, y_f), z, clipped


def solve_fruit_diam_2view(obs1, obs2, base_calib: dict):
    """Tìm đường kính quả (cm) khiến 2 góc nhìn khác nhau cùng hội tụ vào 1 điểm 3D duy nhất.
    obs = (pose, cls_name, box_xyxy, w, h). Trả về (best_d, min_err_cm)."""
    pose1, cls1, box1, w1, h1 = obs1
    pose2, cls2, box2, w2, h2 = obs2
    trial_cal = {
        "fx_norm": float(base_calib["fx_norm"]),
        "fy_norm": float(base_calib["fy_norm"]),
        "diam": dict(base_calib["diam"]),
    }
    best_err = 1e9
    best_d = float(trial_cal["diam"].get(cls1, 4.5))
    for d in np.arange(1.8, 9.01, 0.05):
        trial_cal["diam"][cls1] = float(d)
        trial_cal["diam"][cls2] = float(d)
        p1 = fruit_pos_vehicle(pose1, cls1, box1, w1, h1, trial_cal)[0]
        p2 = fruit_pos_vehicle(pose2, cls2, box2, w2, h2, trial_cal)[0]
        err = float(np.linalg.norm(p1 - p2))
        if err < best_err:
            best_err = err
            best_d = float(d)
    return round(best_d, 2), round(best_err, 3)


def verify_same_fruit_view(prev_obs, cur_obs, prev_P, cur_P, cur_pose, cur_clipped: bool):
    """Kiểm tra tại cùng góc nhìn xem box hiện tại có phải quả cũ còn nằm trên cây hay không.
    Ưu tiên IoU 2D > 0.40; nếu bị cắt mép gần ống kính (quả nằm trong kẹp) thì bỏ qua; còn lại xét khoảng cách tia 3D < 4 cm."""
    a = prev_obs[2]
    b = cur_obs[2]
    inter_w = max(0.0, min(float(a[2]), float(b[2])) - max(float(a[0]), float(b[0])))
    inter_h = max(0.0, min(float(a[3]), float(b[3])) - max(float(a[1]), float(b[1])))
    inter = inter_w * inter_h
    area_a = max(1e-6, (float(a[2]) - float(a[0])) * (float(a[3]) - float(a[1])))
    area_b = max(1e-6, (float(b[2]) - float(b[0])) * (float(b[3]) - float(b[1])))
    iou = inter / max(1e-6, area_a + area_b - inter)
    if iou > 0.40:
        return True, f"IoU={iou:.2f}"
    if cur_clipped:
        return False, "clipped_near_jaw"
    x_cam, y_cam, _ = cam_pose_in_arm(cur_pose)
    c_pos = arm_to_vehicle(cur_pose[0], x_cam, CAM_OFF_X, y_cam)
    u = np.asarray(cur_P, dtype=float) - c_pos
    v = np.asarray(prev_P, dtype=float) - c_pos
    u_norm = float(np.linalg.norm(u))
    d_ray = float(np.linalg.norm(np.cross(u, v)) / max(1e-6, u_norm))
    if d_ray < 4.0:
        return True, f"ray={d_ray:.1f}cm"
    return False, f"ray={d_ray:.1f}cm"


def ik_exact_for_phi(ch0_deg: float, x: float, y: float, phi_deg: float, grip_deg: int = 105, max_load_pct: float = 88.0):
    """Giải IK giải tích 3 khâu cho đúng (ch0, x, y, phi). Trả về pose 6 góc an toàn hoặc None."""
    l1, l2, l3 = 10.5, 15.0, 16.0
    c = math.radians(phi_deg)
    xw = x - l3 * math.sin(c)
    yw = y - l3 * math.cos(c)
    k = (xw * xw + yw * yw - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if abs(k) > 1.0:
        return None
    th2 = math.acos(k)
    phi1 = math.atan2(xw, yw) - math.atan2(l2 * math.sin(th2), l1 + l2 * math.cos(th2))
    th3 = c - (phi1 + th2)
    p = [
        int(round(ch0_deg)),
        int(round(HOME_CH1 - math.degrees(phi1))),
        int(round(HOME_CH2 + math.degrees(th2))),
        int(round(HOME_CH3 - math.degrees(th3))),
        5,
        int(grip_deg),
    ]
    if not (15 <= p[0] <= 165):
        return None
    for idx, (lo, hi) in enumerate(JOINT_LIMITS):
        if not (lo <= p[idx] <= hi):
            return None
    kin = analyze_arm_pose(p, with_fruit=True)
    if kin["y_tip"] < -10.0 or kin["load1_pct"] >= max_load_pct or kin["load2_pct"] >= max_load_pct:
        return None
    return p


def plan_grasp_straight(P, depth_bias: float = 0.0, height_bias: float = 0.0, pre_dist: float = 6.0, allow_clamp: bool = True) -> dict:
    """Lập kế hoạch điểm chuẩn bị & điểm gắp thẳng hàng. Nếu xa quá tầm chính xác và allow_clamp=True, ráng vươn tối đa dọc theo tia tới quả!"""
    ch0_raw, r = vehicle_az_r(P)
    ch0 = max(15.0, min(165.0, ch0_raw))
    sag_y = GRAVITY_SAG_COMP_Y * min(1.0, max(0.0, (r - 15.0) / 15.0))
    # Pass 1: nghiệm chính xác tại (r, P[2])
    for pre_d in (pre_dist, 4.0, 2.5):
        best = None
        for phi in range(45, 151, 5):
            c = math.radians(phi)
            grasp_xy = (r + depth_bias * math.sin(c), float(P[2]) + height_bias + sag_y + depth_bias * math.cos(c))
            pre_xy = (grasp_xy[0] - pre_d * math.sin(c), grasp_xy[1] - pre_d * math.cos(c))
            pa = ik_exact_for_phi(ch0, pre_xy[0], pre_xy[1], phi, 105)
            pb = ik_exact_for_phi(ch0, grasp_xy[0], grasp_xy[1], phi, 105)
            if pa and pb:
                kin_b = analyze_arm_pose(pb, with_fruit=True)
                cost = max(kin_b["load1_pct"], kin_b["load2_pct"]) + 0.3 * abs(phi - 90)
                if best is None or cost < best[0]:
                    best = (cost, phi, pre_xy, grasp_xy, pa, pb, kin_b)
        if best is not None:
            _, phi, pre_xy, grasp_xy, pa, pb, kin_b = best
            return {
                "ok": True,
                "clamped": False,
                "reach_gap_cm": 0.0,
                "ch0": ch0,
                "phi": phi,
                "pre_xy": pre_xy,
                "grasp_xy": grasp_xy,
                "pose_pre": pa,
                "pose_grasp": pb,
                "kin": kin_b,
            }

    # Pass 2: RÁNG VỚI TỐI ĐA dọc theo tia tới quả (không bỏ cuộc khi quả ở xa!)
    if allow_clamp:
        r_base = min(39.5, max(15.0, r))
        y_base = max(-8.0, min(35.0, float(P[2])))
        for scale in (1.0, 0.96, 0.92, 0.88, 0.84, 0.80, 0.75, 0.70, 0.65, 0.60):
            r_try = r_base * scale
            y_try = y_base * scale
            sag_try = GRAVITY_SAG_COMP_Y * min(1.0, max(0.0, (r_try - 15.0) / 15.0))
            best = None
            for phi in range(55, 146, 5):
                c = math.radians(phi)
                grasp_xy = (r_try + depth_bias * math.sin(c), y_try + height_bias + sag_try + depth_bias * math.cos(c))
                pb = ik_exact_for_phi(ch0, grasp_xy[0], grasp_xy[1], phi, 105)
                if pb is None:
                    continue
                for pre_d in (pre_dist, 4.0, 2.5, 0.0):
                    if pre_d == 0.0:
                        pre_xy, pa = grasp_xy, pb
                    else:
                        pre_xy = (grasp_xy[0] - pre_d * math.sin(c), grasp_xy[1] - pre_d * math.cos(c))
                        pa = ik_exact_for_phi(ch0, pre_xy[0], pre_xy[1], phi, 105)
                        if pa is None:
                            continue
                    kin_b = analyze_arm_pose(pb, with_fruit=True)
                    cost = max(kin_b["load1_pct"], kin_b["load2_pct"]) + 0.3 * abs(phi - 90)
                    if best is None or cost < best[0]:
                        best = (cost, phi, pre_xy, grasp_xy, pa, pb, kin_b)
                    break
            if best is not None:
                _, phi, pre_xy, grasp_xy, pa, pb, kin_b = best
                return {
                    "ok": True,
                    "clamped": True,
                    "reach_gap_cm": round(max(0.0, r - r_try), 1),
                    "ch0": ch0,
                    "phi": phi,
                    "pre_xy": pre_xy,
                    "grasp_xy": grasp_xy,
                    "pose_pre": pa,
                    "pose_grasp": pb,
                    "kin": kin_b,
                }

    hint = f" (đưa xe lại gần ~{r - 33:.0f}cm)" if r > 35.0 else ""
    return {
        "ok": False,
        "reason": f"Quả ngoài tầm với an toàn (cách đế {r:.1f}cm, cao {float(P[2]):+.1f}cm){hint}",
    }


def plan_forward_step(P, cur_pose, step_frac: float = 0.55):
    """Tiến cánh tay TỚI TRƯỚC hướng về phía quả P (KHÔNG BAO GIỜ kéo lùi lại!)."""
    ch0_raw, r = vehicle_az_r(P)
    ch0_c = max(15.0, min(165.0, ch0_raw))
    _, _, cur_tip, _ = fk_arm_points(cur_pose)
    cur_r, cur_y = float(cur_tip[0]), float(cur_tip[1])
    rem_dist = math.hypot(r - cur_r, float(P[2]) - cur_y)
    if rem_dist < 10.5:
        return None
    step_d = min(rem_dist - 9.0, max(2.0, rem_dist * step_frac))
    if step_d < 1.5:
        return None
    k = step_d / rem_dist
    xt = max(cur_r + 1.5, cur_r + (r - cur_r) * k)
    yt = cur_y + (float(P[2]) - cur_y) * k
    phi_aim = math.degrees(math.atan2(max(1.0, r - xt), float(P[2]) - yt))
    phi_list = [max(45.0, min(145.0, round(phi_aim / 5.0) * 5.0))] + [float(a) for a in range(60, 141, 10)]
    for phi in phi_list:
        p = ik_exact_for_phi(ch0_c, xt, yt, phi, 105)
        if p is not None:
            return p
    return None


def plan_viewpoint(P, cur_pose, ideal_z: float = 11.5, min_x_tip=None):
    """Tìm tư thế đặt ống kính CAM #1 cách quả ~ideal_z cm và nhìn thẳng giữa quả (chặn giật lùi nếu đặt min_x_tip)."""
    az, r = vehicle_az_r(P)
    if r <= abs(CAM_OFF_X) + 1.0:
        return None
    ch0 = az - math.degrees(math.asin(-CAM_OFF_X / r))
    x_eff = math.sqrt(r * r - CAM_OFF_X * CAM_OFF_X)
    best = None
    for z in (ideal_z, ideal_z + 2.0, ideal_z - 1.5, ideal_z - 3.0):
        if z < 8.0:
            continue
        for phi in range(40, 146, 5):
            c = math.radians(phi)
            x_tip = x_eff - (z + CAM_OFF_Z) * math.sin(c) + CAM_OFF_Y * math.cos(c)
            y_tip = float(P[2]) - (z + CAM_OFF_Z) * math.cos(c) - CAM_OFF_Y * math.sin(c)
            p = ik_exact_for_phi(ch0, x_tip, y_tip, phi, 105)
            if p:
                if min_x_tip is not None and float(fk_arm_points(p)[2][0]) < float(min_x_tip):
                    continue
                cost = sum(abs(p[i] - cur_pose[i]) for i in range(4)) + 5.0 * abs(z - ideal_z)
                if best is None or cost < best[0]:
                    best = (cost, p)
    return best[1] if best is not None else None


def gripper_target_uv(dist_cm: float):
    """Tọa độ (u, v) chuẩn hóa trên ảnh đã lật 180° ứng với tâm kẹp (giới hạn trong vùng YOLO còn nhìn trọn quả)."""
    z = max(6.0, float(dist_cm))
    u = min(0.80, max(0.52, 0.50 + FX_NORM * (-CAM_OFF_X) / z))
    v = min(0.78, max(0.52, 0.50 + FY_NORM * CAM_OFF_Y / z))
    return (u, v)


def compute_pregrasp_ibvs_delta(pose, uv_off, z_cm: float, calib: dict = None):
    """Tính vi chỉnh (d_ch0_deg, d_y_cm) tại pose_pre theo tâm ngắm ngàm kẹp động."""
    cal = calib or default_vision_calib()
    z = max(6.0, float(z_cm))
    u_t, v_t = gripper_target_uv(z)
    cx_n = 0.5 + float(uv_off[0])
    cy_n = 0.5 + float(uv_off[1])
    ex = cx_n - u_t
    ey = cy_n - v_t
    fx_n = float(cal["fx_norm"])
    fy_n = float(cal["fy_norm"])
    x_cam, _, _ = cam_pose_in_arm(pose)
    if abs(ex) > 0.05:
        d_ch0 = max(-7.0, min(7.0, -math.degrees(math.atan2(ex / fx_n * z, max(10.0, x_cam + z)))))
    else:
        d_ch0 = 0.0
    if abs(ey) > 0.05:
        d_y = max(-2.2, min(2.2, -ey / fy_n * z * 0.75))
    else:
        d_y = 0.0
    return round(d_ch0, 2), round(d_y, 2)


def estimate_fruit_3d(pose, cls_name: str, cx_n: float, cy_n: float, bw_n: float, bh_n: float) -> dict:
    """Chiếu ngược tâm bbox từ ảnh CAM #1 (đã lật 180°) sang tọa độ 3D (x_f, y_f, target_ch0) trong hệ vai."""
    p = list(pose) if pose and len(pose) == 6 else list(HOME_POSE)
    diam = FRUIT_DIAM_CM.get(cls_name, 3.4)
    area_sqrt = max(0.08, math.sqrt(max(1e-4, bw_n * bh_n)))
    dist_cm = max(6.0, min(40.0, diam * FOCAL_GEOM / area_sqrt))

    # Tọa độ quả trong hệ quang học camera (sau lật 180°: +x phải, +y lên, +z tới trước)
    x_c = (cx_n - 0.50) / FX_NORM * dist_cm
    y_c = -(cy_n - 0.50) / FY_NORM * dist_cm
    z_c = dist_cm

    l1, l2, l_cam, h_cam = 10.5, 15.0, 16.0 + CAM_OFF_Z, CAM_OFF_Y  # l_cam = 13.5, h_cam = 3.5
    th1 = math.radians(HOME_CH1 - p[1])
    th2 = math.radians(p[2] - HOME_CH2)
    th3 = math.radians(HOME_CH3 - p[3])
    phi1 = th1
    phi2 = th1 + th2
    phi3 = th1 + th2 + th3

    # Vị trí ống kính camera trong mặt phẳng vai
    x_cam = l1 * math.sin(phi1) + l2 * math.sin(phi2) + l_cam * math.sin(phi3) - h_cam * math.cos(phi3)
    y_cam = l1 * math.cos(phi1) + l2 * math.cos(phi2) + l_cam * math.cos(phi3) + h_cam * math.sin(phi3)

    # Vị trí tâm quả trong mặt phẳng vai (đã bù lệch 2.5cm sâu, 3.5cm cao & -1.0cm trúng bụng quả thay vì cuống)
    x_f = x_cam + z_c * math.sin(phi3) - y_c * math.cos(phi3)
    y_f = y_cam + z_c * math.cos(phi3) + y_c * math.sin(phi3) + GRIP_BELLY_BIAS_Y

    # Bù lệch ngang 2.5cm để tính góc xoay đế CH0 (0° phải · 90° thẳng cây · 180° trái, đối xứng ±65°)
    lat_err = x_c - (-CAM_OFF_X)  # x_c - 2.5 (>0: quả nằm bên phải ngàm -> giảm CH0)
    d_ch0 = -math.degrees(math.atan2(lat_err, max(12.0, x_f)))
    target_ch0 = max(25, min(155, int(round(p[0] + d_ch0))))
    u_tgt, v_tgt = gripper_target_uv(dist_cm)

    return {
        "dist_cm": round(dist_cm, 1),
        "x_f": round(x_f, 1),
        "y_f": round(y_f, 1),
        "lat_err": round(lat_err, 2),
        "d_ch0": round(d_ch0, 1),
        "target_ch0": target_ch0,
        "u_tgt": round(u_tgt, 3),
        "v_tgt": round(v_tgt, 3),
    }


def _solve_ik_exact(x_f: float, y_f: float, ch0_deg: int, prefer_phi3_deg=None):
    l1, l2, l3 = 10.5, 15.0, 16.0
    if y_f < 8.0:
        phi3_list = [125.0, 135.0, 115.0, 105.0, 140.0, 95.0]
    else:
        phi3_list = [80.0, 75.0, 90.0, 70.0, 100.0, 65.0, 110.0, 55.0, 120.0]
    if prefer_phi3_deg is not None:
        phi3_list = [float(prefer_phi3_deg)] + [a for a in phi3_list if abs(a - float(prefer_phi3_deg)) > 1.0]

    best = None
    best_cost = 1e9
    for phi3_deg in phi3_list:
        phi3 = math.radians(phi3_deg)
        xw = x_f - l3 * math.sin(phi3)
        yw = y_f - l3 * math.cos(phi3)
        r2 = xw * xw + yw * yw
        c2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
        if c2 < -1.0 or c2 > 1.0:
            continue
        th2 = math.acos(c2)  # Khuỷu gập thuận về phía quả (>= 0)
        phi1 = math.atan2(xw, yw) - math.atan2(l2 * math.sin(th2), l1 + l2 * math.cos(th2))
        th3 = phi3 - (phi1 + th2)

        ch1 = int(round(HOME_CH1 - math.degrees(phi1)))
        ch2 = int(round(HOME_CH2 + math.degrees(th2)))
        ch3 = int(round(HOME_CH3 - math.degrees(th3)))
        if not (35 <= ch1 <= 150 and 20 <= ch2 <= 170 and 15 <= ch3 <= 170):
            continue

        pose = [int(ch0_deg), ch1, ch2, ch3, 5, 105]
        kin = analyze_arm_pose(pose, with_fruit=True)
        # Khi vươn gắp nhanh ~1.5s: cho phép tới <85% tải đỉnh & đầu kẹp không chạm đất (Y >= -10cm)
        if kin["load1_pct"] >= 85.0 or kin["load2_pct"] >= 85.0 or kin["y_tip"] < -10.0:
            continue
        cost = kin["load1_pct"] + kin["load2_pct"] + 0.15 * abs(phi3_deg - phi3_list[0])
        if cost < best_cost:
            best_cost = cost
            best = {"ok": True, "pose": pose, "kin": kin, "phi3_deg": phi3_deg, "clamped": False}
    return best


def solve_arm_ik(x_f: float, y_f: float, ch0_deg: int, prefer_phi3_deg=None, allow_clamp: bool = False) -> dict:
    """Động học ngược giải tích 3 khâu (CH1, CH2, CH3). Nếu allow_clamp=True sẽ kéo vào vùng an toàn gần nhất thay vì hủy!"""
    best = _solve_ik_exact(x_f, y_f, ch0_deg, prefer_phi3_deg=prefer_phi3_deg)
    if best is not None:
        return best

    if allow_clamp:
        cx = max(17.0, min(34.5, x_f))
        cy = max(-6.0, min(32.0, y_f))
        for scale in (1.0, 0.94, 0.88, 0.82, 0.76):
            tx, ty = cx * scale, cy * scale
            r = math.hypot(tx, ty)
            if r > 36.5:
                k = 36.5 / r
                tx, ty = tx * k, ty * k
            sol = _solve_ik_exact(tx, ty, ch0_deg, prefer_phi3_deg=prefer_phi3_deg)
            if sol is not None:
                sol["clamped"] = True
                sol["req_xy"] = (round(x_f, 1), round(y_f, 1))
                sol["clamped_xy"] = (round(tx, 1), round(ty, 1))
                return sol

    return {"ok": False, "reason": f"Quả ngoài tầm với an toàn (X={x_f:.1f}cm, Y={y_f:.1f}cm)"}


DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot Thu Hoạch Thông Minh — Trung tâm điều khiển</title>
<style>
  :root{
    --bg:#05080f;
    --panel:rgba(13,20,36,.88);
    --panel-solid:#0d1424;
    --surface:rgba(255,255,255,.035);
    --surface-2:rgba(255,255,255,.06);
    --border:rgba(148,163,184,.14);
    --border-hi:rgba(56,189,248,.42);
    --text:#f1f5f9;
    --muted:#94a3b8;
    --dim:#64748b;
    --blue:#3b82f6;
    --cyan:#38bdf8;
    --emerald:#10b981;
    --emerald-2:#059669;
    --amber:#f59e0b;
    --amber-2:#d97706;
    --red:#ef4444;
    --red-2:#b91c1c;
    --sans:"Segoe UI",system-ui,-apple-system,sans-serif;
    --mono:Consolas,"Cascadia Code",ui-monospace,monospace;
  }
  *{box-sizing:border-box;margin:0;padding:0}
  html,body{min-height:100%}
  body{
    background:
      radial-gradient(1100px 520px at 14% -8%, rgba(37,99,235,.22), transparent 58%),
      radial-gradient(900px 480px at 88% -6%, rgba(16,185,129,.14), transparent 56%),
      radial-gradient(700px 420px at 50% 108%, rgba(56,189,248,.08), transparent 60%),
      var(--bg);
    color:var(--text);
    font-family:var(--sans);
    font-size:13.5px;
    line-height:1.4;
    padding:12px 16px 24px;
  }
  .app{max-width:1640px;margin:0 auto;display:flex;flex-direction:column;gap:12px}

  /* ===== FLOATING COMMAND BAR ===== */
  .cmdbar{
    display:flex;align-items:center;justify-content:space-between;gap:14px;flex-wrap:wrap;
    background:linear-gradient(180deg, rgba(16,25,44,.94), rgba(11,17,31,.94));
    border:1px solid var(--border);
    box-shadow:inset 0 1px 0 rgba(255,255,255,.06), 0 12px 32px rgba(0,0,0,.45);
    border-radius:18px;
    padding:10px 14px;
    min-height:66px;
  }
  .brand{display:flex;align-items:center;gap:12px}
  .logo{
    width:42px;height:42px;border-radius:13px;display:grid;place-items:center;flex-shrink:0;
    background:linear-gradient(135deg,#2563eb,#06b6d4);
    box-shadow:0 0 24px rgba(56,189,248,.35), inset 0 1px 0 rgba(255,255,255,.35);
    color:#fff;
  }
  .brand-title{font-size:15.5px;font-weight:800;letter-spacing:.35px;color:#fff}
  .brand-sub{font-size:11.5px;color:var(--muted);display:flex;align-items:center;gap:6px;margin-top:1px}
  .dot{width:8px;height:8px;border-radius:50%;background:#475569;display:inline-block;flex-shrink:0}
  .dot.ok{background:var(--emerald);box-shadow:0 0 10px rgba(16,185,129,.85)}
  .dot.warn{background:var(--amber);box-shadow:0 0 10px rgba(245,158,11,.85)}
  .dot.err{background:var(--red);box-shadow:0 0 10px rgba(239,68,68,.95)}
  .dot.cyan{background:var(--cyan);box-shadow:0 0 10px rgba(56,189,248,.85)}

  /* Segmented Mode Tabs */
  .mode-tabs{
    display:inline-flex;align-items:center;gap:4px;
    background:rgba(4,7,14,.8);border:1px solid var(--border);
    padding:4px;border-radius:13px;
  }
  .mode-tab{
    border:none;background:transparent;color:var(--muted);
    font-family:var(--sans);font-size:13px;font-weight:700;
    padding:9px 15px;border-radius:10px;cursor:pointer;
    display:inline-flex;align-items:center;gap:7px;transition:.16s;white-space:nowrap;
  }
  .mode-tab:hover:not(.locked){color:#e2e8f0;background:rgba(255,255,255,.04)}
  .mode-tab.selected{
    background:linear-gradient(135deg,#2563eb,#0ea5e9);
    color:#fff;
    box-shadow:0 4px 16px rgba(37,99,235,.4), inset 0 1px 0 rgba(255,255,255,.25);
  }
  .mode-tab.selected[data-mode="FULL-AUTO"]{
    background:linear-gradient(135deg,#059669,#10b981);
    box-shadow:0 4px 16px rgba(16,185,129,.38), inset 0 1px 0 rgba(255,255,255,.25);
  }
  .mode-tab.locked{opacity:.52;cursor:not-allowed;pointer-events:none}

  .cmd-right{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
  .chip{
    display:inline-flex;align-items:center;gap:7px;
    padding:8px 12px;border-radius:11px;
    background:rgba(4,7,14,.75);border:1px solid var(--border);
    font-size:12.5px;font-weight:700;color:var(--text);white-space:nowrap;
  }
  .chip.ok{border-color:rgba(16,185,129,.45);color:#6ee7b7}
  .chip.warn{border-color:rgba(245,158,11,.45);color:#fcd34d}
  #timer{
    font-family:var(--mono);font-size:17px;font-weight:800;letter-spacing:.8px;
    padding:7px 13px;border-radius:11px;
    background:rgba(4,7,14,.8);border:1px solid var(--border);color:#f8fafc;
  }
  #btnEstop{
    background:linear-gradient(180deg,#ef4444,#b91c1c);
    color:#fff;border:1.5px solid rgba(254,202,202,.7);
    border-radius:12px;min-height:44px;padding:0 18px;
    font-size:13.5px;font-weight:800;letter-spacing:.45px;
    cursor:pointer;display:inline-flex;align-items:center;gap:8px;
    box-shadow:0 0 24px rgba(239,68,68,.42), inset 0 1px 0 rgba(255,255,255,.25);
    transition:transform .08s, box-shadow .16s;
  }
  #btnEstop:hover{box-shadow:0 0 34px rgba(239,68,68,.75);transform:translateY(-1px)}
  #btnEstop:active{transform:scale(.96)}
  #btnEstop kbd{
    font-family:var(--mono);font-size:10px;font-weight:700;
    background:rgba(0,0,0,.32);border:1px solid rgba(255,255,255,.28);
    padding:2px 6px;border-radius:5px;color:#fee2e2;
  }

  /* ===== STATUS STRIP ===== */
  .status-strip{
    display:flex;align-items:center;justify-content:space-between;gap:14px;flex-wrap:wrap;
    border-radius:14px;padding:11px 16px;
    background:var(--panel);border:1px solid var(--border);
    box-shadow:inset 0 1px 0 rgba(255,255,255,.04);
    transition:background .2s, border-color .2s;
  }
  .status-strip.run{
    background:linear-gradient(90deg, rgba(16,185,129,.16), rgba(13,20,36,.92));
    border-color:rgba(16,185,129,.5);
  }
  .status-strip.ok{
    background:linear-gradient(90deg, rgba(16,185,129,.22), rgba(13,20,36,.92));
    border-color:rgba(16,185,129,.65);
  }
  .status-strip.warn{
    background:linear-gradient(90deg, rgba(245,158,11,.15), rgba(13,20,36,.92));
    border-color:rgba(245,158,11,.48);
  }
  .status-strip.err{
    background:linear-gradient(90deg, rgba(239,68,68,.26), rgba(127,29,29,.24));
    border-color:#ef4444;
    animation:estopPulse 1.05s infinite;
  }
  @keyframes estopPulse{0%,100%{box-shadow:0 0 0 rgba(239,68,68,0)}50%{box-shadow:0 0 24px rgba(239,68,68,.5)}}
  .st-left{display:flex;align-items:center;gap:12px;min-width:0}
  #statusText{font-size:17px;font-weight:800;color:#fff;letter-spacing:.15px}
  #statusSub{font-size:12.5px;color:#cbd5e1;margin-top:1px}
  .status-strip.err #statusText{color:#fecaca}
  .status-strip.warn #statusText{color:#fde68a}
  .status-strip.run #statusText,.status-strip.ok #statusText{color:#a7f3d0}
  #lockNote{
    display:none;font-size:12px;font-weight:700;color:#fde68a;
    background:rgba(245,158,11,.14);border:1px solid rgba(245,158,11,.35);
    padding:4px 10px;border-radius:999px;
  }
  #lockNote.show{display:inline-flex;align-items:center;gap:6px}

  /* ===== SERVO THERMAL & JAM ALERT BANNER ===== */
  #servoAlertBanner{
    display:none;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap;
    border-radius:13px;padding:10px 15px;font-size:13px;font-weight:700;
    background:rgba(245,158,11,.14);border:1px solid rgba(245,158,11,.55);color:#fde68a;
  }
  #servoAlertBanner.show{display:flex}
  #servoAlertBanner.crit{
    background:linear-gradient(90deg, rgba(239,68,68,.26), rgba(127,29,29,.24));
    border-color:#ef4444;color:#fecaca;
    animation:estopPulse 1.05s infinite;
  }
  .sa-actions{display:flex;align-items:center;gap:8px;flex-wrap:wrap}

  /* ===== SERVO 25KG HEALTH BOX ===== */
  .sh-box{
    background:rgba(4,7,14,.62);border:1px solid var(--border);border-radius:12px;
    padding:9px 12px;margin-bottom:10px;display:flex;flex-direction:column;gap:7px;
  }
  .sh-box.warn{border-color:rgba(245,158,11,.55);background:rgba(245,158,11,.08)}
  .sh-box.crit{border-color:rgba(239,68,68,.75);background:rgba(239,68,68,.12)}
  .sh-top{display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap}
  .sh-stats{display:flex;align-items:center;gap:12px;flex-wrap:wrap;font-size:11.5px;color:#cbd5e1}
  .sh-stats b{font-family:var(--mono);color:#fff;font-size:12px}
  .sh-heat-row{display:flex;align-items:center;gap:9px;font-size:11.5px;color:var(--muted)}
  .sh-bar{flex:1;height:8px;background:rgba(255,255,255,.08);border-radius:99px;overflow:hidden}
  .sh-fill{height:100%;width:0%;border-radius:99px;background:var(--emerald);transition:width .25s,background .25s}
  #shHeatPct{font-family:var(--mono);font-weight:800;color:#fff;width:36px;text-align:right}
  #shAlertText{font-size:11.5px;font-weight:700;color:#6ee7b7}
  .sh-box.warn #shAlertText{color:#fde68a}
  .sh-box.crit #shAlertText{color:#fca5a5}

  /* ===== MAIN FLIGHT DECK GRID ===== */
  .deck{display:grid;grid-template-columns:minmax(0,1fr) 334px;gap:12px;align-items:start}
  .stage{display:flex;flex-direction:column;gap:10px;min-width:0}
  .dock{display:flex;flex-direction:column;gap:10px;position:sticky;top:12px}

  .card{
    background:var(--panel);
    border:1px solid var(--border);
    border-radius:18px;
    box-shadow:inset 0 1px 0 rgba(255,255,255,.045), 0 10px 28px rgba(0,0,0,.35);
    padding:12px 14px;
  }
  .card-label{
    display:flex;align-items:center;justify-content:space-between;gap:8px;
    font-size:11.5px;font-weight:800;text-transform:uppercase;letter-spacing:.7px;
    color:var(--muted);margin-bottom:10px;
  }

  /* ===== BUTTONS ===== */
  .btn{
    min-height:40px;padding:0 13px;border-radius:11px;
    background:rgba(255,255,255,.055);border:1px solid var(--border);
    color:#e2e8f0;font-family:var(--sans);font-size:13px;font-weight:700;
    cursor:pointer;display:inline-flex;align-items:center;justify-content:center;gap:6px;
    transition:.13s;user-select:none;
  }
  .btn:hover:not(:disabled){background:rgba(255,255,255,.1);border-color:rgba(148,163,184,.3)}
  .btn:active:not(:disabled),.btn.active{transform:scale(.96);background:#2563eb;border-color:#60a5fa;color:#fff}
  .btn:disabled{opacity:.42;cursor:not-allowed}
  .btn.primary{background:linear-gradient(135deg,#2563eb,#0ea5e9);border-color:rgba(125,211,252,.5);color:#fff}
  .btn.primary:hover:not(:disabled){filter:brightness(1.08)}
  .btn.emerald{background:linear-gradient(135deg,#059669,#10b981);border-color:rgba(110,231,183,.5);color:#fff}
  .btn.amber{background:rgba(245,158,11,.18);border-color:rgba(245,158,11,.55);color:#fde68a}
  .btn.danger{background:rgba(239,68,68,.15);border-color:rgba(239,68,68,.5);color:#fca5a5}
  .btn.danger:hover:not(:disabled){background:rgba(239,68,68,.28)}
  .btn.sm{min-height:30px;padding:0 10px;font-size:11.5px;border-radius:8px}
  .btn-ghost{
    background:none;border:none;color:var(--muted);font-size:12.5px;font-weight:600;
    cursor:pointer;padding:6px 4px;width:100%;border-radius:9px;transition:.13s;
  }
  .btn-ghost:hover:not(:disabled){color:#f8fafc;background:rgba(255,255,255,.05)}
  .btn-ghost:disabled{opacity:.4;cursor:not-allowed}

  /* ===== THEATER DUAL CAMERAS ===== */
  .cams{display:grid;grid-template-columns:1fr 1fr;gap:12px}
  .cam{
    position:relative;border-radius:18px;overflow:hidden;
    background:#03060c;border:1px solid var(--border);
    box-shadow:0 12px 32px rgba(0,0,0,.48);
    aspect-ratio:4/3;display:grid;place-items:center;
  }
  .cam img{width:100%;height:100%;object-fit:contain;display:block}
  .cam-top{
    position:absolute;top:10px;left:10px;right:10px;
    display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;
    pointer-events:none;
  }
  .cam-top > *{pointer-events:auto}
  .hud-glass{
    display:inline-flex;align-items:center;gap:7px;
    background:rgba(5,9,18,.72);backdrop-filter:blur(10px);
    border:1px solid rgba(255,255,255,.14);
    border-radius:10px;padding:5px 10px;
    font-size:12px;font-weight:700;color:#f1f5f9;
  }
  .hud-glass.mono{font-family:var(--mono);font-size:11.5px;color:#7dd3fc}
  .hud-glass.green{border-color:rgba(16,185,129,.45);color:#6ee7b7}
  .cam-actions{display:flex;align-items:center;gap:6px}
  .hud-btn{
    background:rgba(5,9,18,.76);backdrop-filter:blur(10px);
    border:1px solid rgba(255,255,255,.18);color:#e2e8f0;
    border-radius:9px;padding:5px 9px;font-size:11.5px;font-weight:700;cursor:pointer;transition:.13s;
  }
  .hud-btn:hover{background:rgba(30,41,59,.92);border-color:var(--cyan)}
  .hud-btn.on{background:rgba(245,158,11,.28);border-color:#f59e0b;color:#fde68a}
  .cam-bot{
    position:absolute;bottom:10px;left:10px;right:10px;
    display:flex;align-items:center;justify-content:space-between;pointer-events:none;
  }

  /* ===== MISSION STRIP ===== */
  .mission-card{display:flex;flex-direction:column;gap:12px}
  .stepper{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}
  .step-pill{
    display:flex;align-items:center;gap:9px;padding:8px 11px;border-radius:12px;
    background:var(--surface);border:1px solid var(--border);color:var(--dim);
    font-size:12.5px;font-weight:700;transition:.18s;
  }
  .step-idx{
    width:24px;height:24px;border-radius:50%;display:grid;place-items:center;flex-shrink:0;
    background:rgba(255,255,255,.07);font-family:var(--mono);font-size:11.5px;font-weight:800;
  }
  .step-pill.now{
    background:rgba(56,189,248,.14);border-color:rgba(56,189,248,.55);color:#e0f2fe;
    box-shadow:0 0 18px rgba(56,189,248,.18);
  }
  .step-pill.now .step-idx{background:var(--cyan);color:#04101d}
  .step-pill.done{background:rgba(16,185,129,.12);border-color:rgba(16,185,129,.4);color:#a7f3d0}
  .step-pill.done .step-idx{background:var(--emerald);color:#042419}
  #manualNote{display:none;font-size:12.5px;color:var(--muted);font-style:italic;padding:2px 2px}

  .mission-bottom{display:grid;grid-template-columns:1.25fr 1fr;gap:12px;align-items:center}
  .trees{display:grid;grid-template-columns:repeat(6,1fr);gap:7px}
  .tree{
    height:50px;border-radius:12px;border:1px solid var(--border);background:var(--surface);
    color:var(--muted);font-family:var(--mono);font-size:14px;font-weight:800;
    display:flex;flex-direction:column;align-items:center;justify-content:center;
    cursor:pointer;transition:.15s;
  }
  .tree small{font-family:var(--sans);font-size:9.5px;font-weight:700;letter-spacing:.2px;margin-top:1px}
  .tree:hover:not(.locked){border-color:var(--cyan);color:#fff}
  .tree.locked{cursor:default}
  .tree.seen{background:rgba(56,189,248,.16);border-color:var(--cyan);color:#bae6fd;box-shadow:0 0 14px rgba(56,189,248,.2)}
  .tree.pick{background:rgba(245,158,11,.2);border-color:var(--amber);color:#fde68a;box-shadow:0 0 14px rgba(245,158,11,.25)}
  .tree.done{background:rgba(16,185,129,.16);border-color:var(--emerald);color:#6ee7b7}

  .kpis{display:grid;grid-template-columns:repeat(4,1fr);gap:7px}
  .kpi{
    background:rgba(4,7,14,.62);border:1px solid var(--border);border-radius:12px;
    padding:7px 8px;text-align:center;
  }
  .kpi-lbl{font-size:10.5px;font-weight:800;text-transform:uppercase;letter-spacing:.4px}
  .kpi-val{font-size:21px;font-weight:800;font-family:var(--mono);color:#fff;line-height:1.2}

  /* ===== CONTROL CONSOLE ===== */
  .ctrl-card{position:relative;overflow:hidden}
  .ctrl-overlay{
    display:none;position:absolute;inset:0;z-index:6;
    background:rgba(5,8,15,.68);backdrop-filter:blur(4px);
    align-items:center;justify-content:center;padding:16px;text-align:center;
  }
  .ctrl-overlay span{
    background:rgba(15,23,42,.95);border:1px solid rgba(56,189,248,.42);
    color:#e0f2fe;padding:12px 22px;border-radius:13px;font-size:14.5px;font-weight:800;
    box-shadow:0 10px 30px rgba(0,0,0,.55);
  }
  .ctrl-card.inactive .ctrl-overlay{display:flex}
  .ctrl-card.inactive .ctrl-body{pointer-events:none;opacity:.4}

  .semi-note{
    display:none;background:rgba(56,189,248,.12);border:1px solid rgba(56,189,248,.38);
    color:#bae6fd;border-radius:11px;padding:8px 12px;font-size:13px;font-weight:600;margin-bottom:12px;
  }
  .ctrl-split{display:grid;grid-template-columns:minmax(270px,0.74fr) minmax(0,1.46fr);gap:14px;align-items:start}
  .drive-wrap{display:flex;align-items:center;gap:12px;flex-wrap:wrap}
  .dpad{display:grid;grid-template-columns:repeat(3,52px);gap:6px;flex-shrink:0}
  .dpad .btn{
    height:52px;padding:0;border-radius:12px;flex-direction:column;gap:1px;font-size:14px;
    background:rgba(255,255,255,.06);
  }
  .dpad .btn small{font-size:10px;color:#cbd5e1;font-weight:700}
  .dpad .btn.stop-k{background:rgba(239,68,68,.16);border-color:rgba(239,68,68,.5);color:#fecaca}
  .drive-meta{flex:1;min-width:170px;display:flex;flex-direction:column;gap:9px}

  .motors{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  .mbox{background:rgba(4,7,14,.65);border:1px solid var(--border);border-radius:11px;padding:8px 10px}
  .mbox-h{display:flex;justify-content:space-between;font-size:11px;color:var(--muted);font-weight:700}
  .mbox-v{font-family:var(--mono);font-size:17px;font-weight:800;color:#fff;margin:2px 0 5px}
  .bi-bar{height:8px;background:rgba(255,255,255,.08);border-radius:99px;position:relative;overflow:hidden}
  .bi-mid{position:absolute;left:50%;top:0;bottom:0;width:2px;background:rgba(148,163,184,.55);z-index:2}
  .bi-fill{position:absolute;top:0;bottom:0;border-radius:99px;transition:left .1s,width .1s}

  .srow{display:flex;align-items:center;gap:10px;font-size:12.5px;color:var(--muted)}
  .srow b{font-family:var(--mono);color:#fff;width:34px;text-align:right}
  input[type=range]{flex:1;accent-color:var(--cyan);cursor:pointer;height:5px}

  .arm-grid{display:grid;grid-template-columns:repeat(2,1fr);gap:8px;margin-bottom:10px}
  .arm-grid .btn{min-height:44px;font-size:13px}
  .arm-grid .span2{grid-column:span 2}

  details.adv{
    background:rgba(4,7,14,.55);border:1px solid var(--border);
    border-radius:12px;padding:9px 12px;overflow-x:auto;
  }
  .kin-note{
    font-size:11px;color:#94a3b8;background:rgba(56,189,248,.07);
    border:1px solid rgba(56,189,248,.2);border-radius:8px;padding:5px 9px;margin:8px 0 6px;line-height:1.45;
  }
  details.adv summary{cursor:pointer;font-size:12.5px;font-weight:700;color:#cbd5e1;user-select:none}
  .servo-quick{display:flex;flex-wrap:wrap;gap:6px;margin:10px 0 9px}
  .servo-head{
    display:grid;grid-template-columns:156px 52px 1fr 158px 72px;gap:6px;
    font-size:10px;font-weight:800;text-transform:uppercase;letter-spacing:.4px;color:var(--dim);
    padding:0 4px 5px;border-bottom:1px solid var(--border);margin-bottom:6px;
  }
  .servo-list{display:flex;flex-direction:column;gap:6px}
  .servo{
    display:grid;grid-template-columns:156px 52px 1fr 158px 72px;align-items:center;gap:6px;
    padding:5px 4px;border-radius:9px;border:1px solid transparent;transition:.14s;
  }
  .servo.dirty{background:rgba(56,189,248,.07);border-color:rgba(56,189,248,.3)}
  .servo label{font-size:11.5px;font-weight:700;color:#e2e8f0;display:flex;flex-direction:column;line-height:1.25}
  .servo label small{font-size:9.5px;font-weight:600;color:#64748b;white-space:normal}
  .servo-cur{
    font-family:var(--mono);font-size:11.5px;font-weight:800;text-align:center;
    padding:3px 4px;border-radius:6px;background:rgba(255,255,255,.06);color:#94a3b8;
  }
  .servo-ctrls{display:flex;align-items:center;gap:3px}
  .servo-step{
    height:27px;min-width:25px;padding:0 4px;border-radius:6px;border:1px solid var(--border);
    background:rgba(255,255,255,.06);color:#e2e8f0;font-family:var(--mono);
    font-size:10.5px;font-weight:800;cursor:pointer;transition:.12s;
  }
  .servo-step:hover:not(:disabled){background:rgba(56,189,248,.18);border-color:var(--cyan);color:#fff}
  .servo-step:active:not(:disabled){transform:scale(.94)}
  .servo-step:disabled{opacity:.3;cursor:not-allowed}
  .servo-num{
    height:27px;width:48px;border-radius:6px;border:1px solid var(--border);
    background:#050a14;color:#e2e8f0;font-family:var(--mono);font-size:12px;
    font-weight:800;text-align:center;outline:none;
  }
  .servo.dirty .servo-num{border-color:var(--cyan);color:var(--cyan)}
  .servo-num:focus{border-color:var(--cyan);box-shadow:0 0 0 2px rgba(56,189,248,.22)}
  .servo-num:disabled{opacity:.45;color:var(--muted)}
  .servo-go{
    height:28px;border-radius:7px;border:1px solid rgba(16,185,129,.45);
    background:rgba(16,185,129,.16);color:#6ee7b7;font-family:var(--sans);
    font-size:11.5px;font-weight:800;cursor:pointer;transition:.12s;white-space:nowrap;
  }
  .servo-go:hover:not(:disabled){background:linear-gradient(135deg,#059669,#10b981);color:#fff}
  .servo-go:active:not(:disabled){transform:scale(.95)}
  .servo-go.ready{
    background:linear-gradient(135deg,#0284c7,#0ea5e9);border-color:#7dd3fc;color:#fff;
    box-shadow:0 0 12px rgba(56,189,248,.35);
  }
  .servo-go:disabled{opacity:.3;cursor:not-allowed;background:rgba(255,255,255,.04);border-color:var(--border);color:var(--muted)}
  .servo-foot{display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;margin-top:9px;padding-top:8px;border-top:1px solid var(--border)}
  .vp-box{
    background:rgba(4,7,14,.62);border:1px solid rgba(245,158,11,.28);
    border-radius:12px;padding:9px 11px;margin-bottom:10px;display:flex;flex-direction:column;gap:7px;
  }
  .vp-head{display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;font-size:11.5px;font-weight:800;color:#fde68a}
  .vp-info{font-family:var(--mono);font-size:11px;color:#cbd5e1;min-height:15px}
  .vp-grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:7px}
  .vp-item{display:flex;flex-direction:column;gap:3px;font-size:11px;color:var(--muted)}
  .vp-item span{display:flex;justify-content:space-between;gap:4px}
  .vp-item b{font-family:var(--mono);color:#f8fafc}
  .vp-calib{display:flex;align-items:center;gap:6px;flex-wrap:wrap;padding-top:6px;border-top:1px solid var(--border);font-size:11px;color:var(--muted)}
  .vp-num{
    height:26px;width:52px;border-radius:6px;border:1px solid var(--border);
    background:#050a14;color:#e2e8f0;font-family:var(--mono);font-size:11.5px;font-weight:700;text-align:center;
  }
  @media(max-width:1380px){
    .ctrl-split{grid-template-columns:1fr}
  }

  .auto-box{display:flex;flex-direction:column;gap:12px}
  .auto-stats{
    display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap;
    background:rgba(4,7,14,.62);border:1px solid var(--border);border-radius:12px;padding:10px 14px;
  }
  .hint{font-size:11.5px;color:var(--muted)}

  /* ===== RIGHT ACTION DOCK ===== */
  .launch-card{
    background:linear-gradient(180deg, rgba(16,28,48,.95), rgba(10,17,31,.95));
    border:1px solid rgba(56,189,248,.22);
  }
  #btnStart{
    width:100%;height:68px;border-radius:14px;border:none;
    font-family:var(--sans);font-size:19px;font-weight:800;letter-spacing:.5px;
    cursor:pointer;display:flex;align-items:center;justify-content:center;gap:10px;
    transition:transform .08s, box-shadow .18s, filter .15s;
  }
  #btnStart.st-go{
    background:linear-gradient(135deg,#10b981,#059669);color:#fff;
    box-shadow:0 8px 28px rgba(16,185,129,.42), inset 0 1px 0 rgba(255,255,255,.32);
  }
  #btnStart.st-go:hover{filter:brightness(1.07);box-shadow:0 10px 34px rgba(16,185,129,.58)}
  #btnStart.st-stop{
    background:linear-gradient(135deg,#f59e0b,#d97706);color:#0b0f17;
    box-shadow:0 8px 28px rgba(245,158,11,.38), inset 0 1px 0 rgba(255,255,255,.35);
  }
  #btnStart.st-stop:hover{filter:brightness(1.06)}
  #btnStart.st-test{
    background:linear-gradient(135deg,#d97706,#b45309);color:#fff;
    box-shadow:0 8px 26px rgba(217,119,6,.36), inset 0 1px 0 rgba(255,255,255,.25);
  }
  #btnStart.st-dis{
    background:rgba(148,163,184,.15);color:#64748b;cursor:not-allowed;
    border:1px solid var(--border);
  }
  #btnStart:active:not(:disabled){transform:scale(.97)}
  #missingText{font-size:12px;font-weight:700;color:#fca5a5;margin-top:9px;min-height:16px;line-height:1.4}

  /* Modern toggle switch */
  .switch-row{
    display:flex;align-items:center;justify-content:space-between;gap:10px;
    margin-top:10px;padding-top:10px;border-top:1px solid var(--border);
    cursor:pointer;font-size:12.5px;color:#cbd5e1;font-weight:600;
  }
  .switch{position:relative;width:40px;height:22px;flex-shrink:0}
  .switch input{opacity:0;width:0;height:0}
  .slider{
    position:absolute;inset:0;background:rgba(255,255,255,.14);border-radius:999px;transition:.2s;
  }
  .slider::before{
    content:"";position:absolute;width:16px;height:16px;left:3px;top:3px;
    background:#fff;border-radius:50%;transition:.2s;
  }
  .switch input:checked + .slider{background:var(--amber)}
  .switch input:checked + .slider::before{transform:translateX(18px)}

  /* Fruit Selector Grid */
  .fruit-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  .fruit-tile{
    min-height:46px;border-radius:12px;border:1px solid var(--border);
    background:var(--surface);color:#e2e8f0;
    font-family:var(--sans);font-size:13.5px;font-weight:700;cursor:pointer;
    display:flex;align-items:center;justify-content:center;gap:8px;transition:.14s;
  }
  .fruit-tile:hover{background:var(--surface-2);border-color:rgba(148,163,184,.3)}
  .fruit-tile.selected{
    background:rgba(56,189,248,.16);border-color:var(--cyan);color:#fff;
    box-shadow:0 0 18px rgba(56,189,248,.2);
  }
  .fdot{width:10px;height:10px;border-radius:50%;flex-shrink:0}

  /* Device Health List */
  .dev-list{display:flex;flex-direction:column;gap:5px}
  .dev-row{
    display:flex;align-items:center;justify-content:space-between;gap:8px;
    padding:6px 9px;border-radius:10px;
    background:rgba(4,7,14,.55);border:1px solid var(--border);
  }
  .dev-left{display:flex;align-items:center;gap:9px;min-width:0}
  .dev-name{font-size:12.5px;font-weight:700;color:#e2e8f0;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
  .dev-sub{font-size:11px;color:var(--muted);font-family:var(--mono);white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
  .badge{
    font-size:10.5px;font-weight:800;padding:3px 8px;border-radius:999px;white-space:nowrap;flex-shrink:0;
  }
  .badge.ok{background:rgba(16,185,129,.16);color:#6ee7b7;border:1px solid rgba(16,185,129,.35)}
  .badge.miss{background:rgba(239,68,68,.16);color:#fca5a5;border:1px solid rgba(239,68,68,.35)}
  .badge.opt{background:rgba(148,163,184,.12);color:#94a3b8;border:1px solid rgba(148,163,184,.2)}

  /* ===== LOG DRAWER ===== */
  details#logDrawer{
    background:var(--panel);border:1px solid var(--border);border-radius:15px;padding:11px 16px;
  }
  details#logDrawer summary{
    cursor:pointer;list-style:none;display:flex;align-items:center;justify-content:space-between;gap:12px;
    font-size:12.5px;font-weight:800;color:#cbd5e1;user-select:none;
  }
  details#logDrawer summary::-webkit-details-marker{display:none}
  #logLast{
    font-family:var(--mono);font-size:11.5px;font-weight:600;color:var(--muted);
    white-space:nowrap;overflow:hidden;text-overflow:ellipsis;max-width:72%;
  }
  .log-tools{display:flex;justify-content:flex-end;margin:10px 0 7px}
  .log-box{
    height:200px;overflow-y:auto;background:#04070e;border:1px solid var(--border);
    border-radius:11px;padding:9px 12px;font-family:var(--mono);font-size:11.5px;line-height:1.58;
  }
  .l-ts{color:#475569}.l-ok{color:#34d399}.l-warn{color:#fbbf24}.l-err{color:#f87171}.l-tx{color:#38bdf8}.l-info{color:#cbd5e1}

  @media(max-width:1200px){
    .deck{grid-template-columns:1fr}
    .dock{position:static}
  }
  @media(max-width:900px){
    .cams,.mission-bottom,.ctrl-split,.stepper{grid-template-columns:1fr}
  }
</style>
</head>
<body>
<div class="app">

  <!-- ===== TOP COMMAND BAR ===== -->
  <header class="cmdbar">
    <div class="brand">
      <div class="logo">
        <svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round">
          <rect x="4" y="4" width="16" height="16" rx="4"/><circle cx="9.2" cy="10.5" r="1.3" fill="currentColor"/><circle cx="14.8" cy="10.5" r="1.3" fill="currentColor"/><path d="M8.5 15h7"/>
        </svg>
      </div>
      <div>
        <div class="brand-title">ROBOT THU HOẠCH THÔNG MINH</div>
        <div class="brand-sub"><span class="dot cyan" id="hdrDot"></span><span id="hdrSub">Hệ thống điều khiển không dây 4 bo</span></div>
      </div>
    </div>

    <div class="mode-tabs" role="tablist" aria-label="Chọn chế độ">
      <button type="button" class="mode-tab selected" data-mode="MANUAL" onclick="selectMode('MANUAL')">Điều khiển tay</button>
      <button type="button" class="mode-tab" data-mode="SEMI-AUTO" onclick="selectMode('SEMI-AUTO')">Bán tự động</button>
      <button type="button" class="mode-tab" data-mode="FULL-AUTO" onclick="selectMode('FULL-AUTO')">Tự động hoàn toàn</button>
    </div>

    <div class="cmd-right">
      <span class="chip warn" id="chipDevices"><span class="dot warn" id="chipDot"></span>0/4</span>
      <span id="timer">00:00</span>
      <button type="button" id="btnEstop" onclick="triggerEstop()" title="Hoặc nhấn phím Space bất cứ lúc nào">
        ■ DỪNG KHẨN CẤP <kbd>SPACE</kbd>
      </button>
    </div>
  </header>

  <!-- ===== STATUS STRIP ===== -->
  <div class="status-strip idle" id="statusBanner">
    <div class="st-left">
      <span class="dot" id="stDot"></span>
      <div>
        <div id="statusText">SẴN SÀNG</div>
        <div id="statusSub">Đang chờ kết nối thiết bị…</div>
      </div>
    </div>
    <div style="display:flex;align-items:center;gap:10px">
      <span id="lockNote">Bấm DỪNG để đổi chế độ</span>
      <button type="button" id="btnUnlock" class="btn emerald" style="display:none" onclick="clearEstop()">Mở khóa an toàn</button>
    </div>
  </div>

  <!-- ===== SERVO THERMAL / JAM ALERT BANNER ===== -->
  <div id="servoAlertBanner" role="alert">
    <span id="servoAlertMsg">Cảnh báo nhiệt servo</span>
    <div class="sa-actions">
      <button type="button" class="btn sm primary" onclick="armCool()">❄ Về HOME &amp; Ngắt mát</button>
      <button type="button" class="btn sm danger" onclick="sendArm('OFF')">Ngắt ngay</button>
    </div>
  </div>

  <!-- ===== MAIN FLIGHT DECK ===== -->
  <div class="deck">
    <!-- LEFT MAIN STAGE -->
    <main class="stage">
      <!-- DUAL THEATER CAMERAS -->
      <section class="cams">
        <div class="cam">
          <img id="imgCam1" src="/stream/cam1" alt="Camera 1">
          <div class="cam-top">
            <span class="hud-glass"><span class="dot" id="cam1Dot"></span>CAM 1 · Trái cây</span>
            <div class="cam-actions">
              <button type="button" class="hud-btn on" id="btnFlip180" onclick="toggleFlip180()">Lật 180°: BẬT</button>
              <button type="button" class="hud-btn" id="btnFlash" onclick="toggleFlash()">Flash</button>
              <button type="button" class="hud-btn" onclick="takeSnapshot()">Chụp</button>
            </div>
          </div>
          <div class="cam-bot">
            <span class="hud-glass mono" id="cam1Pill">Chưa thấy quả</span>
            <span class="hud-glass mono" id="cam1Fps">0.0 FPS</span>
          </div>
        </div>

        <div class="cam">
          <img id="imgCam2" src="/stream/cam2" alt="Camera 2">
          <div class="cam-top">
            <span class="hud-glass"><span class="dot" id="cam2Dot"></span>CAM 2 · Mã ArUco</span>
            <div class="cam-actions">
              <span class="hud-glass mono green" id="cam2Pill">Cây: --</span>
              <button type="button" class="hud-btn" onclick="clearAruco()" title="Xóa danh sách mã đã đọc">Xóa mã</button>
            </div>
          </div>
          <div class="cam-bot">
            <span class="hud-glass mono">DICT_4X4_100</span>
            <span class="hud-glass mono" id="cam2Fps">0.0 FPS</span>
          </div>
        </div>
      </section>

      <!-- MISSION PROGRESS STRIP -->
      <section class="card mission-card">
        <div class="stepper" id="stepper">
          <div class="step-pill" id="sp1"><span class="step-idx">1</span>Tìm cây</div>
          <div class="step-pill" id="sp2"><span class="step-idx">2</span>Soi quả</div>
          <div class="step-pill" id="sp3"><span class="step-idx">3</span>Gắp → Rổ</div>
          <div class="step-pill" id="sp4"><span class="step-idx">4</span>Đi tiếp</div>
        </div>
        <div id="manualNote">Chế độ điều khiển tay — bạn chủ động lái xe & điều khiển cánh tay.</div>

        <div class="mission-bottom">
          <div class="trees">
            <div class="tree" id="t1" onclick="toggleTree(1)"><span>T1</span><small></small></div>
            <div class="tree" id="t2" onclick="toggleTree(2)"><span>T2</span><small></small></div>
            <div class="tree" id="t3" onclick="toggleTree(3)"><span>T3</span><small></small></div>
            <div class="tree" id="t4" onclick="toggleTree(4)"><span>T4</span><small></small></div>
            <div class="tree" id="t5" onclick="toggleTree(5)"><span>T5</span><small></small></div>
            <div class="tree" id="t6" onclick="toggleTree(6)"><span>T6</span><small></small></div>
          </div>
          <div class="kpis">
            <div class="kpi"><div class="kpi-lbl" style="color:#facc15">Xoài</div><div class="kpi-val" id="cntXoai">0</div></div>
            <div class="kpi"><div class="kpi-lbl" style="color:#fb923c">Bí ngô</div><div class="kpi-val" id="cntBingo">0</div></div>
            <div class="kpi"><div class="kpi-lbl" style="color:#fb7185">Hồng</div><div class="kpi-val" id="cntHong">0</div></div>
            <div class="kpi"><div class="kpi-lbl" style="color:#34d399">Tổng</div><div class="kpi-val" id="cntTotal">0</div></div>
          </div>
        </div>
      </section>

      <!-- MODE-AWARE CONTROL CONSOLE -->
      <section class="card ctrl-card inactive" id="ctrlCard">
        <div class="ctrl-overlay"><span>Bấm ▶ BẮT ĐẦU bên phải để điều khiển</span></div>
        <div class="card-label">
          <span>Bảng điều khiển</span>
          <span id="ctrlModeHint" style="font-family:var(--mono);color:var(--cyan)">MANUAL</span>
        </div>
        <div class="ctrl-body">
          <div class="semi-note" id="semiNote">Bạn lái xe — robot sẽ tự dừng và gắp ngay khi thấy mã cây T1–T6 + quả đúng loại.</div>

          <div class="ctrl-split" id="ctrlSplit">
            <!-- DRIVE PANEL -->
            <div id="panelDrive">
              <div class="drive-wrap">
                <div class="dpad">
                  <div></div>
                  <button type="button" class="btn" onpointerdown="holdDrive(1,1,this)" onpointerup="releaseDrive()" onpointerleave="releaseDrive()">▲<small>Tiến</small></button>
                  <div></div>
                  <button type="button" class="btn" onpointerdown="holdDrive(-1,1,this)" onpointerup="releaseDrive()" onpointerleave="releaseDrive()">◀<small>Trái</small></button>
                  <button type="button" class="btn stop-k" onclick="stopWheels()">■<small>Dừng</small></button>
                  <button type="button" class="btn" onpointerdown="holdDrive(1,-1,this)" onpointerup="releaseDrive()" onpointerleave="releaseDrive()">▶<small>Phải</small></button>
                  <div></div>
                  <button type="button" class="btn" onpointerdown="holdDrive(-1,-1,this)" onpointerup="releaseDrive()" onpointerleave="releaseDrive()">▼<small>Lùi</small></button>
                  <div></div>
                </div>
                <div class="drive-meta">
                  <div class="motors">
                    <div class="mbox">
                      <div class="mbox-h"><span>Trái</span><span>IO4/5</span></div>
                      <div class="mbox-v" id="valL1">0</div>
                      <div class="bi-bar"><div class="bi-mid"></div><div class="bi-fill" id="barL1"></div></div>
                    </div>
                    <div class="mbox">
                      <div class="mbox-h"><span>Phải</span><span>IO7/15</span></div>
                      <div class="mbox-v" id="valR1">0</div>
                      <div class="bi-bar"><div class="bi-mid"></div><div class="bi-fill" id="barR1"></div></div>
                    </div>
                  </div>
                  <div class="srow">
                    <span>Tốc độ lái</span>
                    <input type="range" id="rngSpeed" min="60" max="255" value="140" oninput="txtSpeed.textContent=this.value">
                    <b id="txtSpeed">140</b>
                  </div>
                  <div class="hint">Giữ phím W A S D để lái, thả ra dừng · X dừng bánh</div>
                </div>
              </div>
            </div>

            <!-- ARM PANEL (MANUAL) -->
            <div id="panelArm">
              <div class="sh-box" id="shBox">
                <div class="sh-top">
                  <span class="badge opt" id="shBadge">CH1 25kg: ĐÃ NGẮT</span>
                  <div class="sh-stats">
                    <span>Giữ: <b id="shOnTime">00:00</b></span>
                    <span>Tổng: <b id="shTotalTime">00:00</b></span>
                    <span>Gánh: <b id="shHeavyTime">00:00</b></span>
                  </div>
                </div>
                <div class="sh-heat-row">
                  <span>Nhiệt cân bằng CH1</span>
                  <div class="sh-bar"><div class="sh-fill" id="shHeatBar"></div></div>
                  <span id="shHeatPct">0%</span>
                </div>
                <div class="sh-stats" style="font-size:11px;color:#94a3b8">
                  <span>CH1 Vai: <b id="shTau1">0.0 kg·cm · 0%</b></span>
                  <span>CH2 Khuỷu: <b id="shTau2">0.0 kg·cm · 0%</b></span>
                  <span>Đầu kẹp: <b id="shTip">X=0.0 Y=41.5 cm</b></span>
                </div>
                <div id="shAlertText">Tất cả 6 khớp bình thường</div>
              </div>
              <div class="arm-grid">
                <button type="button" class="btn" onclick="sendArm('HOME')">Về HOME (mở 105°)</button>
                <button type="button" class="btn danger" onclick="sendArm('OFF')">Ngắt servo</button>
                <button type="button" class="btn" onclick="sendArm('PICK')">1A. Gắp quả cao/ngang (170°)</button>
                <button type="button" class="btn" onclick="sendArm('PICK_LOW')">1B. Gắp quả thấp (CH2=170°)</button>
                <button type="button" class="btn amber" onclick="sendArm('CARRY')">2. Về HOME giữ quả (170°)</button>
                <button type="button" class="btn primary" onclick="sendArm('DROP')">3. Ngửa CH3→170° thả rổ</button>
                <button type="button" class="btn amber span2" id="btnVisionPick" onclick="toggleVisionPick()" style="min-height:48px;font-size:13.5px">🎯 Auto CAM 1 (Chậm &amp; Dò lại thông minh): Quét → Áp sát thẳng → Kiểm tra &amp; Thử lại</button>
                <div class="vp-box span2" id="vpBox">
                  <div class="vp-head">
                    <span>Chỉnh Auto CAM 1 — Chậm &amp; Dò lại thông minh</span>
                    <div style="display:flex;align-items:center;gap:6px;flex-wrap:wrap">
                      <span class="badge opt" id="vpFwBadge">FW V1 · Từng khớp</span>
                      <button type="button" class="btn sm" id="btnSwitchModel" onclick="switchModel()" title="Chuyển nhanh giữa AI V5 và AI V4">AI V5 / V4</button>
                      <span class="hint" id="vpDiamLbl" style="font-family:var(--mono);color:#7dd3fc">Xoài 4.8 · Hồng 4.5 · Bí 4.8 cm</span>
                    </div>
                  </div>
                  <div class="vp-info" id="vpTargetInfo">Sẵn sàng. Phím P = dừng mềm (giữ lực) · SPACE = dừng khẩn cấp.</div>
                  <div class="vp-grid">
                    <label class="vp-item"><span>Tay chậm <b id="lblVpSpd">10°/s</b></span><input type="range" id="vpSpd" min="4" max="60" step="1" value="10" oninput="lblVpSpd.textContent=this.value+'°/s';sendVpCfgDebounced()"></label>
                    <label class="vp-item"><span>Áp sát thẳng <b id="lblVpApp">6 mm/s</b></span><input type="range" id="vpApp" min="3" max="35" step="1" value="6" oninput="lblVpApp.textContent=this.value+' mm/s';sendVpCfgDebounced()"></label>
                    <label class="vp-item"><span>Thử lại tối đa <b id="lblVpRet">3 lần</b></span><input type="range" id="vpRet" min="1" max="5" step="1" value="3" oninput="lblVpRet.textContent=this.value+' lần';sendVpCfgDebounced()"></label>
                    <label class="vp-item"><span>Sâu thêm <b id="lblVpDepth">0.0 cm</b></span><input type="range" id="vpDepth" min="-3" max="3" step="0.2" value="0" oninput="lblVpDepth.textContent=Number(this.value).toFixed(1)+' cm';sendVpCfgDebounced()"></label>
                    <label class="vp-item"><span>Cao thêm <b id="lblVpHeight">0.0 cm</b></span><input type="range" id="vpHeight" min="-3" max="3" step="0.2" value="0" oninput="lblVpHeight.textContent=Number(this.value).toFixed(1)+' cm';sendVpCfgDebounced()"></label>
                    <label class="vp-item"><span>Tin cậy AI <b id="lblVpConf">42%</b></span><input type="range" id="vpConf" min="30" max="85" step="1" value="42" oninput="lblVpConf.textContent=this.value+'%';sendVpCfgDebounced()"></label>
                  </div>
                  <div class="vp-calib">
                    <label style="display:inline-flex;align-items:center;gap:5px;color:#fde68a;font-weight:700;cursor:pointer;margin-right:8px">
                      <input type="checkbox" id="vpPersist" checked onchange="updateVpCfg()">
                      Bám quả liên tục
                    </label>
                    <label style="display:inline-flex;align-items:center;gap:5px;color:#7dd3fc;font-weight:700;cursor:pointer;margin-right:8px">
                      <input type="checkbox" id="vpAntiBlind" checked onchange="updateVpCfg()">
                      Quét 4 góc
                    </label>
                    <label style="display:inline-flex;align-items:center;gap:5px;color:#6ee7b7;font-weight:700;cursor:pointer;margin-right:auto">
                      <input type="checkbox" id="vpAutoSize" checked onchange="updateVpCfg()">
                      Tự đo cỡ 2 góc
                    </label>
                    <span>Cách (cm):</span>
                    <input type="number" class="vp-num" id="vpCalDist" min="8" max="60" step="0.5" value="20">
                    <button type="button" class="btn sm amber" id="btnVpCal" onclick="calibrateVisionFruit()">📏 Dạy cỡ</button>
                    <button type="button" class="btn sm" onclick="forgetVisionSize()" title="Bắt buộc tự đo lại cỡ quả bằng 2 góc nhìn">↺ Quên cỡ</button>
                    <button type="button" class="btn sm" onclick="resetVisionCalib()">Mặc định</button>
                  </div>
                </div>
                <button type="button" class="btn emerald span2" onclick="sendArm('AUTO')">▶ Chu trình 1 (Quả cao/ngang): Gắp → Home → Ngửa CH3 thả rổ</button>
                <button type="button" class="btn primary span2" onclick="sendArm('AUTO_LOW')">▶ Chu trình 2 (Quả thấp CH2=170°): Gắp → Home → Ngửa CH3 thả rổ</button>
                <button type="button" class="btn span2" onclick="armCool()" style="border-color:rgba(56,189,248,.45);color:#bae6fd;background:rgba(56,189,248,.12)">❄ Về HOME &amp; Ngắt mát (bảo vệ servo 25kg)</button>
              </div>
              <details class="adv" open>
                <summary>Test chính xác từng khớp (chạy chậm 25°/s · riêng kẹp CH5 nhanh 90°/s hết giật)</summary>
                <div class="kin-note">Giới hạn an toàn: <b>CH1</b> [35–150°] · <b>CH2</b> [20–170°] · <b>CH3</b> [15–170°] · <b>CH5</b> [105–170°] (105° mở ngắt mát · 170° gắp chặt giữ lực 30s). Bỏ rổ: <b>CH3→170°</b> không cần xoay đế!</div>
                <div class="servo-quick">
                  <button type="button" class="btn sm emerald" onclick="stageAndRun(5,105)">Mở kẹp (105°)</button>
                  <button type="button" class="btn sm amber" onclick="stageAndRun(5,170)">Đóng kẹp (170°)</button>
                  <button type="button" class="btn sm" onclick="syncTargetsToCurrent()">Lấy góc hiện tại</button>
                  <button type="button" class="btn sm" onclick="sendArm('?')">Đọc góc thật (?)</button>
                </div>
                <div class="servo-head">
                  <span>Khớp (0° ↔ 180°)</span><span style="text-align:center">Hiện tại</span><span>Chọn góc đích</span><span style="text-align:center">Tinh chỉnh</span><span style="text-align:center">Thực thi</span>
                </div>
                <div class="servo-list">
                  <div class="servo" id="sr0">
                    <label>CH0 Đế Yaw<small>0° Phải · 90° Thẳng cây · 180° Trái (ngược KĐH)</small></label>
                    <span class="servo-cur" id="cur0">90°</span>
                    <input type="range" id="s0" min="0" max="180" value="90" oninput="stageJoint(0,this.value)">
                    <div class="servo-ctrls">
                      <button type="button" class="servo-step" onclick="nudgeTarget(0,-5)">-5</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(0,-1)">-1</button>
                      <input type="number" class="servo-num" id="sn0" min="0" max="180" value="90" oninput="stageJoint(0,this.value,true)" onkeydown="if(event.key==='Enter')runJoint(0)">
                      <button type="button" class="servo-step" onclick="nudgeTarget(0,1)">+1</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(0,5)">+5</button>
                    </div>
                    <button type="button" class="servo-go" id="go0" onclick="runJoint(0)">▶ Chạy</button>
                  </div>
                  <div class="servo" id="sr1">
                    <label>CH1 Vai 25kg<small>0° Thuận (về quả) · 180° Nghịch (ra sau)</small></label>
                    <span class="servo-cur" id="cur1">97°</span>
                    <input type="range" id="s1" min="35" max="150" value="97" oninput="stageJoint(1,this.value)">
                    <div class="servo-ctrls">
                      <button type="button" class="servo-step" onclick="nudgeTarget(1,-5)">-5</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(1,-1)">-1</button>
                      <input type="number" class="servo-num" id="sn1" min="35" max="150" value="97" oninput="stageJoint(1,this.value,true)" onkeydown="if(event.key==='Enter')runJoint(1)">
                      <button type="button" class="servo-step" onclick="nudgeTarget(1,1)">+1</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(1,5)">+5</button>
                    </div>
                    <button type="button" class="servo-go" id="go1" onclick="runJoint(1)">▶ Chạy</button>
                  </div>
                  <div class="servo" id="sr2">
                    <label>CH2 Khuỷu<small>0° Nghịch (ra sau) · 180° Thuận (về quả)</small></label>
                    <span class="servo-cur" id="cur2">90°</span>
                    <input type="range" id="s2" min="20" max="170" value="90" oninput="stageJoint(2,this.value)">
                    <div class="servo-ctrls">
                      <button type="button" class="servo-step" onclick="nudgeTarget(2,-5)">-5</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(2,-1)">-1</button>
                      <input type="number" class="servo-num" id="sn2" min="20" max="170" value="90" oninput="stageJoint(2,this.value,true)" onkeydown="if(event.key==='Enter')runJoint(2)">
                      <button type="button" class="servo-step" onclick="nudgeTarget(2,1)">+1</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(2,5)">+5</button>
                    </div>
                    <button type="button" class="servo-go" id="go2" onclick="runJoint(2)">▶ Chạy</button>
                  </div>
                  <div class="servo" id="sr3">
                    <label>CH3 Cổ tay<small>0° Thuận (về quả) · 180° Nghịch (170° rổ)</small></label>
                    <span class="servo-cur" id="cur3">95°</span>
                    <input type="range" id="s3" min="15" max="170" value="95" oninput="stageJoint(3,this.value)">
                    <div class="servo-ctrls">
                      <button type="button" class="servo-step" onclick="nudgeTarget(3,-5)">-5</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(3,-1)">-1</button>
                      <input type="number" class="servo-num" id="sn3" min="15" max="170" value="95" oninput="stageJoint(3,this.value,true)" onkeydown="if(event.key==='Enter')runJoint(3)">
                      <button type="button" class="servo-step" onclick="nudgeTarget(3,1)">+1</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(3,5)">+5</button>
                    </div>
                    <button type="button" class="servo-go" id="go3" onclick="runJoint(3)">▶ Chạy</button>
                  </div>
                  <div class="servo" id="sr4">
                    <label>CH4 Xoay cổ tay<small>0° Trái · 180° Phải</small></label>
                    <span class="servo-cur" id="cur4">5°</span>
                    <input type="range" id="s4" min="0" max="180" value="5" oninput="stageJoint(4,this.value)">
                    <div class="servo-ctrls">
                      <button type="button" class="servo-step" onclick="nudgeTarget(4,-5)">-5</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(4,-1)">-1</button>
                      <input type="number" class="servo-num" id="sn4" min="0" max="180" value="5" oninput="stageJoint(4,this.value,true)" onkeydown="if(event.key==='Enter')runJoint(4)">
                      <button type="button" class="servo-step" onclick="nudgeTarget(4,1)">+1</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(4,5)">+5</button>
                    </div>
                    <button type="button" class="servo-go" id="go4" onclick="runJoint(4)">▶ Chạy</button>
                  </div>
                  <div class="servo" id="sr5">
                    <label>CH5 Kẹp [105–170]<small>105° Mở · 170° Gắp chặt</small></label>
                    <span class="servo-cur" id="cur5">105°</span>
                    <input type="range" id="s5" min="105" max="170" value="105" oninput="stageJoint(5,this.value)">
                    <div class="servo-ctrls">
                      <button type="button" class="servo-step" onclick="nudgeTarget(5,-5)">-5</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(5,-1)">-1</button>
                      <input type="number" class="servo-num" id="sn5" min="105" max="170" value="105" oninput="stageJoint(5,this.value,true)" onkeydown="if(event.key==='Enter')runJoint(5)">
                      <button type="button" class="servo-step" onclick="nudgeTarget(5,1)">+1</button>
                      <button type="button" class="servo-step" onclick="nudgeTarget(5,5)">+5</button>
                    </div>
                    <button type="button" class="servo-go" id="go5" onclick="runJoint(5)">▶ Chạy</button>
                  </div>
                </div>
                <div class="servo-foot">
                  <span class="hint" id="servoQueueHint">Chỉnh góc xong bấm <b>▶ Chạy</b> — chạy chậm mượt S-curve, không nhảy đột ngột.</span>
                  <button type="button" class="btn sm primary" id="btnRunAll" onclick="runAllChanged()">▶ Chạy lần lượt các khớp đã đổi</button>
                </div>
              </details>
            </div>
          </div>

          <!-- FULL-AUTO PANEL -->
          <div id="panelAuto" class="auto-box" style="display:none">
            <div class="motors">
              <div class="mbox">
                <div class="mbox-h"><span>Bánh Trái</span><span>Tự động</span></div>
                <div class="mbox-v" id="valL2">0</div>
                <div class="bi-bar"><div class="bi-mid"></div><div class="bi-fill" id="barL2"></div></div>
              </div>
              <div class="mbox">
                <div class="mbox-h"><span>Bánh Phải</span><span>Tự động</span></div>
                <div class="mbox-v" id="valR2">0</div>
                <div class="bi-bar"><div class="bi-mid"></div><div class="bi-fill" id="barR2"></div></div>
              </div>
            </div>
            <div class="auto-stats">
              <span>Cánh tay: <b id="autoArmState" style="color:var(--cyan);font-family:var(--mono)">IDLE</b></span>
              <span>PCA9685: <b id="autoPca" style="font-family:var(--mono)">--</b></span>
              <span class="hint">Bấm DỪNG hoặc Space để ngắt ngay</span>
            </div>
            <div class="srow">
              <span>Tốc độ tự chạy</span>
              <input type="range" id="rngAutoSpeed" min="60" max="200" value="95" oninput="txtAutoSpeed.textContent=this.value" onchange="setAutoSpeed(this.value)">
              <b id="txtAutoSpeed">95</b>
            </div>
          </div>
        </div>
      </section>
    </main>

    <!-- RIGHT ACTION DOCK -->
    <aside class="dock">
      <!-- HERO LAUNCH CARD -->
      <section class="card launch-card">
        <div class="card-label"><span>Điều khiển chạy</span><span id="dockModeLbl" style="color:var(--cyan)">Điều khiển tay</span></div>
        <button type="button" id="btnStart" class="st-dis" onclick="onStartStop()">▶  BẮT ĐẦU</button>
        <div id="missingText"></div>
        <label class="switch-row">
          <span>Chạy thử khi thiếu thiết bị</span>
          <span class="switch">
            <input type="checkbox" id="chkAllowMissing" onchange="renderStartBtn()">
            <span class="slider"></span>
          </span>
        </label>
      </section>

      <!-- FRUIT SELECTOR -->
      <section class="card">
        <div class="card-label"><span>Loại quả cần hái</span></div>
        <div class="fruit-grid">
          <button type="button" class="fruit-tile selected" data-f="all" onclick="setFilter('all')">Tất cả</button>
          <button type="button" class="fruit-tile" data-f="xoai" onclick="setFilter('xoai')"><span class="fdot" style="background:#facc15"></span>Xoài</button>
          <button type="button" class="fruit-tile" data-f="bi_ngo" onclick="setFilter('bi_ngo')"><span class="fdot" style="background:#fb923c"></span>Bí ngô</button>
          <button type="button" class="fruit-tile" data-f="hong" onclick="setFilter('hong')"><span class="fdot" style="background:#fb7185"></span>Hồng</button>
        </div>
      </section>

      <!-- 4-DEVICE HEALTH PANEL -->
      <section class="card">
        <div class="card-label"><span>Thiết bị kết nối</span><span id="devCntLbl" style="font-family:var(--mono)">0/4</span></div>
        <div class="dev-list" id="devList"></div>
        <div style="margin-top:8px;padding-top:8px;border-top:1px solid var(--border)">
          <button type="button" id="btnReset" class="btn-ghost" onclick="resetMission()">↻ Làm lại từ đầu (reset cây & sản lượng)</button>
        </div>
      </section>
    </aside>
  </div>

  <!-- COLLAPSED LOG DRAWER -->
  <details id="logDrawer">
    <summary>
      <span>Nhật ký hệ thống</span>
      <span id="logLast">Chưa có sự kiện…</span>
    </summary>
    <div class="log-tools">
      <button type="button" class="btn sm" onclick="clearLog()">Xóa nhật ký</button>
    </div>
    <div class="log-box" id="logBox"></div>
  </details>
</div>

<script>
let lastState = null;
let lastReadinessJson = "";
let heldKeys = new Set();
let activeDriveBtn = null;
let driveTimer = null;

const LAN_QS = location.search || "";
if (LAN_QS){
  const ic1 = document.getElementById("imgCam1");
  const ic2 = document.getElementById("imgCam2");
  if (ic1) ic1.src = "/stream/cam1" + LAN_QS;
  if (ic2) ic2.src = "/stream/cam2" + LAN_QS;
}
function post(url, body){
  return fetch(url + LAN_QS, {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(body||{})})
    .then(r => r.json()).catch(() => ({}));
}
function triggerEstop(){ seqToken++; stopDriveLoop(false); post("/api/estop"); }
function clearEstop(){ post("/api/clear_estop"); }
function selectMode(mode){ post("/api/select_mode", {mode}); }
function setFilter(target){ post("/api/filter", {target}); }
function setAutoSpeed(v){ post("/api/auto_speed", {speed: parseInt(v, 10)}); }
function stopWheels(){ stopDriveLoop(true); }
function sendArm(cmd){ if (String(cmd).toUpperCase() === "OFF") seqToken++; post("/api/arm", {cmd}); }
function armCool(){ seqToken++; post("/api/arm_cool"); }

const SERVO_LIMITS = [[0,180],[35,150],[20,170],[15,170],[0,180],[105,170]];
let curPose = [90, 97, 90, 95, 5, 105];
let targetsInited = false;
let seqToken = 0;

function clampJoint(ch, rawDeg){
  const [lo, hi] = SERVO_LIMITS[ch] || [0, 180];
  const d = Math.round(parseFloat(rawDeg));
  if (Number.isNaN(d)) return null;
  return Math.max(lo, Math.min(hi, d));
}
function updateJointDirty(ch){
  const row = document.getElementById("sr" + ch);
  const go = document.getElementById("go" + ch);
  const nm = document.getElementById("sn" + ch);
  if (!row || !go || !nm) return;
  const tgt = clampJoint(ch, nm.value);
  const dirty = (tgt !== null && tgt !== curPose[ch]);
  row.classList.toggle("dirty", dirty);
  go.classList.toggle("ready", dirty);
}
function stageJoint(ch, rawDeg, fromNum=false){
  const sl = document.getElementById("s" + ch);
  const nm = document.getElementById("sn" + ch);
  const [lo, hi] = SERVO_LIMITS[ch] || [0, 180];
  if (fromNum){
    const d = Math.round(parseFloat(rawDeg));
    if (!Number.isNaN(d) && sl) sl.value = Math.max(lo, Math.min(hi, d));
  } else {
    if (nm) nm.value = rawDeg;
  }
  updateJointDirty(ch);
}
function nudgeTarget(ch, delta){
  const nm = document.getElementById("sn" + ch);
  const cur = nm ? parseFloat(nm.value) : curPose[ch];
  const next = clampJoint(ch, (Number.isNaN(cur) ? curPose[ch] : cur) + delta);
  if (next === null) return;
  document.getElementById("s" + ch).value = next;
  nm.value = next;
  updateJointDirty(ch);
}
function runJoint(ch){
  const nm = document.getElementById("sn" + ch);
  const deg = clampJoint(ch, nm ? nm.value : curPose[ch]);
  if (deg === null) return;
  document.getElementById("s" + ch).value = deg;
  nm.value = deg;
  document.getElementById("servoQueueHint").textContent = `Đang gửi CH${ch} → ${deg}° (${ch === 5 ? "kẹp nhanh 90°/s" : "chạy chậm 25°/s"})…`;
  post("/api/arm", {cmd: "J" + ch + " " + deg});
}
function stageAndRun(ch, deg){
  const v = clampJoint(ch, deg);
  if (v === null) return;
  document.getElementById("s" + ch).value = v;
  document.getElementById("sn" + ch).value = v;
  updateJointDirty(ch);
  runJoint(ch);
}
function syncTargetsToCurrent(){
  for (let i = 0; i < 6; i++){
    document.getElementById("s" + i).value = curPose[i];
    document.getElementById("sn" + i).value = curPose[i];
    updateJointDirty(i);
  }
  document.getElementById("servoQueueHint").textContent = "Đã đồng bộ ô góc đích theo góc hiện tại.";
}
async function runAllChanged(){
  const myTok = ++seqToken;
  const queue = [];
  const nextPose = curPose.slice();
  for (let i = 0; i < 6; i++){
    const deg = clampJoint(i, document.getElementById("sn" + i).value);
    if (deg !== null && deg !== curPose[i]){
      queue.push([i, deg]);
      nextPose[i] = deg;
    }
  }
  const hint = document.getElementById("servoQueueHint");
  if (!queue.length){
    hint.textContent = "Chưa có khớp nào thay đổi so với góc hiện tại.";
    return;
  }
  const ch04Changed = queue.filter(([ch]) => ch < 5).length;
  if (lastState && lastState.fw_v2 && ch04Changed >= 2){
    hint.textContent = `FW V2: đang quay đồng thời ${ch04Changed} khớp tới góc đích…`;
    post("/api/arm_move_all", {pose: nextPose, speed: 25});
    return;
  }
  const btnAll = document.getElementById("btnRunAll");
  btnAll.disabled = true;
  for (let k = 0; k < queue.length; k++){
    if (myTok !== seqToken) break;
    const [ch, deg] = queue[k];
    const diff = Math.abs(deg - curPose[ch]);
    const spd = (ch === 5) ? 90.0 : 25.0;
    const waitMs = Math.max(ch === 5 ? 500 : 900, Math.round((diff / spd) * 1000) + 550);
    hint.textContent = `Bước ${k+1}/${queue.length}: đang chạy chậm CH${ch} → ${deg}° (~${(waitMs/1000).toFixed(1)}s)…`;
    post("/api/arm", {cmd: "J" + ch + " " + deg});
    await new Promise(r => setTimeout(r, waitMs));
  }
  btnAll.disabled = false;
  if (myTok === seqToken) hint.textContent = "Đã gửi xong chuỗi góc đã nhập!";
}
function toggleFlash(){ post("/api/flash"); }
function toggleFlip180(){ post("/api/cam1_flip"); }
function toggleVisionPick(){ post("/api/vision_pick").then(r => { if (r && r.ok === false && r.reason) document.getElementById("servoQueueHint").textContent = r.reason; }); }
function stopVisionPick(){ if (lastState && lastState.vision_pick_active) post("/api/vision_pick"); }
let vpCfgTimer = null;
function sendVpCfgDebounced(){
  if (vpCfgTimer) clearTimeout(vpCfgTimer);
  vpCfgTimer = setTimeout(() => { vpCfgTimer = null; updateVpCfg(); }, 160);
}
function updateVpCfg(){
  const body = {
    arm_speed: parseInt(document.getElementById("vpSpd").value, 10),
    approach_mms: parseInt(document.getElementById("vpApp").value, 10),
    max_retries: parseInt(document.getElementById("vpRet").value, 10),
    depth_bias: parseFloat(document.getElementById("vpDepth").value),
    height_bias: parseFloat(document.getElementById("vpHeight").value),
    conf: parseInt(document.getElementById("vpConf").value, 10) / 100.0,
    persist: document.getElementById("vpPersist").checked,
    anti_blind: document.getElementById("vpAntiBlind").checked,
    auto_size: document.getElementById("vpAutoSize").checked,
  };
  post("/api/vision_config", body);
}
function switchModel(){
  post("/api/switch_model").then(r => {
    if (r && r.ok === false && r.reason) document.getElementById("vpTargetInfo").textContent = r.reason;
  });
}
function forgetVisionSize(){
  post("/api/vision_forget_size");
}
function clearAruco(){
  post("/api/clear_aruco");
}
function calibrateVisionFruit(){
  const dist = parseFloat(document.getElementById("vpCalDist").value || "20");
  post("/api/vision_calibrate", {dist_cm: dist}).then(r => {
    if (r && r.ok === false && r.reason) document.getElementById("vpTargetInfo").textContent = r.reason;
  });
}
function resetVisionCalib(){
  post("/api/vision_calib_reset").then(() => { vpCfgSynced = false; });
}
let vpCfgSynced = false;
function takeSnapshot(){ post("/api/snapshot"); }
function resetMission(){ post("/api/reset_mission"); }
function toggleTree(id){ if (!lastState || !lastState.running) post("/api/toggle_tree", {id}); }
function clearLog(){ post("/api/clear_log").then(() => { document.getElementById("logBox").innerHTML = ""; }); }

async function onStartStop(){
  if (!lastState || lastState.estop_active) return;
  if (lastState.running){
    stopDriveLoop(false);
    await post("/api/stop_run");
    return;
  }
  const allow = document.getElementById("chkAllowMissing").checked;
  const res = await post("/api/start", {allow_missing: allow});
  const mt = document.getElementById("missingText");
  if (!res.ok){
    if (res.reason) mt.textContent = res.reason;
    else if (res.missing && res.missing.length) mt.textContent = "Thiếu: " + res.missing.join(", ");
  } else {
    mt.textContent = "";
  }
}

function renderStartBtn(){
  if (!lastState) return;
  const st = lastState;
  const btn = document.getElementById("btnStart");
  const mt = document.getElementById("missingText");
  const allow = document.getElementById("chkAllowMissing").checked;
  if (st.estop_active){
    btn.disabled = true; btn.className = "st-dis"; btn.textContent = "Đang dừng khẩn cấp";
    mt.textContent = "";
  } else if (st.running){
    btn.disabled = false; btn.className = "st-stop"; btn.textContent = "■  DỪNG";
    mt.textContent = "";
  } else if (!st.missing || st.missing.length === 0){
    btn.disabled = false; btn.className = "st-go"; btn.textContent = "▶  BẮT ĐẦU";
    mt.textContent = "";
  } else if (allow){
    btn.disabled = false; btn.className = "st-test"; btn.textContent = "▶  BẮT ĐẦU (chạy thử)";
    mt.textContent = "Thiếu: " + st.missing.join(", ");
  } else {
    btn.disabled = true; btn.className = "st-dis"; btn.textContent = "▶  BẮT ĐẦU";
    mt.textContent = "Thiếu: " + st.missing.join(", ");
  }
}

function canManualDrive(){
  return lastState && lastState.running && !lastState.estop_active && lastState.mode !== "FULL-AUTO";
}
function sendDriveNow(l, r){ post("/api/drive", {left: l, right: r}); }
function startDriveLoop(ls, rs){
  if (!canManualDrive()) return;
  stopDriveLoop(false);
  const run = () => {
    const s = parseInt(document.getElementById("rngSpeed").value || "140", 10);
    sendDriveNow(ls * s, rs * s);
  };
  run();
  driveTimer = setInterval(run, 140);
}
function stopDriveLoop(doStop=true){
  if (driveTimer){ clearInterval(driveTimer); driveTimer = null; }
  if (activeDriveBtn){ activeDriveBtn.classList.remove("active"); activeDriveBtn = null; }
  if (doStop) post("/api/stop");
}
function holdDrive(ls, rs, el){
  if (!canManualDrive()) return;
  activeDriveBtn = el; el.classList.add("active");
  startDriveLoop(ls, rs);
}
function releaseDrive(){ stopDriveLoop(true); }

window.addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT") return;
  if (e.code === "Space"){ e.preventDefault(); triggerEstop(); return; }
  if (e.repeat) return;
  const k = e.key.toLowerCase();
  if (k === "w" || k === "a" || k === "s" || k === "d"){
    if (canManualDrive()){ heldKeys.add(k); updateKeyDrive(); }
  } else if (k === "x"){
    stopWheels();
  } else if (k === "p"){
    stopVisionPick();
  }
});
window.addEventListener("keyup", (e) => {
  const k = e.key.toLowerCase();
  if (heldKeys.has(k)){ heldKeys.delete(k); updateKeyDrive(); }
});
window.addEventListener("blur", () => { if (heldKeys.size){ heldKeys.clear(); stopDriveLoop(true); } });
function updateKeyDrive(){
  if (!canManualDrive()){ heldKeys.clear(); stopDriveLoop(false); return; }
  if (heldKeys.has("w")) startDriveLoop(1, 1);
  else if (heldKeys.has("s")) startDriveLoop(-1, -1);
  else if (heldKeys.has("a")) startDriveLoop(-1, 1);
  else if (heldKeys.has("d")) startDriveLoop(1, -1);
  else stopDriveLoop(true);
}

function setBiBar(valId, barId, v){
  document.getElementById(valId).textContent = v;
  const b = document.getElementById(barId);
  const pct = Math.min(50, Math.abs(v) / 255 * 50);
  if (v >= 0){
    b.style.left = "50%"; b.style.width = pct + "%";
    b.style.background = "linear-gradient(90deg,#38bdf8,#10b981)";
  } else {
    b.style.left = (50 - pct) + "%"; b.style.width = pct + "%";
    b.style.background = "linear-gradient(90deg,#ef4444,#f59e0b)";
  }
}
function fmtTime(sec){
  const m = Math.floor(sec / 60), s = Math.floor(sec % 60);
  return String(m).padStart(2,"0") + ":" + String(s).padStart(2,"0");
}
function esc(s){
  return String(s).replace(/&/g,"&amp;").replace(/</g,"&lt;").replace(/>/g,"&gt;");
}

async function poll(){
  try{
    const st = await fetch("/api/state" + LAN_QS).then(r => r.json());
    lastState = st;

    const onlineCnt = (st.readiness || []).filter(x => x.online).length;
    const totalCnt = (st.readiness || []).length || 4;
    const allOk = (!st.missing || st.missing.length === 0);
    document.getElementById("chipDevices").className = "chip " + (allOk ? "ok" : "warn");
    document.getElementById("chipDevices").innerHTML = `<span class="dot ${allOk ? "ok" : "warn"}"></span>${onlineCnt}/${totalCnt} thiết bị`;
    document.getElementById("devCntLbl").textContent = `${onlineCnt}/${totalCnt} online`;
    document.getElementById("timer").textContent = fmtTime(st.mission_sec || 0);

    // Header dot & status strip
    const lvl = st.status_level || "idle";
    const dotCls = lvl === "err" ? "err" : (lvl === "warn" ? "warn" : (lvl === "run" || lvl === "ok" ? "ok" : "cyan"));
    document.getElementById("hdrDot").className = "dot " + dotCls;
    document.getElementById("stDot").className = "dot " + dotCls;
    document.getElementById("hdrSub").textContent = st.running ? `Đang chạy · ${st.mode_label}` : `Chế độ chọn: ${st.mode_label}`;
    document.getElementById("statusBanner").className = "status-strip " + lvl;
    document.getElementById("statusText").textContent = st.status_text || "";
    document.getElementById("statusSub").textContent = st.status_sub || "";
    document.getElementById("btnUnlock").style.display = st.estop_active ? "inline-flex" : "none";
    document.getElementById("lockNote").classList.toggle("show", !!st.running);

    // Mode tabs
    const locked = st.running || st.estop_active;
    document.querySelectorAll(".mode-tab").forEach(el => {
      el.classList.toggle("selected", el.dataset.mode === st.mode);
      el.classList.toggle("locked", locked);
    });
    document.getElementById("dockModeLbl").textContent = st.mode_label || st.mode;
    document.getElementById("ctrlModeHint").textContent = st.mode;

    // Fruit tiles
    document.querySelectorAll(".fruit-tile").forEach(el => {
      el.classList.toggle("selected", el.dataset.f === st.target);
    });

    // Readiness list
    const rJson = JSON.stringify(st.readiness || []);
    if (rJson !== lastReadinessJson){
      lastReadinessJson = rJson;
      document.getElementById("devList").innerHTML = (st.readiness || []).map(d => {
        const dc = d.online ? "ok" : (d.required ? "err" : "");
        const bc = d.online ? "ok" : (d.required ? "miss" : "opt");
        const bt = d.online ? "Sẵn sàng" : (d.required ? "Thiếu" : "Tuỳ chọn");
        return `<div class="dev-row"><div class="dev-left"><span class="dot ${dc}"></span><div style="min-width:0"><div class="dev-name">${esc(d.name)}</div><div class="dev-sub">${esc(d.sub)}</div></div></div><span class="badge ${bc}">${bt}</span></div>`;
      }).join("");
    }

    renderStartBtn();
    document.getElementById("btnReset").disabled = !!st.running;

    // Stepper
    const isManual = st.mode === "MANUAL";
    document.getElementById("stepper").style.display = isManual ? "none" : "grid";
    document.getElementById("manualNote").style.display = isManual ? "block" : "none";
    const ps = st.phase_step || 0;
    for (let i = 1; i <= 4; i++){
      const el = document.getElementById("sp" + i);
      const idx = el.querySelector(".step-idx");
      if (st.auto_phase === "DONE" || (ps > 0 && i < ps)){
        el.className = "step-pill done"; idx.textContent = "✓";
      } else if (ps === i){
        el.className = "step-pill now"; idx.textContent = String(i);
      } else {
        el.className = "step-pill"; idx.textContent = String(i);
      }
    }

    // Trees
    const doneSet = new Set(st.visited_trees || []);
    for (let i = 1; i <= 6; i++){
      const el = document.getElementById("t" + i);
      const sm = el.querySelector("small");
      let cls = "tree" + (st.running ? " locked" : "");
      if (doneSet.has(i)){ cls += " done"; sm.textContent = "✓ xong"; }
      else if (st.active_tree === i && st.auto_phase === "PICKING"){ cls += " pick"; sm.textContent = "đang gắp"; }
      else if (st.tree_id === i && st.tree_fresh){ cls += " seen"; sm.textContent = "đang thấy"; }
      else { sm.textContent = ""; }
      el.className = cls;
    }

    // KPIs
    document.getElementById("cntXoai").textContent  = st.counts.xoai;
    document.getElementById("cntBingo").textContent = st.counts.bi_ngo;
    document.getElementById("cntHong").textContent  = st.counts.hong;
    document.getElementById("cntTotal").textContent = st.counts.xoai + st.counts.bi_ngo + st.counts.hong;

    // Cameras HUD
    document.getElementById("cam1Dot").className = "dot " + (st.cam1.online ? "ok" : "err");
    document.getElementById("cam2Dot").className = "dot " + (st.cam2.online ? "ok" : "err");
    const distTxt = st.cam1.dist_cm ? ` · ~${Math.round(st.cam1.dist_cm)}cm` : "";
    document.getElementById("cam1Pill").textContent = st.cam1.best ? ("Thấy: " + st.cam1.best + distTxt) : (st.cam1.det_count ? `${st.cam1.det_count} quả` : "Chưa thấy quả");
    document.getElementById("cam1Fps").textContent = st.cam1.fps.toFixed(1) + " FPS";
    const bf = document.getElementById("btnFlash");
    bf.textContent = st.cam1.flash ? "Flash: BẬT" : "Flash";
    bf.className = "hud-btn" + (st.cam1.flash ? " on" : "");
    const bfl = document.getElementById("btnFlip180");
    if (bfl){
      bfl.textContent = st.cam1.flip180 ? "Lật 180°: BẬT" : "Lật 180°";
      bfl.className = "hud-btn" + (st.cam1.flip180 ? " on" : "");
    }
    const bvp = document.getElementById("btnVisionPick");
    if (bvp){
      if (st.vision_pick_active){
        bvp.className = "btn danger span2";
        bvp.textContent = `■ Dừng mềm Auto CAM 1 (giữ lực) — ${st.vision_pick_stage || "đang chạy"}`;
      } else {
        bvp.className = "btn amber span2";
        bvp.textContent = "🎯 Auto CAM 1 (Chậm & Dò lại thông minh): Quét → Áp sát thẳng → Kiểm tra & Thử lại";
      }
    }
    const vc = st.vision_cfg;
    if (vc){
      const d = vc.diam || {};
      const dl = document.getElementById("vpDiamLbl");
      if (dl) dl.textContent = `Xoài ${Number(d.xoai ?? 4.8).toFixed(1)} · Hồng ${Number(d.hong ?? 4.5).toFixed(1)} · Bí ${Number(d.bi_ngo ?? 4.8).toFixed(1)} cm`;
      const ti = document.getElementById("vpTargetInfo");
      if (ti){
        const base = vc.target_info || "Sẵn sàng. Phím P = dừng mềm (giữ lực) · SPACE = dừng khẩn cấp.";
        if (st.vision_pick_active && vc.attempt > 0){
          ti.textContent = (vc.persist ? `[Thử #${vc.attempt}] ` : `[Lần ${vc.attempt}/${vc.max_retries}] `) + base;
        } else {
          ti.textContent = base;
        }
      }
      const btnCal = document.getElementById("btnVpCal");
      if (btnCal) btnCal.disabled = !!vc.calibrating || !!st.vision_pick_active;
      const fwB = document.getElementById("vpFwBadge");
      if (fwB){
        fwB.textContent = st.fw_v2 ? "FW V2 · 5 khớp đồng thời" : "FW V1 · Từng khớp";
        fwB.className = "badge " + (st.fw_v2 ? "ok" : "opt");
      }
      const btnSw = document.getElementById("btnSwitchModel");
      if (btnSw){
        btnSw.disabled = !!st.vision_pick_active || !!st.model_switching || (st.available_models_count || 0) < 2;
        btnSw.textContent = st.model_switching ? "Đang nạp AI…" : (st.model_name ? `${st.model_name} ⇄` : "AI V5 / V4");
      }
      const ae = document.activeElement;
      const inVp = ae && ["vpSpd","vpApp","vpRet","vpDepth","vpHeight","vpConf","vpPersist","vpAntiBlind","vpAutoSize"].includes(ae.id);
      if (!inVp && (!vpCfgSynced || !vpCfgTimer)){
        document.getElementById("vpSpd").value = vc.arm_speed;
        document.getElementById("lblVpSpd").textContent = vc.arm_speed + "°/s";
        document.getElementById("vpApp").value = vc.approach_mms;
        document.getElementById("lblVpApp").textContent = vc.approach_mms + " mm/s";
        document.getElementById("vpRet").value = vc.max_retries;
        document.getElementById("lblVpRet").textContent = vc.max_retries + " lần";
        document.getElementById("vpDepth").value = vc.depth_bias;
        document.getElementById("lblVpDepth").textContent = Number(vc.depth_bias).toFixed(1) + " cm";
        document.getElementById("vpHeight").value = vc.height_bias;
        document.getElementById("lblVpHeight").textContent = Number(vc.height_bias).toFixed(1) + " cm";
        const confPct = Math.round(Number(vc.conf) * 100);
        document.getElementById("vpConf").value = confPct;
        document.getElementById("lblVpConf").textContent = confPct + "%";
        const perEl = document.getElementById("vpPersist");
        if (perEl) perEl.checked = (vc.persist !== false);
        const abEl = document.getElementById("vpAntiBlind");
        if (abEl) abEl.checked = (vc.anti_blind !== false);
        const asEl = document.getElementById("vpAutoSize");
        if (asEl) asEl.checked = (vc.auto_size !== false);
        vpCfgSynced = true;
      }
    }
    const c2Fruits = (st.cam2.seen_codes || []).filter(id => id >= 10).slice(-4).map(id => "#" + id);
    const c2Tree = st.tree_id ? ("Cây: T" + st.tree_id + (st.tree_fresh ? "" : " (cũ)")) : "Cây: --";
    const c2Mir = st.cam2.mirror ? " [GƯƠNG]" : "";
    document.getElementById("cam2Pill").textContent = c2Tree + (c2Fruits.length ? " · Quả: " + c2Fruits.join(",") : "") + c2Mir;
    document.getElementById("cam2Fps").textContent = st.cam2.fps.toFixed(1) + " FPS";

    // Control card
    document.getElementById("ctrlCard").classList.toggle("inactive", !st.running);
    document.getElementById("semiNote").style.display = (st.mode === "SEMI-AUTO") ? "block" : "none";
    document.getElementById("ctrlSplit").style.display = (st.mode === "FULL-AUTO") ? "none" : "grid";
    document.getElementById("ctrlSplit").style.gridTemplateColumns = (st.mode === "MANUAL") ? "" : "1fr";
    document.getElementById("panelDrive").style.display = (st.mode === "FULL-AUTO") ? "none" : "block";
    document.getElementById("panelArm").style.display   = (st.mode === "MANUAL") ? "block" : "none";
    document.getElementById("panelAuto").style.display  = (st.mode === "FULL-AUTO") ? "flex" : "none";

    // Motors & Auto
    setBiBar("valL1", "barL1", st.master.left);
    setBiBar("valR1", "barR1", st.master.right);
    setBiBar("valL2", "barL2", st.master.left);
    setBiBar("valR2", "barR2", st.master.right);
    document.getElementById("autoArmState").textContent = st.slave.state || "IDLE";
    document.getElementById("autoPca").textContent = st.slave.pca || "--";

    // Servo 25kg (CH1) thermal & jam health monitor
    const sh = st.servo_health;
    if (sh){
      const lvlSh = sh.level || "ok";
      const shBox = document.getElementById("shBox");
      if (shBox) shBox.className = "sh-box" + (lvlSh === "ok" ? "" : " " + lvlSh);
      const badge = document.getElementById("shBadge");
      if (badge){
        badge.textContent = sh.powered ? (sh.heavy ? "CH1 25kg: GÁNH TẢI" : "CH1 25kg: ĐANG GIỮ") : "CH1 25kg: ĐÃ NGẮT";
        badge.className = "badge " + (lvlSh === "crit" ? "miss" : (sh.powered ? "ok" : "opt"));
      }
      document.getElementById("shOnTime").textContent = fmtTime(sh.ch1_on_sec || 0);
      document.getElementById("shTotalTime").textContent = fmtTime(sh.ch1_total_sec || 0);
      document.getElementById("shHeavyTime").textContent = fmtTime(sh.ch1_heavy_sec || 0);
      const heat = Math.max(0, Math.min(100, sh.ch1_heat || 0));
      const hBar = document.getElementById("shHeatBar");
      hBar.style.width = heat + "%";
      hBar.style.background = heat >= 75 ? "linear-gradient(90deg,#f97316,#ef4444)" : (heat >= 55 ? "linear-gradient(90deg,#eab308,#f59e0b)" : "linear-gradient(90deg,#10b981,#34d399)");
      document.getElementById("shHeatPct").textContent = heat + "%";
      const t1 = document.getElementById("shTau1");
      if (t1) t1.textContent = `${(sh.tau1 ?? 0).toFixed(1)} kg·cm · ${Math.round(sh.load1_pct ?? 0)}%`;
      const t2 = document.getElementById("shTau2");
      if (t2) t2.textContent = `${(sh.tau2 ?? 0).toFixed(1)} kg·cm · ${Math.round(sh.load2_pct ?? 0)}%`;
      const tip = document.getElementById("shTip");
      if (tip) tip.textContent = `X=${(sh.x_tip ?? 0).toFixed(1)} Y=${(sh.y_tip ?? 0).toFixed(1)} cm`;
      const alerts = sh.alerts || [];
      document.getElementById("shAlertText").textContent = alerts.length ? alerts.join(" · ") : "Tất cả 6 khớp bình thường";
      const banner = document.getElementById("servoAlertBanner");
      if (alerts.length){
        banner.className = "show" + (lvlSh === "crit" ? " crit" : "");
        document.getElementById("servoAlertMsg").textContent = (lvlSh === "crit" ? "⚠ " : "● ") + alerts[0];
      } else {
        banner.className = "";
      }
    }

    const rAuto = document.getElementById("rngAutoSpeed");
    if (document.activeElement !== rAuto && st.auto_speed){
      rAuto.value = st.auto_speed;
      document.getElementById("txtAutoSpeed").textContent = st.auto_speed;
    }

    if (st.slave.pose && st.slave.pose.length === 6){
      curPose = st.slave.pose.slice();
      for (let i = 0; i < 6; i++){
        const curEl = document.getElementById("cur" + i);
        if (curEl) curEl.textContent = curPose[i] + "°";
        if (!targetsInited){
          const el = document.getElementById("s" + i);
          const nm = document.getElementById("sn" + i);
          if (el) el.value = curPose[i];
          if (nm) nm.value = curPose[i];
        }
        updateJointDirty(i);
      }
      targetsInited = true;
    }

    if (st.logs && st.logs.length){
      const last = st.logs[st.logs.length - 1];
      document.getElementById("logLast").textContent = `[${last.ts}] ${last.msg}`;
      const box = document.getElementById("logBox");
      const html = st.logs.map(x => `<div><span class="l-ts">[${x.ts}]</span> <span class="l-${x.lvl}">${esc(x.msg)}</span></div>`).join("");
      if (box.innerHTML !== html){
        box.innerHTML = html;
        box.scrollTop = box.scrollHeight;
      }
    }
  } catch (e){}
}
setInterval(poll, 500);
poll();
</script>
</body>
</html>
"""


def create_aruco_detector():
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_100)
    params = aruco.DetectorParameters() if hasattr(aruco, "DetectorParameters") else aruco.DetectorParameters_create()
    if hasattr(aruco, "ArucoDetector"):
        det = aruco.ArucoDetector(dictionary, params)
        return lambda gray: det.detectMarkers(gray)
    return lambda gray: aruco.detectMarkers(gray, dictionary, parameters=params)


def _detect_aruco_pass(detect_fn, gray, scale: float = 1.0) -> dict:
    src = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC) if scale > 1.0 else gray
    corners, ids, _ = detect_fn(src)
    if ids is None or len(ids) == 0:
        return {}
    out = {}
    for g, mid_val in zip(corners, np.asarray(ids).reshape(-1)):
        mid = int(mid_val)
        if not (1 <= mid <= 6 or 10 <= mid <= 99):
            continue
        pts = np.asarray(g, dtype=np.float32).reshape(4, 2)
        if scale > 1.0:
            pts = (pts + 0.5) / scale - 0.5
        out[mid] = pts
    return out


def detect_aruco_enhanced(detect_fn, gray, allow_upscale: bool = False) -> dict:
    """Đọc mã ArUco tốc độ cao (mặc định 1× gốc, KHÔNG phóng to 2×/3× trong luồng stream để chống lag)."""
    found = _detect_aruco_pass(detect_fn, gray, 1.0)
    if allow_upscale and not any(10 <= mid <= 99 for mid in found):
        k = 3.0 if gray.shape[1] <= 400 else 2.0
        up = _detect_aruco_pass(detect_fn, gray, k)
        for mid, pts in up.items():
            if mid not in found:
                found[mid] = pts
    return found


def estimate_aruco_dist_cm(mid: int, corners_4x2, w: int, h: int, f_norm: float = ARUCO_CAM2_F):
    """Ước lượng khoảng cách (cm) từ CAM #2 tới tâm mã bằng solvePnP (SOLVEPNP_IPPE_SQUARE)."""
    half = (ARUCO_TREE_CM if mid <= 6 else ARUCO_FRUIT_CM) * 0.5
    obj_pts = np.array([[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]], dtype=np.float32)
    cam_mat = np.array([[f_norm * w, 0.0, (w - 1) * 0.5], [0.0, f_norm * w, (h - 1) * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    try:
        ok, _, tvec = cv2.solvePnP(obj_pts, np.asarray(corners_4x2, dtype=np.float32), cam_mat, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if ok:
            return round(float(np.linalg.norm(tvec)), 1)
    except cv2.error:
        pass
    return None


class ArucoStabilityFilter:
    """Chống đọc nhầm: chỉ công nhận mã khi xuất hiện >= 3 trong 5 khung gần nhất."""

    def __init__(self, maxlen: int = 5, min_hits: int = 3):
        self.window = collections.deque(maxlen=maxlen)
        self.min_hits = min_hits
        self.confirmed_counts = {}
        self.active = set()

    def update(self, ids) -> list:
        cur = set(int(i) for i in ids)
        self.window.append(cur)
        cnt = collections.Counter(i for s in self.window for i in s)
        stable = {i for i, n in cnt.items() if n >= self.min_hits}
        newly = sorted(stable - self.active)
        self.active = stable
        for i in newly:
            self.confirmed_counts[i] = self.confirmed_counts.get(i, 0) + 1
        return newly

    def clear(self):
        self.window.clear()
        self.confirmed_counts.clear()
        self.active.clear()


def make_placeholder_jpeg(title: str, subtitle: str) -> bytes:
    img = np.full((360, 480, 3), (22, 14, 9), dtype=np.uint8)
    cv2.rectangle(img, (18, 18), (462, 342), (72, 48, 32), 1)
    cv2.putText(img, title, (36, 168), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (248, 189, 56), 2, cv2.LINE_AA)
    cv2.putText(img, subtitle, (36, 204), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (184, 163, 148), 1, cv2.LINE_AA)
    _, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
    return buf.tobytes()


def fmt_mmss(sec: float) -> str:
    sec = max(0, int(sec))
    return f"{sec // 60:02d}:{sec % 60:02d}"


class RobotHub:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.alive = True   # Thread keep-alive flag

        self.master_ip = args.master
        self.master_port = DEFAULT_CMD_PORT
        self.cam1_ip = args.cam1
        self.cam2_ip = args.cam2

        now = time.time()
        self.master_seen = now if args.master else 0.0
        self.cam1_seen = now if args.cam1 else 0.0
        self.cam2_seen = now if args.cam2 else 0.0

        # Master (2 bánh BTS7960)
        self.left = 0
        self.right = 0
        self.en = None
        self.rssi = None

        # Slave (6 servo PCA9685)
        self.slave_seen = 0.0
        self.slave_state = "IDLE"
        self.slave_pca = "--"
        self.slave_pose = list(HOME_POSE)
        self.pose_seq = 0
        self.arm_busy = False
        self.arm_busy_since = 0.0
        self.arm_expected_done = ""
        self.user_ping_until = 0.0
        self.last_auto_ping = 0.0

        # Servo 25kg (CH1) thermal & jam/limit-risk monitoring (software estimator)
        self.servos_powered = False
        self.ch1_on_sec = 0.0
        self.ch1_total_sec = 0.0
        self.ch1_heavy_sec = 0.0
        self.ch1_heat = 0.0
        self.ch2_heat = 0.0
        self.ch5_hold_since = 0.0
        self.ch5_cool_warn_until = 0.0
        self.cool_after_home = False
        self.last_health_tick = time.time()
        self.last_health_level = "ok"

        # Chế độ & trạng thái chạy
        self.mode = "MANUAL"         # MANUAL | SEMI-AUTO | FULL-AUTO
        self.running = False         # Chỉ chạy khi bấm BẮT ĐẦU
        self.auto_phase = "IDLE"     # IDLE | PREPARE | MANUAL_RUN | SEARCH_TREE | VERIFY_FRUIT | PICKING | NEXT_TREE | DONE
        self.prepare_since = 0.0
        self.mission_elapsed = 0.0
        self.run_started_at = 0.0

        self.auto_speed = 95
        self.active_tree = None
        self.verify_since = 0.0
        self.next_tree_until = 0.0
        self.visited_trees = set()
        self.counts = {"xoai": 0, "bi_ngo": 0, "hong": 0}
        self.pending_pick_cls = ""

        # AI / Camera
        self.target = "all"
        self.estop_active = False
        self.flash_on = False
        self.model_name = "Chưa nạp"
        self.model_lock = threading.Lock()
        self.model_switching = False
        self.available_models = []
        self.current_model_path = ""
        self.cam1_fps = 0.0
        self.cam2_fps = 0.0
        self.cam1_det_count = 0
        self.cam1_best = ""
        self.cam1_best_cls = ""
        self.cam1_best_time = 0.0
        self.cam1_flip180 = True  # CAM #1 gắn ngược trên ngàm kẹp CH5
        self.cam1_best_box = None # (cls, conf, cx_n, cy_n, bw_n, bh_n, dist_cm)
        self.vision_pick_active = False
        self.vision_pick_stop = threading.Event()
        self.vision_pick_stage = ""
        self.pose_cond = threading.Condition(self.lock)
        self.yolo_cond = threading.Condition(self.lock)
        self.done_events = set()
        self.arm_cut_flag = False
        self.fw_v2 = False
        self.last_fw_probe = 0.0
        self.arm_homed = False
        self.arm_err_home = False
        self.cam1_raw_time = 0.0
        self.yolo_history = collections.deque(maxlen=40)
        self.vision_calib = load_vision_calib()
        self.vp_arm_speed = 10
        self.vp_approach_mms = 6
        self.vp_max_retries = 3
        self.vp_depth_bias = 0.0
        self.vp_height_bias = 0.0
        self.vp_conf = 0.42
        self.vp_persist = True
        self.vp_anti_blind = True
        self.vp_auto_size = True
        self.vp_attempt = 0
        self.vp_run_id = 0
        self.vp_thread = None
        self.vp_target_info = ""
        self.vp_calibrating = False
        self.last_tree_id = None
        self.last_tree_seen = 0.0
        self.stable_hits = 0
        self.last_pick_time = 0.0
        self.aruco_filter = ArucoStabilityFilter()
        self.cam2_mirror = False
        self.cam2_mirror_hits = 0
        self.cam2_active_codes = []
        self.cam2_seen_codes = []
        self.cam2_frame_idx = 0

        self.cam1_raw = None
        self.cam1_raw_seq = 0
        self.cam1_seq = 0
        self.cam2_seq = 0
        self.cam1_cond = threading.Condition(self.lock)
        self.cam2_cond = threading.Condition(self.lock)
        self.yolo_dets = []
        self.yolo_best = None
        self.yolo_shape = (240, 320)
        self.cam1_jpeg = make_placeholder_jpeg("Camera 1 (Soi trai cay)", "Dang cho ket noi Hotspot...")
        self.cam2_jpeg = make_placeholder_jpeg("Camera 2 (Doc ma cay)", "Dang cho ket noi Hotspot...")
        self.logs = collections.deque(maxlen=120)

        self.snap_dir = Path(__file__).resolve().parent.parent / "vision_ai" / "snapshots"
        self.snap_dir.mkdir(parents=True, exist_ok=True)

        self.model = None
        self._discover_models(args.model)
        if not args.no_yolo:
            if self.available_models:
                first_path, first_lbl = self.available_models[0]
                self._load_model(first_path, first_lbl)
            else:
                self.add_log("warn", "Không tìm thấy file model YOLO (best_v5.pt hoặc best.pt)!")

        self.detect_aruco = create_aruco_detector()
        self.cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cmd_sock.bind(("", 0))
        self.http_session = requests.Session()
        self.add_log("info", "Trung tâm điều khiển sẵn sàng. Chọn chế độ rồi bấm BẮT ĐẦU.")

    def _discover_models(self, cli_model: str):
        base_dir = Path(__file__).resolve().parent
        candidates = []
        if cli_model:
            p_cli = Path(cli_model)
            lbl = "AI V5" if "v5" in p_cli.name.lower() else ("AI V4" if p_cli.name.lower() == "best.pt" else p_cli.stem)
            candidates.append((p_cli, lbl))
        # Mặc định ưu tiên AI V4 ổn định; AI V5 chỉ nạp khi bấm nút chuyển model
        candidates.append((base_dir.parent / "vision_ai" / "runs" / "detect" / "fruit_3class" / "weights" / "best.pt", "AI V4"))
        candidates.append((base_dir / "best_v5.pt", "AI V5"))
        seen_resolved = set()
        self.available_models = []
        for p, lbl in candidates:
            try:
                rp = str(p.resolve())
            except OSError:
                continue
            if p.exists() and rp not in seen_resolved:
                seen_resolved.add(rp)
                self.available_models.append((rp, lbl))

    def _load_model(self, path_str: str, label: str):
        self.add_log("info", f"Đang nạp {label}: {Path(path_str).name}…")
        try:
            m = YOLO(path_str)
            m.predict(np.zeros((240, 320, 3), dtype=np.uint8), imgsz=self.args.imgsz, iou=0.5, agnostic_nms=True, verbose=False)
            with self.model_lock:
                self.model = m
            with self.lock:
                self.current_model_path = path_str
                self.model_name = f"{label} ({self.args.imgsz})"
            self.add_log("ok", f"Sẵn sàng {label}: {Path(path_str).name}")
            return True
        except Exception as exc:
            self.add_log("err", f"Lỗi nạp model {Path(path_str).name}: {exc}")
            return False

    def switch_model(self) -> dict:
        with self.lock:
            if self.vision_pick_active:
                return {"ok": False, "reason": "Đang chạy Auto CAM 1 — dừng trước khi đổi AI!"}
            if self.model_switching:
                return {"ok": False, "reason": "Đang đổi model AI…"}
            if len(self.available_models) < 2:
                return {"ok": False, "reason": "Chỉ tìm thấy 1 file AI (cần cả best_v5.pt và best.pt)."}
            cur_p = self.current_model_path
            nxt_path, nxt_lbl = next((x for x in self.available_models if x[0] != cur_p), self.available_models[0])
            self.model_switching = True

        def _do():
            try:
                self._load_model(nxt_path, nxt_lbl)
            finally:
                with self.lock:
                    self.model_switching = False

        threading.Thread(target=_do, daemon=True).start()
        return {"ok": True, "next": nxt_lbl}

    def add_log(self, lvl: str, msg: str):
        ts = time.strftime("%H:%M:%S")
        with self.lock:
            self.logs.append({"ts": ts, "lvl": lvl, "msg": msg})
        print(f"[{ts}] [{lvl.upper()}] {msg}")

    # ---------- READINESS & TIMER HELPERS ----------
    def _readiness_locked(self, now: float, mode: str) -> dict:
        req = set(REQUIRED.get(mode, []))
        c1_on = (now - self.cam1_seen) < 4.0 and bool(self.cam1_ip)
        c2_on = (now - self.cam2_seen) < 4.0 and bool(self.cam2_ip)
        m_on = (now - self.master_seen) < 4.0 and bool(self.master_ip)
        s_on = self.slave_seen > 0.0 and (now - self.slave_seen) < 12.0
        return {
            "laptop": {
                "key": "laptop",
                "name": "Laptop AI (YOLO V4)",
                "sub": self.model_name if self.model is not None else "Chưa nạp",
                "online": self.model is not None,
                "required": "laptop" in req,
            },
            "cam1": {
                "key": "cam1",
                "name": "CAM #1 – Soi trái cây",
                "sub": self.cam1_ip if c1_on else "Chưa kết nối",
                "online": c1_on,
                "required": "cam1" in req,
            },
            "cam2": {
                "key": "cam2",
                "name": "CAM #2 – Đọc mã cây",
                "sub": self.cam2_ip if c2_on else "Chưa kết nối",
                "online": c2_on,
                "required": "cam2" in req,
            },
            "master": {
                "key": "master",
                "name": "S3 #1 – Bánh xe & Cánh tay",
                "sub": f"{self.master_ip} · PCA: {self.slave_pca}" if m_on else "Chưa kết nối",
                "online": m_on,
                "required": "master" in req,
            },
            "slave": {
                "key": "slave",
                "name": "PCA9685 (trên S3 #1)",
                "sub": f"PCA: {self.slave_pca}" if (s_on or m_on) else "Chưa kết nối",
                "online": s_on or (m_on and self.slave_pca == "OK"),
                "required": False,
            },
        }

    def readiness(self, now: float) -> dict:
        with self.lock:
            return self._readiness_locked(now, self.mode)

    def _missing_locked(self, mode: str, now: float) -> list:
        r = self._readiness_locked(now, mode)
        return [r[k]["name"] for k in ("laptop", "cam1", "cam2", "master") if r[k]["required"] and not r[k]["online"]]

    def missing_for(self, mode: str, now: float) -> list:
        with self.lock:
            return self._missing_locked(mode, now)

    def _mission_sec_locked(self, now: float) -> float:
        return self.mission_elapsed + ((now - self.run_started_at) if self.running else 0.0)

    def mission_sec(self, now: float) -> float:
        with self.lock:
            return self._mission_sec_locked(now)

    def _target_phase(self, mode: str) -> str:
        return "MANUAL_RUN" if mode == "MANUAL" else "SEARCH_TREE"

    # ---------- NETWORK HELPERS ----------
    def send_udp_raw(self, cmd: str) -> bool:
        with self.lock:
            ip, port = self.master_ip, self.master_port
        if not ip:
            return False
        try:
            self.cmd_sock.sendto(cmd.encode("utf-8"), (ip, port))
            return True
        except OSError:
            return False

    def send_http_cmd_bg(self, cmd: str):
        with self.lock:
            ip = self.master_ip
        if not ip:
            return
        def _do():
            try:
                requests.get(f"http://{ip}/cmd", params={"c": cmd}, timeout=0.7)
            except requests.RequestException:
                pass
        threading.Thread(target=_do, daemon=True).start()

    # ---------- RUN CONTROL ----------
    def select_mode(self, mode: str):
        if mode not in MODE_LABEL:
            return
        with self.lock:
            if self.running:
                is_run = True
            else:
                is_run = False
                self.mode = mode
                self.auto_phase = "IDLE"
        if is_run:
            self.add_log("warn", "Đang chạy – bấm DỪNG trước khi đổi chế độ")
        else:
            self.add_log("info", f"Đã chọn chế độ: {MODE_LABEL[mode]}")

    def start_run(self, allow_missing: bool = False) -> dict:
        now = time.time()
        with self.lock:
            if self.estop_active:
                return {"ok": False, "reason": "Đang dừng khẩn cấp – bấm Mở khóa trước"}
            if self.running:
                return {"ok": True}
            missing = self._missing_locked(self.mode, now)
            if missing and not allow_missing:
                return {"ok": False, "missing": missing}
            r = self._readiness_locked(now, self.mode)
            slave_online = r["slave"]["online"]
            self.running = True
            self.run_started_at = now
            self.stable_hits = 0
            self.active_tree = None
            self.arm_busy = False
            self.arm_expected_done = ""
            mode = self.mode
            if slave_online:
                self.auto_phase = "PREPARE"
                self.prepare_since = now
            else:
                self.auto_phase = self._target_phase(mode)

        if slave_online:
            self.send_arm("START", internal=True)
        else:
            self.add_log("warn", "S3 #2 chưa phản hồi – bỏ qua bước đưa tay về HOME")
        self.add_log("ok", f"▶ BẮT ĐẦU – chế độ {MODE_LABEL[mode]}")
        return {"ok": True}

    def stop_run(self):
        self.stop_vision_pick()
        now = time.time()
        with self.lock:
            if self.running:
                self.mission_elapsed += now - self.run_started_at
            self.running = False
            self.auto_phase = "IDLE"
        self.stop_wheels()
        self.add_log("warn", "■ ĐÃ DỪNG (cánh tay hoàn thành động tác đang dở rồi đứng yên)")

    def estop(self):
        self.stop_vision_pick()
        now = time.time()
        with self.lock:
            if self.running:
                self.mission_elapsed += now - self.run_started_at
            self.estop_active = True
            self.running = False
            self.auto_phase = "IDLE"
            self.arm_busy = False
            self.arm_expected_done = ""
            self.pending_pick_cls = ""
            self.slave_state = "ESTOP"
            self.left = 0
            self.right = 0
            self.en = False
            self.servos_powered = False
            self.ch1_on_sec = 0.0
            self.ch1_heavy_sec = 0.0
            self.ch5_hold_since = 0.0
            self.cool_after_home = False
        for d in (0.0, 0.025, 0.055):
            if d > 0:
                time.sleep(d)
            self.send_udp_raw("ESTOP")
        self.send_http_cmd_bg("ESTOP")
        self.add_log("err", "■ DỪNG KHẨN CẤP! Đã ngắt 2 motor BTS7960 và 6 servo PCA9685")

    def clear_estop(self):
        with self.lock:
            self.estop_active = False
            self.slave_state = "IDLE"
        self.add_log("ok", "Đã mở khóa E-STOP – sẵn sàng hoạt động")

    def reset_mission(self):
        with self.lock:
            if self.running:
                return
            self.visited_trees.clear()
            self.counts = {"xoai": 0, "bi_ngo": 0, "hong": 0}
            self.active_tree = None
            self.mission_elapsed = 0.0
            self.auto_phase = "IDLE"
            self.ch1_total_sec = 0.0
            self.ch1_on_sec = 0.0
            self.ch1_heavy_sec = 0.0
            self.ch1_heat = 0.0
            self.ch2_heat = 0.0
        self.add_log("info", "Đã làm lại từ đầu (reset cây T1–T6 & sản lượng)")

    # ---------- DRIVE & ARM ----------
    def _drive_raw(self, left: int, right: int):
        with self.lock:
            if self.estop_active:
                return
            self.left = max(-255, min(255, int(left)))
            self.right = max(-255, min(255, int(right)))
            l, r = self.left, self.right
        self.send_udp_raw(f"DRIVE:{l},{r}")

    def manual_drive(self, left: int, right: int):
        with self.lock:
            if not self.running or self.estop_active:
                return
            if self.mode == "FULL-AUTO":
                return
            if self.mode == "SEMI-AUTO" and self.arm_busy:
                return
        self._drive_raw(left, right)

    def stop_wheels(self):
        with self.lock:
            self.left = 0
            self.right = 0
            arm_moving = self.arm_busy or self.vision_pick_active
        # Khi tay đang quay, firmware coi STOP là E-STOP -> dùng DRIVE:0,0 để chỉ dừng bánh!
        self.send_udp_raw("DRIVE:0,0" if arm_moving else "STOP")

    def send_arm(self, cmd: str, picked_cls: str = "", internal: bool = False):
        cmd_u = cmd.strip().upper()
        if cmd_u in ("S", "STOP", "ESTOP"):
            self.estop()
            return
        now = time.time()
        with self.lock:
            if not internal and cmd_u not in ("?", "PING", "OFF"):
                if not self.running or self.mode != "MANUAL":
                    blocked = True
                else:
                    blocked = False
            else:
                blocked = False
            if blocked:
                pass
            elif self.estop_active and cmd_u not in ("?", "PING", "OFF"):
                return
            else:
                if cmd_u == "OFF":
                    self.cool_after_home = False
                if cmd_u == "PING" and not internal:
                    self.user_ping_until = now + 2.5
                if cmd_u in ("AUTO", "AUTO_LOW"):
                    self.left = 0
                    self.right = 0
                    self.arm_busy = True
                    self.arm_busy_since = now
                    self.arm_expected_done = f"DONE:{cmd_u}"
                    self.pending_pick_cls = picked_cls
                    self.servos_powered = True
                elif cmd_u in ("PICK", "PICK_LOW", "CARRY", "DROP", "HOME", "START"):
                    self.arm_busy = True
                    self.arm_busy_since = now
                    self.arm_expected_done = "DONE:HOME" if cmd_u == "START" else f"DONE:{cmd_u}"
                    self.servos_powered = True
                elif cmd_u.startswith("J"):
                    self.servos_powered = True
                    m_j = re.match(r"^J\s*(\d+)\s+(\d+)", cmd_u)
                    if m_j and int(m_j.group(1)) == 5:
                        self.ch5_hold_since = now if int(m_j.group(2)) > 115 else 0.0
        if blocked:
            self.add_log("warn", "Chỉ điều khiển cánh tay bằng tay ở chế độ Điều khiển tay khi đang chạy")
            return
        if cmd_u in ("AUTO", "AUTO_LOW"):
            self.send_udp_raw("STOP")
        ok = self.send_udp_raw(f"ARM:{cmd_u}")
        if ok:
            if not (internal and cmd_u == "PING"):
                self.add_log("tx", f"ARM -> {cmd_u}")
        elif not internal:
            self.add_log("warn", "Chưa thấy IP S3 #1 MASTER!")

    def arm_cool(self):
        with self.lock:
            if self.estop_active:
                return
            powered = self.servos_powered
            p = list(self.slave_pose)
            upright = (abs(p[1] - 97) <= 8 and abs(p[2] - 90) <= 8 and abs(p[3] - 95) <= 10)
            if not powered or upright:
                self.cool_after_home = False
            else:
                self.cool_after_home = True
        if not powered:
            self.send_arm("OFF", internal=True)
            self.add_log("info", "❄ Đã gửi lệnh ngắt servo cho mát")
        elif upright:
            self.send_arm("OFF", internal=True)
            self.add_log("ok", "❄ Đã ngắt servo cho mát (tay đã ở thẳng đứng)")
        else:
            self.send_arm("HOME", internal=True)
            self.add_log("info", "❄ Đang thu tay thẳng về HOME rồi tự ngắt servo cho mát…")

    # ---------- EYE-IN-HAND AUTO PICK (HYBRID: 3D ANTI + CHẬM & DÒ LẠI THÔNG MINH) ----------
    def stop_vision_pick(self):
        with self.lock:
            self.vision_pick_stop.set()
            was_active = self.vision_pick_active
            use_hold = self.fw_v2
            self.vision_pick_active = False
            self.vision_pick_stage = ""
            self.pose_cond.notify_all()
            self.yolo_cond.notify_all()
        if was_active and use_hold:
            self.send_udp_raw("ARM:HOLD")
            time.sleep(0.04)
            self.send_udp_raw("ARM:HOLD")
        if was_active:
            msg = "■ Đã dừng mềm Auto CAM 1 (ARM:HOLD — giữ nguyên lực servo tại chỗ)." if use_hold else "■ Đã dừng mềm Auto CAM 1 (giữ nguyên lực servo). Bấm HOME hoặc Space nếu cần."
            self.add_log("warn", msg)

    def move_all_manual(self, target_pose, speed_dps: int = 25) -> dict:
        with self.lock:
            if not self.running or self.mode != "MANUAL" or self.estop_active:
                return {"ok": False, "reason": "Chỉ dùng khi đang chạy ở chế độ Điều khiển tay."}
            if not isinstance(target_pose, (list, tuple)) or len(target_pose) < 5:
                return {"ok": False, "reason": "Sai định dạng góc."}
            g = [max(JOINT_LIMITS[i][0], min(JOINT_LIMITS[i][1], int(round(float(target_pose[i]))))) for i in range(5)]
            g5 = None
            if len(target_pose) >= 6:
                g5 = max(JOINT_LIMITS[5][0], min(JOINT_LIMITS[5][1], int(round(float(target_pose[5])))))
            v = max(5, min(60, int(round(float(speed_dps)))))
            use_v2 = self.fw_v2
            cur5 = self.slave_pose[5]
            if use_v2:
                self.servos_powered = True
        if use_v2:
            self.send_udp_raw(f"ARM:M {g[0]} {g[1]} {g[2]} {g[3]} {g[4]} {v}")
            self.add_log("tx", f"ARM -> M {g[0]} {g[1]} {g[2]} {g[3]} {g[4]} {v}")
            if g5 is not None and g5 != cur5:
                self.send_arm(f"J5 {g5}", internal=True)
            return {"ok": True, "used_v2": True}
        return {"ok": True, "used_v2": False}

    def forget_vision_auto_size(self) -> dict:
        with self.lock:
            self.vision_calib["auto_measured"] = []
            save_vision_calib(self.vision_calib)
            self.vp_target_info = "Đã xóa dấu tự đo — lần gắp tới sẽ tự đo lại cỡ quả bằng 2 góc nhìn."
            cfg = self._vision_cfg_locked()
        self.add_log("info", "↺ Đã quên cỡ quả tự đo — lần Auto tới sẽ tự đo lại 2 góc nhìn.")
        return {"ok": True, "vision_cfg": cfg}

    def clear_aruco_codes(self):
        with self.lock:
            self.aruco_filter.clear()
            self.cam2_active_codes = []
            self.cam2_seen_codes = []
        self.add_log("info", "CAM2: Đã xóa danh sách mã ArUco đã đọc.")

    def set_vision_config(self, body: dict) -> dict:
        with self.lock:
            if "arm_speed" in body:
                self.vp_arm_speed = max(4, min(60, int(round(float(body["arm_speed"])))))
            if "approach_mms" in body:
                self.vp_approach_mms = max(3, min(35, int(round(float(body["approach_mms"])))))
            if "max_retries" in body:
                self.vp_max_retries = max(1, min(5, int(round(float(body["max_retries"])))))
            if "depth_bias" in body:
                self.vp_depth_bias = max(-3.0, min(3.0, round(float(body["depth_bias"]), 2)))
            if "height_bias" in body:
                self.vp_height_bias = max(-3.0, min(3.0, round(float(body["height_bias"]), 2)))
            if "conf" in body:
                self.vp_conf = max(0.30, min(0.85, round(float(body["conf"]), 2)))
            if "persist" in body:
                self.vp_persist = bool(body["persist"])
            if "anti_blind" in body:
                self.vp_anti_blind = bool(body["anti_blind"])
            if "auto_size" in body:
                self.vp_auto_size = bool(body["auto_size"])
            cfg = self._vision_cfg_locked()
        return {"ok": True, "vision_cfg": cfg}

    def _vision_cfg_locked(self) -> dict:
        return {
            "arm_speed": self.vp_arm_speed,
            "approach_mms": self.vp_approach_mms,
            "max_retries": self.vp_max_retries,
            "depth_bias": self.vp_depth_bias,
            "height_bias": self.vp_height_bias,
            "conf": self.vp_conf,
            "persist": self.vp_persist,
            "anti_blind": self.vp_anti_blind,
            "auto_size": self.vp_auto_size,
            "auto_measured": list(self.vision_calib.get("auto_measured", [])),
            "fw_v2": self.fw_v2,
            "attempt": self.vp_attempt,
            "target_info": self.vp_target_info,
            "diam": dict(self.vision_calib["diam"]),
            "calibrating": self.vp_calibrating,
        }

    def start_vision_calibrate(self, true_dist_cm: float) -> dict:
        now = time.time()
        dist = max(8.0, min(60.0, float(true_dist_cm)))
        with self.lock:
            if self.vision_pick_active:
                return {"ok": False, "reason": "Đang chạy Auto CAM 1 — dừng trước khi dạy cỡ quả!"}
            if self.vp_calibrating:
                return {"ok": False, "reason": "Đang dạy cỡ quả…"}
            if not self.cam1_ip or (now - self.cam1_seen) >= 4.0:
                return {"ok": False, "reason": "Chưa kết nối CAM #1!"}
            if self.model is None:
                return {"ok": False, "reason": "Chưa nạp model YOLO!"}
            self.vp_calibrating = True
            self.vp_target_info = f"Đang đo quả ở {dist:.1f} cm…"
        threading.Thread(target=self._vision_calibrate_worker, args=(dist,), daemon=True).start()
        return {"ok": True}

    def _vision_calibrate_worker(self, true_dist_cm: float):
        try:
            t0 = time.time() + 0.25
            last_t = t0
            samples = []
            while len(samples) < 10 and (time.time() - t0) < 10.0 and self.alive:
                with self.lock:
                    self.yolo_cond.wait(timeout=0.12)
                    fresh = [k for k in self.yolo_history if k[0] > last_t]
                    conf_thr = self.vp_conf
                    target_f = self.target
                    cal = {"fx_norm": self.vision_calib["fx_norm"], "fy_norm": self.vision_calib["fy_norm"], "diam": dict(self.vision_calib["diam"])}
                for ft, dets, w, h in fresh:
                    last_t = ft
                    cands = [d for d in dets if d[1] >= conf_thr and (target_f == "all" or d[0] == target_f)]
                    if cands:
                        best = max(cands, key=lambda d: d[1])
                        z, clipped = fruit_distance_cm(best[0], best[2], w, h, cal)
                        if not clipped:
                            samples.append((best[0], z))
            if len(samples) < 5:
                msg = "Chưa thấy rõ quả trọn khung để dạy — đặt quả giữa hình rồi bấm lại."
                with self.lock:
                    self.vp_target_info = msg
                self.add_log("warn", msg)
                return
            cls_name = collections.Counter(s[0] for s in samples).most_common(1)[0][0]
            z_med = float(np.median([s[1] for s in samples if s[0] == cls_name]))
            with self.lock:
                cur_d = float(self.vision_calib["diam"].get(cls_name, 3.4))
                new_sample = round(cur_d * true_dist_cm / max(1.0, z_med), 3)
                hist = list(self.vision_calib.get("samples", {}).get(cls_name, []))
                hist.append([round(true_dist_cm, 1), new_sample])
                hist = hist[-6:]
                new_d = float(np.median([h[1] for h in hist]))
                if not (1.5 < new_d < 15.0):
                    msg = f"Kết quả vô lý ({new_d:.1f} cm) — kiểm tra lại số cm nhập vào."
                    self.vp_target_info = msg
                    bad = True
                else:
                    bad = False
                    self.vision_calib["diam"][cls_name] = round(new_d, 3)
                    self.vision_calib.setdefault("samples", {})[cls_name] = hist
                    save_vision_calib(self.vision_calib)
                    msg = f"Đã dạy {TARGET_LABEL.get(cls_name, cls_name)}: đo {z_med:.1f} → thật {true_dist_cm:.1f} cm | cỡ={new_d:.2f} cm ({len(hist)} mẫu)"
                    self.vp_target_info = msg
            self.add_log("warn" if bad else "ok", msg)
        finally:
            with self.lock:
                self.vp_calibrating = False

    def reset_vision_calib(self) -> dict:
        with self.lock:
            self.vision_calib = default_vision_calib()
            self.vp_depth_bias = 0.0
            self.vp_height_bias = 0.0
            self.vp_target_info = "Đã khôi phục mặc định (Xoài 4.8 · Hồng 4.5 · Bí 4.8 cm)."
            try:
                if VISION_CALIB_FILE.exists():
                    VISION_CALIB_FILE.unlink()
            except OSError:
                pass
            cfg = self._vision_cfg_locked()
        self.add_log("info", "↺ Đã đặt lại cỡ quả & độ bù Auto CAM 1 về mặc định chuẩn Anti.")
        return {"ok": True, "vision_cfg": cfg}

    def start_vision_pick(self) -> dict:
        now = time.time()
        with self.lock:
            if self.estop_active:
                return {"ok": False, "reason": "Đang E-STOP — bấm Mở khóa trước!"}
            if self.vision_pick_active:
                return {"ok": True}
            if not self.master_ip or (now - self.master_seen) >= 4.0:
                return {"ok": False, "reason": "Chưa kết nối S3 #1 (Master)!"}
            if not self.cam1_ip or (now - self.cam1_seen) >= 4.0:
                return {"ok": False, "reason": "Chưa kết nối CAM #1!"}
            old_t = self.vp_thread
        if old_t is not None and old_t.is_alive():
            old_t.join(timeout=0.35)
        with self.lock:
            if self.vision_pick_active:
                return {"ok": True}
            auto_flipped = False
            if not self.cam1_flip180:
                self.cam1_flip180 = True
                auto_flipped = True
            self.vp_run_id += 1
            my_run_id = self.vp_run_id
            self.vision_pick_active = True
            self.vision_pick_stop.clear()
            self.arm_cut_flag = False
            self.vp_attempt = 0
            self.vision_pick_stage = "Chuẩn bị soi"
            self.vp_target_info = "Đang đưa tay về HOME rồi quét chậm…"
            t = threading.Thread(target=self._vision_pick_worker, args=(my_run_id,), daemon=True)
            self.vp_thread = t
        if auto_flipped:
            self.add_log("info", "Đã tự bật Lật ảnh CAM #1 (180°) để khớp hệ tọa độ 3D!")
        t.start()
        return {"ok": True}

    def _vp_check_abort(self):
        if self.vision_pick_stop.is_set():
            raise _VPStop("Đã dừng mềm Auto CAM 1 (tay đứng yên giữ lực).")
        if self.estop_active or self.arm_cut_flag:
            raise _VPStop("Servo đã bị ngắt an toàn — kiểm tra rồi bấm HOME.")
        if not self.alive:
            raise _VPStop("Đang thoát chương trình.")

    def _vp_sleep(self, sec: float):
        end_t = time.time() + sec
        while time.time() < end_t:
            self._vp_check_abort()
            time.sleep(0.03)

    def _vp_wait_cond(self, cond: threading.Condition, predicate, timeout_s: float) -> bool:
        end_t = time.time() + timeout_s
        with cond:
            while not predicate():
                if self.vision_pick_stop.is_set() or self.estop_active or self.arm_cut_flag or not self.alive:
                    break
                rem = end_t - time.time()
                if rem <= 0:
                    return False
                cond.wait(timeout=min(0.05, rem))
        self._vp_check_abort()
        return True

    def _vp_move_joint(self, ch: int, deg: float, force: bool = False, retries: int = 3):
        lo, hi = JOINT_LIMITS[ch]
        d_i = max(lo, min(hi, int(round(deg))))
        with self.lock:
            cur0 = self.slave_pose[ch]
        if (not force) and abs(d_i - cur0) == 0:
            return
        spd = 90.0 if ch == 5 else 25.0
        for attempt in range(retries + 1):
            self._vp_check_abort()
            with self.lock:
                seq0 = self.pose_seq
                cur = self.slave_pose[ch]
            self.send_arm(f"J{ch} {d_i}", internal=True)
            timeout_s = abs(d_i - cur) / spd + (2.0 if attempt else 1.5)
            ok = self._vp_wait_cond(
                self.pose_cond,
                lambda: self.pose_seq > seq0 and abs(self.slave_pose[ch] - d_i) <= 1,
                timeout_s,
            )
            if ok:
                return
            if attempt < retries:
                self.add_log("warn", f"Chưa nhận phản hồi POSE cho J{ch} {d_i}, gửi lại ({attempt + 2}/{retries + 1})…")
        raise _VPStop(f"Mạch không xác nhận khớp CH{ch} → {d_i}° (kiểm tra WiFi / nguồn servo).")

    def _vp_wait_arm_cmd(self, cmd_name: str, timeout_s: float):
        with self.lock:
            self.done_events.discard(cmd_name)
            started_closed = (self.slave_pose[5] > 120)
            seq_last = self.pose_seq
        self.send_arm(cmd_name, internal=True)
        end_t = time.time() + timeout_s
        while time.time() < end_t:
            self._vp_check_abort()
            got = self._vp_wait_cond(
                self.pose_cond,
                lambda: (cmd_name in self.done_events) or (self.pose_seq > seq_last),
                2.5,
            )
            with self.lock:
                seq_last_now = self.pose_seq
                done = cmd_name in self.done_events
                at_home = all(abs(self.slave_pose[i] - HOME_POSE[i]) <= 1 for i in range(6))
            if got:
                seq_last = seq_last_now
                if done or (cmd_name == "HOME" and at_home) or (cmd_name == "DROP" and started_closed and at_home):
                    return
                self.send_arm(cmd_name, internal=True)
                self._vp_sleep(0.3)
            else:
                self.send_arm("?", internal=True)
                with self.lock:
                    done2 = cmd_name in self.done_events
                    at_home2 = all(abs(self.slave_pose[i] - HOME_POSE[i]) <= 1 for i in range(6))
                if done2 or (cmd_name == "HOME" and at_home2) or (cmd_name == "DROP" and started_closed and at_home2):
                    return
        raise _VPStop(f"Không thấy mạch báo xong {cmd_name} (kiểm tra tay có kẹt không).")

    def _vp_move_all_v2(self, target_pose, speed_dps: float, retries: int = 3):
        """Gửi lệnh ARM:M quay đồng thời 5 khớp CH0..CH4 trên Firmware Bản 2 (tự HOME lại nếu nhận ERR:CAN_HOME)."""
        g = [max(JOINT_LIMITS[i][0], min(JOINT_LIMITS[i][1], int(round(target_pose[i])))) for i in range(5)]
        v = max(5, min(60, int(round(speed_dps))))
        with self.lock:
            if all(abs(self.slave_pose[i] - g[i]) <= 1 for i in range(5)):
                return
        for attempt in range(retries + 1):
            self._vp_check_abort()
            with self.lock:
                seq0 = self.pose_seq
                start = list(self.slave_pose)
                self.arm_err_home = False
                self.servos_powered = True
            max_diff = max(abs(g[i] - start[i]) for i in range(5))
            if max_diff <= 1:
                return
            self.send_udp_raw(f"ARM:M {g[0]} {g[1]} {g[2]} {g[3]} {g[4]} {v}")
            timeout_s = max_diff / float(v) + 2.5
            ok = self._vp_wait_cond(
                self.pose_cond,
                lambda: self.arm_err_home or (self.pose_seq > seq0 and all(abs(self.slave_pose[i] - g[i]) <= 2 for i in range(5))),
                timeout_s,
            )
            with self.lock:
                need_home = self.arm_err_home
                self.arm_err_home = False
            if need_home:
                self.add_log("warn", "FW V2 yêu cầu về HOME trước khi quay ARM:M — tự động đưa tay về HOME…")
                self._vp_wait_arm_cmd("HOME", 25.0)
                continue
            if ok:
                return
            if attempt < retries:
                self.add_log("warn", f"Chưa nhận phản hồi POSE cho ARM:M, gửi lại ({attempt + 2}/{retries + 1})…")
        raise _VPStop(f"Mạch FW V2 không xác nhận lệnh ARM:M {g} (kiểm tra WiFi / nguồn servo).")

    def _vp_move_smooth(self, target_pose, speed_dps: float = None):
        """Phối hợp mượt CH0..CH4: tự dùng ARM:M (5 khớp đồng thời) nếu FW V2, ngược lại fallback vi bước ARM:J."""
        with self.lock:
            use_v2 = self.fw_v2
            start = list(self.slave_pose)
            spd = float(speed_dps if speed_dps is not None else self.vp_arm_speed)
        if use_v2:
            self._vp_move_all_v2(target_pose, max(5.0, min(60.0, spd)))
            return
        spd = max(4.0, min(25.0, spd))
        max_diff = max(abs(int(round(target_pose[i])) - start[i]) for i in range(5))
        if max_diff == 0:
            return
        step_deg = max(1.0, 0.55 * spd)
        t = 0.0
        while t < 1.0:
            t = min(1.0, t + step_deg / max_diff)
            for i in range(5):
                g = int(round(start[i] + (target_pose[i] - start[i]) * t))
                with self.lock:
                    cur_i = self.slave_pose[i]
                if g != cur_i:
                    self._vp_move_joint(i, g)

    def _vp_move_linear(self, ch0_deg: float, xy_from, xy_to, phi_deg: float, grip_deg: int, speed_mms: float = None):
        """Tiến/lùi thẳng trong không gian Descartes (giữ nguyên góc nghiêng phi, KHÔNG chạm CH5!)."""
        dist_cm = math.hypot(xy_to[0] - xy_from[0], xy_to[1] - xy_from[1])
        if dist_cm < 0.05:
            return
        with self.lock:
            use_v2 = self.fw_v2
            spd = float(speed_mms if speed_mms is not None else self.vp_approach_mms)
        if use_v2:
            step_cm = 1.5
            s = 0.0
            while s < dist_cm:
                s_next = min(dist_cm, s + step_cm)
                seg_cm = s_next - s
                s = s_next
                k = s / dist_cm
                xt = xy_from[0] + (xy_to[0] - xy_from[0]) * k
                yt = xy_from[1] + (xy_to[1] - xy_from[1]) * k
                p = ik_exact_for_phi(ch0_deg, xt, yt, phi_deg, grip_deg)
                if p is None:
                    raise _VPUnreachable("Đường tiến/lùi thẳng chạm giới hạn khớp hoặc quá tải.")
                with self.lock:
                    cur = list(self.slave_pose)
                max_jd = max(abs(p[i] - cur[i]) for i in range(5))
                if max_jd <= 1:
                    continue
                seg_t = max(0.05, (seg_cm * 10.0) / max(1.0, spd))
                dps = max(5, min(60, int(round(max_jd / seg_t))))
                self._vp_move_all_v2(p, dps)
            return
        step_cm = max(0.4, min(2.5, spd * 0.16))
        s = 0.0
        while s < dist_cm:
            s = min(dist_cm, s + step_cm)
            k = s / dist_cm
            xt = xy_from[0] + (xy_to[0] - xy_from[0]) * k
            yt = xy_from[1] + (xy_to[1] - xy_from[1]) * k
            p = ik_exact_for_phi(ch0_deg, xt, yt, phi_deg, grip_deg)
            if p is None:
                raise _VPUnreachable("Đường tiến/lùi thẳng chạm giới hạn khớp hoặc quá tải.")
            for i in range(4):
                with self.lock:
                    cur_i = self.slave_pose[i]
                if p[i] != cur_i:
                    self._vp_move_joint(i, p[i])

    def _vp_measure(self, n: int = 5, timeout_s: float = 4.5, near_P=None, radius_cm: float = 10.0, blacklist=(), min_hits: int = None, strict_near: bool = False, require_cls: str = ""):
        """Đo nhiều khung MỚI sau khi tay đứng yên: bỏ phiếu loại quả + lấy trung vị tọa độ 3D."""
        t0 = time.time() + 0.45
        last_t = t0
        seen = 0
        obs = []
        fallback_obs = []
        with self.lock:
            snap_pose = list(self.slave_pose)
            conf_thr = self.vp_conf
            target_f = self.target
            cal = {
                "fx_norm": self.vision_calib["fx_norm"],
                "fy_norm": self.vision_calib["fy_norm"],
                "diam": dict(self.vision_calib["diam"]),
            }
        lock_P = np.array(near_P, dtype=float) if near_P is not None else None
        fb_P = None
        end_t = t0 + timeout_s
        while seen < n and time.time() < end_t:
            self._vp_check_abort()
            with self.lock:
                self.yolo_cond.wait(timeout=0.1)
                fresh = [k for k in self.yolo_history if k[0] > last_t]
            for ft, dets, w, h in fresh[:max(1, n - seen)]:
                last_t = ft
                seen += 1
                cands = []
                fb_cands = []
                for cn, cf, box in dets:
                    if cf < conf_thr:
                        continue
                    if require_cls and cn != require_cls:
                        continue
                    Q, z, clipped = fruit_pos_vehicle(snap_pose, cn, box, w, h, cal)
                    bw = float(box[2] - box[0])
                    bh = max(1.0, float(box[3] - box[1]))
                    if z > 50.0 or ((not clipped) and not (0.55 < (bw / bh) < 1.8)):
                        continue
                    if lock_P is not None:
                        d_err = float(np.linalg.norm(Q - lock_P))
                        if d_err < radius_cm:
                            cands.append((d_err, cn, cf, Q, z, clipped, box, w, h))
                        if (not strict_near) and (target_f == "all" or cn == target_f):
                            fb_cands.append((z + (15.0 if clipped else 0.0), cn, cf, Q, z, clipped, box, w, h))
                    else:
                        if target_f != "all" and cn != target_f:
                            continue
                        if any(float(np.linalg.norm(Q - np.array(b, dtype=float))) <= 7.0 for b in blacklist):
                            continue
                        cands.append((z + (15.0 if clipped else 0.0), cn, cf, Q, z, clipped, box, w, h))
                if cands:
                    _, cn, cf, Q, z, clipped, box, w, h = min(cands, key=lambda x: x[0])
                    if lock_P is None:
                        lock_P = Q
                    u_off = ((box[0] + box[2]) * 0.5) / max(1.0, float(w)) - 0.5
                    v_off = ((box[1] + box[3]) * 0.5) / max(1.0, float(h)) - 0.5
                    obs.append((cn, Q, z, clipped, (u_off, v_off), cf, box, w, h))
                elif fb_cands:
                    _, cn, cf, Q, z, clipped, box, w, h = min(fb_cands, key=lambda x: x[0])
                    if fb_P is None or float(np.linalg.norm(Q - fb_P)) < 14.0:
                        fb_P = Q
                        u_off = ((box[0] + box[2]) * 0.5) / max(1.0, float(w)) - 0.5
                        v_off = ((box[1] + box[3]) * 0.5) / max(1.0, float(h)) - 0.5
                        fallback_obs.append((cn, Q, z, clipped, (u_off, v_off), cf, box, w, h))
                if min_hits is not None and len(obs) >= min_hits and seen >= min_hits:
                    break
            if min_hits is not None and len(obs) >= min_hits and seen >= min_hits:
                break
        if seen == 0:
            raise _VPStop("Không nhận được ảnh mới từ CAM #1 (hoặc YOLO chưa chạy).")
        if (not obs) and (not strict_near) and fallback_obs:
            obs = fallback_obs
        need = min_hits if (min_hits is not None) else max(2, int(math.ceil(0.6 * seen)))
        if len(obs) < need:
            return None
        scores = collections.Counter()
        for o in obs:
            scores[o[0]] += float(o[5])
        total_score = max(1e-6, sum(scores.values()))
        cls_win, win_score = scores.most_common(1)[0]
        kept = [o for o in obs if o[0] == cls_win]
        if len(obs) >= 3 and win_score < 0.60 * total_score:
            self.add_log("warn", f"Chưa chắc loại quả ({win_score / total_score * 100:.0f}% trọng số là {TARGET_LABEL.get(cls_win, cls_win)}), bỏ qua.")
            return None
        if target_f != "all" and cls_win != target_f:
            return None
        uv = np.median([o[4] for o in kept], axis=0)
        box_med = tuple(float(v) for v in np.median([o[6] for o in kept], axis=0))
        w_med = int(round(float(np.median([o[7] for o in kept]))))
        h_med = int(round(float(np.median([o[8] for o in kept]))))
        return {
            "cls": cls_win,
            "P": np.median([o[1] for o in kept], axis=0),
            "z": float(np.median([o[2] for o in kept])),
            "clipped": sum(1 for o in kept if o[3]) * 2 > len(kept),
            "uv_off": (float(uv[0]), float(uv[1])),
            "obs_ref": (snap_pose, cls_win, box_med, w_med, h_med),
        }

    def _vp_scan_for_fruit(self, blacklist=()):
        for tier_idx, tier in enumerate(VP_SCAN_TIERS):
            yaw_list = VP_SCAN_CH0_CENTER_FIRST if tier_idx == 0 else (
                VP_SCAN_CH0_SERP if tier_idx % 2 == 0 else VP_SCAN_CH0_SERP[::-1]
            )
            for yaw in yaw_list:
                self._vp_check_abort()
                with self.lock:
                    self.vision_pick_stage = f"Quét tầng {tier_idx + 1}/{len(VP_SCAN_TIERS)} · Đế {yaw}°"
                    spd = min(22.0, 1.8 * self.vp_arm_speed)
                self._vp_move_smooth([yaw, tier[0], tier[1], tier[2], 5, 105], speed_dps=spd)
                meas = self._vp_measure(n=3, timeout_s=3.0, blacklist=blacklist, min_hits=2)
                if meas is not None:
                    return meas
        return None

    def _vp_center_fruit(self, meas: dict) -> dict:
        for _ in range(3):
            u_off, v_off = meas["uv_off"]
            if abs(u_off) < 0.12 and abs(v_off) < 0.12 and not meas["clipped"]:
                break
            with self.lock:
                self.vision_pick_stage = "Căn giữa quả"
                pose = list(self.slave_pose)
                fx_n = float(self.vision_calib["fx_norm"])
                fy_n = float(self.vision_calib["fy_norm"])
            x_cam, _, _ = cam_pose_in_arm(pose)
            z = max(6.0, float(meas["z"]))
            # Bù đúng cánh tay đòn Eye-in-Hand (đế cách cam ~x_cam, cổ tay cách cam ~13.5cm) để không vọt lố khi gần!
            d_ch0 = -math.degrees(math.atan2(u_off / fx_n * z, max(8.0, x_cam + z)))
            d_ch3 = -math.degrees(math.atan2(v_off / fy_n * z, max(8.0, 13.5 + z)))
            d_ch0 = max(-12.0, min(12.0, d_ch0))
            d_ch3 = max(-10.0, min(10.0, d_ch3))
            nxt = list(pose)
            nxt[0] = max(15, min(165, int(round(pose[0] + d_ch0))))
            nxt[3] = max(20, min(120, int(round(pose[3] + d_ch3))))
            if nxt == pose:
                break
            prev_pose = list(pose)
            self._vp_move_smooth(nxt)
            meas2 = self._vp_measure(n=3, timeout_s=3.5, near_P=meas["P"], radius_cm=16.0, min_hits=2, strict_near=False)
            if meas2 is None:
                # Lỡ trôi mất dấu thì lùi nhẹ về tư thế cũ và GIỮ NGUYÊN quả đã thấy (không bỏ cuộc!)
                self._vp_move_smooth(prev_pose)
                return meas
            meas = meas2
        return meas

    def _vp_auto_measure_size(self, meas: dict) -> dict:
        """Tự đo đường kính thật của quả bằng 2 góc nhìn cách nhau >2.4 cm (chỉ chạy 1 lần mỗi loại quả)."""
        cls_name = meas["cls"]
        with self.lock:
            enabled = bool(self.vp_auto_size)
            done_set = set(self.vision_calib.get("auto_measured", []))
            base_cal = {
                "fx_norm": self.vision_calib["fx_norm"],
                "fy_norm": self.vision_calib["fy_norm"],
                "diam": dict(self.vision_calib["diam"]),
            }
        if (not enabled) or (cls_name in done_set):
            return meas
        lbl_cls = TARGET_LABEL.get(cls_name, cls_name)
        views = []
        P_cur = np.array(meas["P"], dtype=float)
        cur_meas = meas
        if not meas.get("clipped") and meas.get("obs_ref") is not None:
            views.append(meas["obs_ref"])
        else:
            with self.lock:
                cur_p = list(self.slave_pose)
                self.vision_pick_stage = f"Tự đo cỡ {lbl_cls} (1/2)"
            p1 = plan_viewpoint(P_cur, cur_p, ideal_z=15.5)
            if p1 is not None:
                self._vp_move_smooth(p1)
                m1 = self._vp_measure(n=6, timeout_s=4.0, near_P=P_cur, radius_cm=14.0, min_hits=3, require_cls=cls_name)
                if m1 is not None and not m1["clipped"]:
                    views.append(m1["obs_ref"])
                    P_cur = np.array(m1["P"], dtype=float)
                    cur_meas = m1
        if len(views) == 1:
            with self.lock:
                cur_p = list(self.slave_pose)
                self.vision_pick_stage = f"Tự đo cỡ {lbl_cls} (2/2)"
            target_z2 = max(9.5, float(cur_meas["z"]) - 5.0)
            p2 = plan_viewpoint(P_cur, cur_p, ideal_z=target_z2)
            if p2 is None:
                _, _, tip, (_, _, phi3) = fk_arm_points(cur_p)
                for d_step in (-5.0, -4.0, -3.5, 4.0, 3.5):
                    cand = ik_exact_for_phi(cur_p[0], tip[0] + d_step * math.sin(phi3), tip[1] + d_step * math.cos(phi3), math.degrees(phi3), 105)
                    if cand is not None:
                        p2 = cand
                        break
            if p2 is not None:
                self._vp_move_smooth(p2)
                m2 = self._vp_measure(n=6, timeout_s=4.0, near_P=P_cur, radius_cm=14.0, min_hits=3, require_cls=cls_name)
                if m2 is not None and not m2["clipped"]:
                    views.append(m2["obs_ref"])
                    cur_meas = m2
        if len(views) == 2:
            c1 = cam_pose_in_arm(views[0][0])[:2]
            c2 = cam_pose_in_arm(views[1][0])[:2]
            sep = math.hypot(c1[0] - c2[0], c1[1] - c2[1])
            if sep > 2.4:
                d_est, err_cm = solve_fruit_diam_2view(views[0], views[1], base_cal)
                if 2.0 < d_est < 8.5 and err_cm < 2.0:
                    with self.lock:
                        self.vision_calib["diam"][cls_name] = round(d_est, 2)
                        am = set(self.vision_calib.get("auto_measured", []))
                        am.add(cls_name)
                        self.vision_calib["auto_measured"] = sorted(am)
                        save_vision_calib(self.vision_calib)
                        new_cal = {
                            "fx_norm": self.vision_calib["fx_norm"],
                            "fy_norm": self.vision_calib["fy_norm"],
                            "diam": dict(self.vision_calib["diam"]),
                        }
                    P_new, z_new, clip_new = fruit_pos_vehicle(*views[1], new_cal)
                    cur_meas = dict(cur_meas)
                    cur_meas["P"] = P_new
                    cur_meas["z"] = z_new
                    cur_meas["clipped"] = clip_new
                    self.add_log("ok", f"✓ Tự đo 2 góc nhìn {lbl_cls}: cỡ {d_est:.1f} cm (vênh {err_cm:.2f} cm) — đã lưu!")
                    return cur_meas
        self.add_log("info", f"Chưa tự đo được cỡ 2 góc nhìn cho {lbl_cls} — dùng tạm {base_cal['diam'].get(cls_name, 4.5):.1f} cm.")
        return cur_meas

    def _vp_verify_caught(self, P_target, cls_target: str, origin_pose, tag_try: str, origin_obs=None):
        """Kiểm tra 4 góc chống điểm mù (giữ NGUYÊN CH5=170° đóng chặt!) kết hợp IoU 2D + tia 3D trước khi cho phép DROP."""
        with self.lock:
            fast_v = max(16.0, min(60.0 if self.fw_v2 else 24.0, 2.0 * self.vp_arm_speed))
            anti_blind = bool(self.vp_anti_blind)
        base = list(origin_pose)
        base[5] = 170

        p_down = list(base)
        p_down[3] = max(15, base[3] - 12)
        rem_down = 12 - (base[3] - p_down[3])
        if rem_down > 0:
            cand_c2 = min(170, base[2] + rem_down)
            p_try = list(p_down)
            p_try[2] = cand_c2
            kin_d = analyze_arm_pose(p_try, with_fruit=True)
            if kin_d["load1_pct"] < 85.0 and kin_d["load2_pct"] < 85.0 and kin_d["y_tip"] >= -10.0:
                p_down[2] = cand_c2
        p_left = list(base)
        p_left[0] = min(165, base[0] + 12)
        p_right = list(base)
        p_right[0] = max(15, base[0] - 12)

        checks = [
            ("1/4 góc gốc", base, 0.30, 5, 4.0),
            ("2/4 cúi xuống -12°", p_down, 0.0, 4, 3.2),
            ("3/4 liếc trái +12°", p_left, 0.0, 3, 2.8),
            ("4/4 liếc phải -12°", p_right, 0.0, 3, 2.8),
        ]
        for idx, (label, pose_chk, extra_wait, n_fr, t_lim) in enumerate(checks):
            if idx >= 1 and not anti_blind:
                break
            self._vp_check_abort()
            with self.lock:
                self.vision_pick_stage = f"Kiểm tra {label} ({tag_try})"
            self._vp_move_smooth(pose_chk, speed_dps=fast_v)
            if extra_wait > 0.0:
                self._vp_sleep(extra_wait)
            rad = 22.0 if idx == 0 else 13.0
            det = self._vp_measure(
                n=n_fr, timeout_s=t_lim, near_P=P_target, radius_cm=rad,
                min_hits=2, strict_near=True, require_cls=cls_target,
            )
            if det is not None:
                if idx == 0 and origin_obs is not None:
                    same_view, reason = verify_same_fruit_view(
                        origin_obs, det["obs_ref"], P_target, det["P"], base, det["clipped"]
                    )
                    if not same_view and (det["clipped"] or float(np.linalg.norm(det["P"] - P_target)) >= 11.0):
                        self.add_log("info", f"Bỏ qua khung gần ống kính tại góc gốc ({reason}) — nghi quả đang nằm trong kẹp.")
                        det = None
                elif idx >= 1 and det["clipped"] and det["z"] < 7.5:
                    det = None
            if det is not None:
                self.add_log("warn", f"Phát hiện quả vẫn còn trên cây ở bước kiểm tra {label}!")
                return det
            # Làm mới bộ đếm giữ lực CH5=170° giữa chừng để không chạm ngưỡng 30s ở tốc độ chậm
            if idx == 1 and anti_blind:
                self._vp_move_joint(5, 170, force=True, retries=1)
        return None

    def _vision_pick_worker(self, my_run_id: int = None):
        try:
            # Gửi DRIVE:0,0 (KHÔNG gửi STOP vì firmware coi STOP là E-STOP khi tay đang quay!)
            self.send_udp_raw("DRIVE:0,0")
            with self.lock:
                self.vision_pick_stage = "Về HOME"
                self.vp_attempt = 0
            self.add_log("info", "🎯 Auto CAM 1 (Hybrid V4): Ngàm cứng 2 nhịp + Quét 4 góc chống điểm mù!")
            self._vp_wait_arm_cmd("HOME", 25.0)

            while True:
                self._vp_check_abort()
                with self.lock:
                    persist = bool(self.vp_persist)
                meas = self._vp_scan_for_fruit()
                if meas is None:
                    if persist:
                        msg_scan = "Chưa thấy quả ở vòng quét này — tự quét lại tiếp (bấm P để dừng)…"
                        with self.lock:
                            self.vp_target_info = msg_scan
                        self.add_log("warn", msg_scan)
                        continue
                    msg_scan = "Quét hết 5 tầng nhưng chưa thấy quả mục tiêu."
                    with self.lock:
                        self.vp_target_info = msg_scan
                    self.add_log("warn", msg_scan)
                    return

                meas = self._vp_center_fruit(meas)
                with self.lock:
                    origin_see_pose = list(self.slave_pose)
                origin_see_pose[5] = 105

                # TIẾN TỚI NGAY khi thấy quả ở xa (Z > 14.5 cm) — KHÔNG kéo lùi lại!
                for fwd_idx in range(2):
                    if meas["z"] <= 14.5:
                        break
                    with self.lock:
                        cur_p = list(self.slave_pose)
                    fwd_pose = plan_forward_step(meas["P"], cur_p, step_frac=0.55)
                    if fwd_pose is None:
                        break
                    msg_fwd = f"Thấy {TARGET_LABEL.get(meas['cls'], meas['cls'])} ở xa (~{meas['z']:.1f}cm) — tiến tới gần bước {fwd_idx + 1} để đo nét & hái!"
                    with self.lock:
                        self.vision_pick_stage = f"Tiến tới gần ({fwd_idx + 1}/2)"
                        self.vp_target_info = msg_fwd
                    self.add_log("info", msg_fwd)
                    self._vp_move_smooth(fwd_pose)
                    m_fwd = self._vp_measure(n=5, timeout_s=4.0, near_P=meas["P"], radius_cm=14.0, min_hits=2, strict_near=False)
                    if m_fwd is None:
                        self.add_log("warn", "Tiến tới gần nhưng tạm mất khung — vẫn giữ tọa độ trước để ráng vươn gắp!")
                        break
                    meas = m_fwd
                    # Chỉ cập nhật góc gốc nếu vẫn còn đủ xa (>=10cm) và tầm tay <=23cm để không tạo điểm mù
                    with self.lock:
                        cand_origin = list(self.slave_pose)
                    if meas["z"] >= 10.0 and float(fk_arm_points(cand_origin)[2][0]) <= 23.0:
                        origin_see_pose = cand_origin
                        origin_see_pose[5] = 105

                origin_obs = meas.get("obs_ref")
                meas = self._vp_auto_measure_size(meas)
                if meas.get("obs_ref") is not None and all(abs(meas["obs_ref"][0][i] - origin_see_pose[i]) <= 2 for i in range(4)):
                    origin_obs = meas["obs_ref"]

                attempt = 0
                last_delta = 0.0
                prev_attempt_r = 0.0
                while True:
                    self._vp_check_abort()
                    with self.lock:
                        persist = bool(self.vp_persist)
                        max_ret = int(self.vp_max_retries)
                        h1, h2 = float(self.ch1_heat), float(self.ch2_heat)
                    attempt += 1
                    if (not persist) and attempt > max_ret:
                        hint = f"Đã thử {max_ret} lần chưa dính — chỉnh Sâu thêm/Cao thêm hoặc bật Bám quả liên tục."
                        with self.lock:
                            self.vp_target_info = hint
                        self.add_log("warn", hint)
                        return

                    if attempt >= 4 and (h1 >= 85.0 or h2 >= 85.0):
                        msg_cool = f"Servo đang nóng (CH1={h1:.0f}%, CH2={h2:.0f}%) — nghỉ mát 2.5s tại HOME rồi bám tiếp…"
                        with self.lock:
                            self.vision_pick_stage = "Nghỉ mát ngắn 2.5s"
                            self.vp_target_info = msg_cool
                        self.add_log("warn", msg_cool)
                        self._vp_wait_arm_cmd("HOME", 25.0)
                        self._vp_sleep(2.5)

                    with self.lock:
                        self.vp_attempt = attempt
                        db = float(self.vp_depth_bias)
                        hb = float(self.vp_height_bias)

                    if attempt == 1 or last_delta >= 2.0:
                        nd_d, nd_h = 0.0, 0.0
                    else:
                        nd_d, nd_h = VP_RETRY_NUDGES[(attempt - 1) % len(VP_RETRY_NUDGES)]

                    # Giữ sàn tầm với một chiều (KHÔNG tụt lùi khi ảnh bị cắt mép báo Z ngắn hơn thực tế!)
                    P_eff = np.array(meas["P"], dtype=float)
                    az_m, r_m = vehicle_az_r(P_eff)
                    floor_tag = ""
                    if attempt >= 2 and prev_attempt_r > 0.0 and r_m < prev_attempt_r - 0.5:
                        P_eff = arm_to_vehicle(az_m, prev_attempt_r, 0.0, float(P_eff[2]))
                        floor_tag = f" [giữ sàn r={prev_attempt_r:.1f}cm]"
                    cls_name = meas["cls"]
                    total_depth = db + nd_d + VP_JAW_WRAP_CM
                    plan = plan_grasp_straight(P_eff, depth_bias=total_depth, height_bias=hb + nd_h, pre_dist=6.0, allow_clamp=True)
                    if not plan["ok"]:
                        self.add_log("warn", plan["reason"] + " — quét tìm lại góc tiếp cận!")
                        break
                    base_r = float(plan["grasp_xy"][0]) - total_depth * math.sin(math.radians(plan["phi"]))
                    prev_attempt_r = max(prev_attempt_r, base_r)

                    tag_try = f"Thử #{attempt}" if persist else f"Lần {attempt}/{max_ret}"
                    clamp_tag = f" [RÁNG VỚI TỐI ĐA - thiếu {plan['reach_gap_cm']:.1f}cm]" if plan.get("clamped") else ""
                    nudge_tag = f" [mò sâu {nd_d:+.1f}, cao {nd_h:+.1f}]" if (nd_d != 0.0 or nd_h != 0.0) else ""
                    info = (
                        f"{TARGET_LABEL.get(cls_name, cls_name)}: Z={meas['z']:.1f}cm · "
                        f"trước={P_eff[0]:.1f} phải={P_eff[1]:+.1f} cao={P_eff[2]:+.1f}cm · φ={plan['phi']}°"
                        f"{floor_tag}{clamp_tag}{nudge_tag} (CH1={plan['kin']['load1_pct']:.0f}% CH2={plan['kin']['load2_pct']:.0f}%)"
                    )
                    with self.lock:
                        self.vp_target_info = info
                    self.add_log("ok", f"[{tag_try}] {info}")

                    with self.lock:
                        self.vision_pick_stage = f"Tới trước quả ({tag_try})"
                    self._vp_move_smooth(plan["pose_pre"])
                    self._vp_move_joint(5, 105, force=True)

                    # Tinh chỉnh cận cảnh IBVS ngay tại pose_pre trước khi lao vào quả
                    m_pre = self._vp_measure(n=3, timeout_s=2.2, near_P=P_eff, radius_cm=10.0, min_hits=2, strict_near=True)
                    if m_pre is not None:
                        with self.lock:
                            cur_pre = list(self.slave_pose)
                            cal_pre = {"fx_norm": self.vision_calib["fx_norm"], "fy_norm": self.vision_calib["fy_norm"]}
                        d_ch0, d_y = compute_pregrasp_ibvs_delta(cur_pre, m_pre["uv_off"], m_pre["z"], cal_pre)
                        if abs(d_ch0) >= 1.5 or abs(d_y) >= 0.4:
                            az_eff, r_eff = vehicle_az_r(P_eff)
                            P_adj = arm_to_vehicle(az_eff + d_ch0, r_eff, 0.0, float(P_eff[2]))
                            plan_adj = plan_grasp_straight(P_adj, depth_bias=total_depth, height_bias=hb + nd_h + d_y, pre_dist=6.0, allow_clamp=True)
                            if plan_adj["ok"]:
                                plan = plan_adj
                                P_eff = P_adj
                                self.add_log("info", f"Tinh chỉnh cận cảnh tại pose_pre: ΔCH0={d_ch0:+.1f}°, ΔY={d_y:+.2f}cm")
                                self._vp_move_smooth(plan["pose_pre"])

                    with self.lock:
                        self.vision_pick_stage = f"Áp sát thẳng ({tag_try})"
                    try:
                        self._vp_move_linear(plan["ch0"], plan["pre_xy"], plan["grasp_xy"], plan["phi"], 105)
                    except _VPUnreachable:
                        with self.lock:
                            slow_v = max(5.0, float(self.vp_arm_speed) * 0.7)
                        self._vp_move_smooth(plan["pose_grasp"], speed_dps=slow_v)

                    # Ngàm cứng 2 nhịp ép chặt 170° cho quả ôm chắc vào dây thun
                    with self.lock:
                        self.vision_pick_stage = f"Ngàm cứng 170° ({tag_try})"
                    self._vp_sleep(0.20)
                    self._vp_move_joint(5, 170, force=True, retries=3)
                    self._vp_sleep(0.20)
                    self._vp_move_joint(5, 170, force=True, retries=2)
                    self._vp_sleep(0.25)

                    with self.lock:
                        self.vision_pick_stage = f"Rút thẳng ({tag_try})"
                        pull_v = max(12.0, float(self.vp_approach_mms) * 2.0)
                    try:
                        self._vp_move_linear(plan["ch0"], plan["grasp_xy"], plan["pre_xy"], plan["phi"], 170, speed_mms=pull_v)
                    except _VPUnreachable:
                        self._vp_move_smooth(plan["pose_pre"], speed_dps=max(6.0, float(self.vp_arm_speed)))

                    # KIỂM TRA 4 GÓC CHỐNG ĐIỂM MÙ + IoU/TIA 3D (CHƯA VỀ HOME — giữ CH5=170°!)
                    still_there = self._vp_verify_caught(P_eff, cls_name, origin_see_pose, tag_try, origin_obs=origin_obs)

                    if still_there is None:
                        # Làm mới bộ đếm giữ lực CH5=170° (30s) ngay trước khi kéo lên thả rổ!
                        self._vp_move_joint(5, 170, force=True, retries=2)
                        with self.lock:
                            self.vision_pick_stage = "Thả rổ sau"
                            self.vp_target_info = f"✓ Xác nhận 4 góc chống điểm mù: ĐÃ BẮT TRÚNG {TARGET_LABEL.get(cls_name, cls_name)} ({tag_try})!"
                        self.add_log("ok", f"✓ Xác nhận qua 4 góc chống điểm mù: ĐÃ BẮT TRÚNG {TARGET_LABEL.get(cls_name, cls_name)} ({tag_try})! Đưa về thả rổ…")
                        self._vp_wait_arm_cmd("DROP", 40.0)
                        with self.lock:
                            if cls_name in self.counts:
                                self.counts[cls_name] += 1
                        return

                    last_delta = float(np.linalg.norm(still_there["P"] - P_eff))
                    msg_miss = f"↻ {tag_try} chưa dính (phát hiện quả còn trên cây, lệch {last_delta:.1f} cm) — mở kẹp & mò lại tiếp!"
                    with self.lock:
                        self.vp_target_info = msg_miss
                    self.add_log("warn", msg_miss)
                    self._vp_move_joint(5, 105, force=True)
                    meas = still_there
        except _VPStop as exc:
            self.add_log("warn", str(exc))
            with self.lock:
                self.vp_target_info = str(exc)
        except Exception as exc:
            msg = f"Lỗi Auto CAM 1: {type(exc).__name__}: {exc}"
            self.add_log("err", msg)
            with self.lock:
                self.vp_target_info = msg
        finally:
            with self.lock:
                if my_run_id is None or self.vp_run_id == my_run_id:
                    self.vision_pick_active = False
                    self.vision_pick_stage = ""
                    self.vp_attempt = 0

    def toggle_flash(self):
        with self.lock:
            ip = self.cam1_ip
            new_state = not self.flash_on
        if not ip:
            self.add_log("warn", "Chưa thấy IP CAM #1!")
            return
        try:
            r = self.http_session.get(f"http://{ip}/flash", params={"state": "1" if new_state else "0"}, timeout=0.6)
            if r.status_code == 200:
                with self.lock:
                    self.flash_on = new_state
                self.add_log("info", f"Đèn flash CAM #1 -> {'BẬT' if new_state else 'TẮT'}")
        except requests.RequestException:
            self.add_log("warn", "Không điều khiển được đèn flash CAM #1")

    def take_snapshot(self):
        with self.lock:
            raw = self.cam1_raw.copy() if self.cam1_raw is not None else None
        if raw is None:
            self.add_log("warn", "Chưa có khung hình CAM #1 để chụp!")
            return
        p = self.snap_dir / f"snap_{int(time.time() * 1000)}.jpg"
        cv2.imwrite(str(p), raw)
        self.add_log("ok", f"Đã lưu ảnh: {p.name}")

    def parse_slave_line(self, msg: str):
        now = time.time()
        finished_auto = False
        do_auto_off = False
        picked_cls = ""
        suppress_log = False
        with self.lock:
            self.slave_seen = now
            if "PCA=OK" in msg:
                self.slave_pca = "OK"
            elif "PCA=ERR" in msg:
                self.slave_pca = "ERR"

            if msg == "MV:1":
                first_v2 = not self.fw_v2
                self.fw_v2 = True
                if first_v2:
                    pass
                else:
                    suppress_log = True
            elif msg == "ERR:CAN_HOME":
                self.arm_err_home = True
                self.arm_homed = False
                self.pose_cond.notify_all()
            elif msg.startswith("POSE:"):
                m = re.search(r"POSE:(\d+),(\d+),(\d+),(\d+),(\d+),(\d+)", msg)
                if m:
                    self.slave_pose = [int(m.group(i)) for i in range(1, 7)]
                    self.pose_seq += 1
                    if self.slave_pose[5] <= 115:
                        self.ch5_hold_since = 0.0
                    self.pose_cond.notify_all()
            elif msg.startswith("BUSY:"):
                self.slave_state = msg
                self.servos_powered = True
            elif msg.startswith("DONE:"):
                self.slave_state = msg
                self.done_events.add(msg[5:])
                if msg == "DONE:HOME":
                    self.slave_pose = list(HOME_POSE)
                    self.arm_homed = True
                    self.arm_err_home = False
                    self.ch5_hold_since = 0.0
                    self.servos_powered = True
                    if self.cool_after_home:
                        self.cool_after_home = False
                        do_auto_off = True
                elif msg == "DONE:PICK":
                    self.slave_pose = [90, 80, 115, 70, 5, 170]
                    self.servos_powered = True
                    self.ch5_hold_since = now
                elif msg == "DONE:PICK_LOW":
                    self.slave_pose = [90, 80, 170, 65, 5, 170]
                    self.servos_powered = True
                    self.ch5_hold_since = now
                elif msg == "DONE:CARRY":
                    self.slave_pose = [90, 97, 90, 95, 5, 170]
                    self.servos_powered = True
                elif msg == "DONE:DROP":
                    self.slave_pose = list(HOME_POSE)
                    self.servos_powered = True
                    self.ch5_hold_since = 0.0
                elif msg in ("DONE:AUTO", "DONE:AUTO_LOW"):
                    self.servos_powered = False
                    self.ch1_on_sec = 0.0
                    self.ch1_heavy_sec = 0.0
                    self.ch5_hold_since = 0.0
                    self.cool_after_home = False
                if msg == self.arm_expected_done:
                    self.arm_busy = False
                    self.arm_expected_done = ""
                    if msg in ("DONE:AUTO", "DONE:AUTO_LOW"):
                        finished_auto = True
                        picked_cls = self.pending_pick_cls
                        self.pending_pick_cls = ""
                        if picked_cls in self.counts:
                            self.counts[picked_cls] += 1
                        if self.active_tree in (1, 2, 3, 4, 5, 6):
                            self.visited_trees.add(self.active_tree)
                        if self.running:
                            if self.mode == "FULL-AUTO":
                                self.auto_phase = "NEXT_TREE"
                                self.next_tree_until = now + 1.4
                            elif self.mode == "SEMI-AUTO":
                                self.auto_phase = "SEARCH_TREE"
                self.pose_cond.notify_all()
            elif msg == "ESTOP_OK":
                self.slave_state = "ESTOP_OK"
                self.arm_busy = False
                self.arm_expected_done = ""
                self.arm_homed = False
                self.servos_powered = False
                self.ch1_on_sec = 0.0
                self.ch1_heavy_sec = 0.0
                self.ch5_hold_since = 0.0
                self.cool_after_home = False
                self.arm_cut_flag = True
                self.pose_cond.notify_all()
            elif msg == "OFF_OK":
                self.servos_powered = False
                self.ch1_on_sec = 0.0
                self.ch1_heavy_sec = 0.0
                self.ch5_hold_since = 0.0
                self.cool_after_home = False
                if self.arm_expected_done not in ("DONE:AUTO", "DONE:AUTO_LOW"):
                    self.slave_state = "OFF_OK"
                    self.arm_busy = False
                    self.arm_expected_done = ""
                self.pose_cond.notify_all()
            elif msg == "WARN:CH5_COOL":
                self.ch5_hold_since = 0.0
                self.ch5_cool_warn_until = now + 12.0
            elif msg == "COOL:CH5":
                self.ch5_hold_since = 0.0
            elif msg.startswith("SLAVE_READY"):
                self.slave_state = "READY"
                self.arm_homed = False
                self.servos_powered = False
                self.ch1_on_sec = 0.0
                self.ch1_heavy_sec = 0.0
                self.ch5_hold_since = 0.0
                self.cool_after_home = False
                self.arm_cut_flag = True
                self.pose_cond.notify_all()
            elif msg.startswith("PONG"):
                self.slave_state = "ONLINE"
                if now >= self.user_ping_until:
                    suppress_log = True

        if not suppress_log:
            if msg == "MV:1":
                self.add_log("ok", "✓ Phát hiện Firmware S3 Bản 2 (5 khớp đồng thời tới 60°/s + ARM:HOLD)!")
            else:
                lvl = "ok" if ("DONE:" in msg or "READY" in msg or "PONG" in msg) else ("warn" if "ERR" in msg or "WARN" in msg else "info")
                self.add_log(lvl, f"SLAVE: {msg}")
        if do_auto_off:
            self.send_arm("OFF", internal=True)
            self.add_log("ok", "❄ Đã về HOME và tự ngắt servo cho mát!")
        if finished_auto and picked_cls:
            self.add_log("ok", f"Hoàn thành gắp 1 quả {TARGET_LABEL.get(picked_cls, picked_cls)}!")

    # ---------- SERVO THERMAL & JAM ESTIMATOR ----------
    def _update_servo_health_locked(self, now: float):
        dt = max(0.0, min(2.0, now - self.last_health_tick))
        self.last_health_tick = now
        kin = analyze_arm_pose(self.slave_pose, with_fruit=(self.slave_pose[5] > 115))
        if self.servos_powered:
            self.ch1_on_sec += dt
            self.ch1_total_sec += dt
            heavy = (kin["load1_pct"] >= 55.0 or kin["load2_pct"] >= 65.0)
            if heavy:
                self.ch1_heavy_sec += dt
            else:
                self.ch1_heavy_sec = max(0.0, self.ch1_heavy_sec - 0.5 * dt)
            # Mô hình cân bằng nhiệt bậc 1 (I²R tỉ lệ bình phương % mô-men)
            eq1 = min(100.0, 125.0 * (kin["load1_pct"] / 100.0) ** 2 + 4.0)
            eq2 = min(100.0, 125.0 * (kin["load2_pct"] / 100.0) ** 2 + 4.0)
            self.ch1_heat += (eq1 - self.ch1_heat) * min(1.0, dt / 120.0)
            self.ch2_heat += (eq2 - self.ch2_heat) * min(1.0, dt / 90.0)
        else:
            self.ch1_heat = max(0.0, self.ch1_heat - self.ch1_heat * min(1.0, dt / 75.0))
            self.ch2_heat = max(0.0, self.ch2_heat - self.ch2_heat * min(1.0, dt / 75.0))
            self.ch1_heavy_sec = 0.0

    def _compute_servo_health_locked(self, now: float) -> dict:
        kin = analyze_arm_pose(self.slave_pose, with_fruit=(self.slave_pose[5] > 115))
        heavy = self.servos_powered and (kin["load1_pct"] >= 55.0 or kin["load2_pct"] >= 65.0)
        alerts = []
        level = "ok"

        def _escalate(lv: str):
            nonlocal level
            if lv == "crit" or (lv == "warn" and level == "ok"):
                level = lv

        if self.ch1_heat >= 75.0 or (self.servos_powered and kin["load1_pct"] >= 85.0):
            _escalate("crit")
            alerts.append(f"CH1 (25kg) QUÁ TẢI/NÓNG ({kin['tau1']:.1f} kg·cm · {kin['load1_pct']:.0f}%). Bấm Về HOME & Ngắt mát ngay!")
        elif self.ch1_heat >= 55.0 or (self.servos_powered and kin["load1_pct"] >= 70.0):
            _escalate("warn")
            alerts.append(f"CH1 (25kg) tải cao ({kin['tau1']:.1f} kg·cm · {kin['load1_pct']:.0f}%) — nên thu về HOME khi nghỉ.")

        if self.ch2_heat >= 75.0 or (self.servos_powered and kin["load2_pct"] >= 85.0):
            _escalate("crit")
            alerts.append(f"CH2 (Khuỷu MG996R) QUÁ TẢI/NÓNG ({kin['tau2']:.1f} kg·cm · {kin['load2_pct']:.0f}%). Thu khuỷu về 90° ngay!")
        elif self.ch2_heat >= 55.0 or (self.servos_powered and kin["load2_pct"] >= 75.0):
            _escalate("warn")
            alerts.append(f"CH2 (Khuỷu MG996R) đang tải cao ({kin['tau2']:.1f} kg·cm · {kin['load2_pct']:.0f}%).")

        if self.servos_powered and self.ch5_hold_since > 0.0 and (now - self.ch5_hold_since) >= 20.0:
            _escalate("warn")
            alerts.append("CH5 (Kẹp) đang giữ lực >20s (sẽ tự ngắt bảo vệ ở 30s).")
        if now < self.ch5_cool_warn_until:
            _escalate("warn")
            alerts.append("CH5 (Kẹp) vừa tự ngắt bảo vệ quá nhiệt (30s).")

        if self.servos_powered:
            for iss in kin["issues"]:
                if "Quá tải" not in iss and iss not in alerts:
                    _escalate("warn")
                    alerts.append(iss)

        if self.arm_busy:
            thr = 52.0 if self.arm_expected_done in ("DONE:AUTO", "DONE:AUTO_LOW") else 25.0
            if (now - self.arm_busy_since) > thr:
                _escalate("crit")
                alerts.append("Nghi kẹt khớp hoặc S3 #2 mất phản hồi sau lệnh cánh tay!")

        return {
            "powered": self.servos_powered,
            "ch1_on_sec": int(self.ch1_on_sec),
            "ch1_total_sec": int(self.ch1_total_sec),
            "ch1_heavy_sec": int(self.ch1_heavy_sec),
            "ch1_heat": int(round(self.ch1_heat)),
            "ch2_heat": int(round(self.ch2_heat)),
            "tau1": kin["tau1"],
            "tau2": kin["tau2"],
            "load1_pct": kin["load1_pct"],
            "load2_pct": kin["load2_pct"],
            "x_tip": kin["x_tip"],
            "y_tip": kin["y_tip"],
            "heavy": heavy,
            "level": level,
            "alerts": alerts,
        }

    # ---------- AUTO STATE MACHINE ----------
    def auto_loop(self):
        last_drive_tick = 0.0
        while self.alive:
            time.sleep(0.08)
            now = time.time()
            health_log = None
            with self.lock:
                self._update_servo_health_locked(now)
                sh = self._compute_servo_health_locked(now)
                if sh["level"] != self.last_health_level:
                    self.last_health_level = sh["level"]
                    if sh["level"] in ("warn", "crit") and sh["alerts"]:
                        health_log = ("err" if sh["level"] == "crit" else "warn", sh["alerts"][0])
                if self.arm_busy and (now - self.arm_busy_since > 60.0):
                    self.arm_busy = False
                    self.arm_expected_done = ""
                    if self.running and self.mode != "MANUAL":
                        self.auto_phase = "SEARCH_TREE"

                if self.estop_active or not self.running:
                    pass
                else:
                    mode = self.mode
                    phase = self.auto_phase
                    busy = self.arm_busy
                    prep_since = self.prepare_since
                    tid = self.last_tree_id
                    tree_fresh = (tid in (1, 2, 3, 4, 5, 6)) and ((now - self.last_tree_seen) <= 3.0)
                    det_fresh = bool(self.cam1_best_cls) and ((now - self.cam1_best_time) <= 1.0)
                    det_cls = self.cam1_best_cls if det_fresh else ""
                    spd = self.auto_speed
                    visited = set(self.visited_trees)
                is_skip = self.estop_active or not self.running
            if health_log:
                self.add_log(health_log[0], health_log[1])
            if is_skip:
                continue

            if phase == "PREPARE":
                if (not busy) or (now - prep_since > 25.0):
                    with self.lock:
                        self.auto_phase = self._target_phase(mode)
                    self.add_log("ok", "Cánh tay đã ở HOME – bắt đầu")
                continue

            if phase == "MANUAL_RUN":
                continue

            if mode == "SEMI-AUTO":
                if phase == "SEARCH_TREE" and not busy and tree_fresh and det_fresh and (now - self.last_pick_time > 2.5):
                    with self.lock:
                        self.stable_hits += 1
                        hits = self.stable_hits
                        if hits >= 3:
                            self.stable_hits = 0
                            self.last_pick_time = now
                            self.active_tree = tid
                            self.auto_phase = "PICKING"
                    if hits >= 3:
                        self.add_log("ok", f"Bán tự động: T{tid} + {det_cls} -> Dừng & Gắp")
                        self.send_arm("AUTO", picked_cls=det_cls, internal=True)
                else:
                    with self.lock:
                        self.stable_hits = 0
                continue

            # FULL-AUTO
            if len(visited) >= 6:
                with self.lock:
                    self.auto_phase = "DONE"
                    self.mission_elapsed += now - self.run_started_at
                    self.running = False
                self.stop_wheels()
                self.add_log("ok", "🎉 Hoàn thành cả 6 cây T1–T6!")
                continue

            if phase == "SEARCH_TREE":
                if busy:
                    continue
                if tree_fresh and tid not in visited:
                    self.stop_wheels()
                    with self.lock:
                        self.active_tree = tid
                        self.auto_phase = "VERIFY_FRUIT"
                        self.verify_since = now
                        self.stable_hits = 0
                    self.add_log("ok", f"Tự động: Phát hiện cây mới T{tid} -> dừng xe & soi quả")
                elif now - last_drive_tick >= 0.15:
                    last_drive_tick = now
                    self._drive_raw(spd, spd)

            elif phase == "VERIFY_FRUIT":
                if (now - self.verify_since) < 0.55:
                    continue
                if det_fresh:
                    with self.lock:
                        self.stable_hits += 1
                        hits = self.stable_hits
                        cur_t = self.active_tree
                        if hits >= 3:
                            self.auto_phase = "PICKING"
                            self.last_pick_time = now
                            self.stable_hits = 0
                    if hits >= 3:
                        self.add_log("ok", f"Tự động: T{cur_t} có {det_cls} -> Gắp quả!")
                        self.send_arm("AUTO", picked_cls=det_cls, internal=True)
                elif (now - self.verify_since) > 2.8:
                    with self.lock:
                        cur_t = self.active_tree
                        if cur_t in (1, 2, 3, 4, 5, 6):
                            self.visited_trees.add(cur_t)
                        self.auto_phase = "NEXT_TREE"
                        self.next_tree_until = now + 1.3
                    self.add_log("warn", f"Tự động: T{cur_t} không thấy quả mục tiêu -> đi tiếp")

            elif phase == "PICKING":
                pass

            elif phase == "NEXT_TREE":
                if now < self.next_tree_until:
                    if now - last_drive_tick >= 0.15:
                        last_drive_tick = now
                        self._drive_raw(spd, spd)
                else:
                    with self.lock:
                        self.auto_phase = "SEARCH_TREE"
                        self.active_tree = None

    # ---------- BACKGROUND LOOPS (UNCHANGED CORE) ----------
    def beacon_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("", BEACON_PORT))
        except OSError as exc:
            self.add_log("warn", f"Không mở được beacon port {BEACON_PORT}: {exc}")
            return
        sock.settimeout(0.5)
        while self.alive:
            try:
                data, _ = sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            parts = data.decode("utf-8", errors="ignore").strip().split(":")
            now = time.time()
            if parts[0] == "MASTER" and len(parts) >= 2:
                changed = False
                with self.lock:
                    if self.master_ip != parts[1]:
                        self.master_ip = parts[1]
                        changed = True
                    if len(parts) >= 3 and parts[2].isdigit():
                        self.master_port = int(parts[2])
                    self.master_seen = now
                if changed:
                    self.add_log("ok", f"Kết nối S3 #1 MASTER -> {parts[1]}")
            elif parts[0] == "CAM1" and len(parts) >= 2:
                changed = False
                with self.lock:
                    if self.cam1_ip != parts[1]:
                        self.cam1_ip = parts[1]
                        changed = True
                    self.cam1_seen = now
                if changed:
                    self.add_log("ok", f"Kết nối CAM #1 (Fruit) -> {parts[1]}")
            elif parts[0] == "CAM2" and len(parts) >= 2:
                changed = False
                with self.lock:
                    if self.cam2_ip != parts[1]:
                        self.cam2_ip = parts[1]
                        changed = True
                    self.cam2_seen = now
                if changed:
                    self.add_log("ok", f"Kết nối CAM #2 (ArUco) -> {parts[1]}")
        sock.close()

    def udp_reply_loop(self):
        self.cmd_sock.settimeout(0.3)
        while self.alive:
            try:
                data, _ = self.cmd_sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            text = data.decode("utf-8", errors="ignore").strip()
            if text.startswith("SLAVE:"):
                self.parse_slave_line(text[6:].strip())
            elif text.startswith("PONG|"):
                with self.lock:
                    self.master_seen = time.time()
                m_rssi = re.search(r"RSSI=(-?\d+)", text)
                if m_rssi:
                    with self.lock:
                        self.rssi = int(m_rssi.group(1))
                self.add_log("ok", f"MASTER: {text}")

    def master_poll_loop(self):
        s = requests.Session()
        while self.alive:
            now = time.time()
            with self.lock:
                ip = self.master_ip
                idle_ok = bool(ip) and (not self.arm_busy) and (not self.vision_pick_active) and (not self.estop_active)
                do_ping = idle_ok and ((now - self.last_auto_ping) >= 5.0)
                if do_ping:
                    self.last_auto_ping = now
                do_probe_v2 = idle_ok and (not self.fw_v2) and ((now - self.last_fw_probe) >= 4.0)
                if do_probe_v2:
                    self.last_fw_probe = now
            if do_ping:
                self.send_udp_raw("ARM:PING")
            if do_probe_v2:
                self.send_udp_raw("ARM:M?")
            if ip:
                try:
                    r = s.get(f"http://{ip}/status", timeout=0.6)
                    if r.status_code == 200:
                        j = r.json()
                        with self.lock:
                            self.master_seen = time.time()
                            self.rssi = j.get("rssi", self.rssi)
                            self.left = int(j.get("left", 0))
                            self.right = int(j.get("right", 0))
                            self.en = bool(j.get("en", True))
                            if j.get("pca"):
                                self.slave_pca = str(j.get("pca"))
                                self.slave_seen = time.time()
                except Exception:
                    pass
            time.sleep(0.8)

    def _iter_cam_frames(self, ip: str, s: requests.Session):
        """Uu tien MJPEG /stream (port 81) sieu muot; neu firmware cu chua co thi tu fallback ve /capture."""
        try:
            with s.get(f"http://{ip}:81/stream", stream=True, timeout=(1.0, 2.5)) as r:
                if r.status_code == 200:
                    buf = b""
                    for chunk in r.iter_content(chunk_size=16384):
                        if not self.alive:
                            return
                        if not chunk:
                            continue
                        buf += chunk
                        while True:
                            a = buf.find(b"\xff\xd8")
                            b = buf.find(b"\xff\xd9", a + 2) if a != -1 else -1
                            if a != -1 and b != -1:
                                jpg = buf[a:b + 2]
                                buf = buf[b + 2:]
                                frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                                if frame is not None:
                                    yield frame
                            else:
                                if len(buf) > 200000:
                                    buf = b""
                                break
                    return
        except requests.RequestException:
            pass
        # Fallback /capture cho firmware cu
        try:
            r = s.get(f"http://{ip}/capture?t={int(time.time()*1000)}", timeout=1.0)
            if r.status_code == 200:
                frame = cv2.imdecode(np.frombuffer(r.content, dtype=np.uint8), cv2.IMREAD_COLOR)
                if frame is not None:
                    yield frame
        except requests.RequestException:
            pass

    def yolo_loop(self):
        """Chạy YOLOv8 tách riêng khỏi luồng camera để video CAM #1 mượt tối đa (0 khựng khung)."""
        last_seq = 0
        while self.alive:
            if self.model is None:
                time.sleep(0.5)
                continue
            with self.cam1_cond:
                while self.alive and self.cam1_raw_seq == last_seq:
                    self.cam1_cond.wait(timeout=0.3)
                if not self.alive:
                    return
                if self.cam1_raw is None or self.cam1_raw_seq == last_seq:
                    continue
                frame = self.cam1_raw
                frame_time = self.cam1_raw_time
                last_seq = self.cam1_raw_seq
                target_f = self.target
                conf_hud = self.vp_conf
                cal = {
                    "fx_norm": self.vision_calib["fx_norm"],
                    "fy_norm": self.vision_calib["fy_norm"],
                    "diam": dict(self.vision_calib["diam"]),
                }

            pred_conf = min(0.30, conf_hud)
            with self.model_lock:
                cur_model = self.model
                if cur_model is None:
                    continue
                results = cur_model.predict(frame, imgsz=self.args.imgsz, conf=pred_conf, iou=0.5, agnostic_nms=True, verbose=False)
            time.sleep(0.015)  # Nhả CPU/GIL cho luồng stream CAM 1 & CAM 2 mượt tối đa
            h1, w1 = frame.shape[:2]
            raw_dets = []
            dets = []
            for res in results:
                for box in res.boxes:
                    cn = res.names.get(int(box.cls[0]), str(int(box.cls[0])))
                    cf = float(box.conf[0])
                    x1f, y1f, x2f, y2f = box.xyxy[0].tolist()
                    raw_dets.append((cn, cf, (x1f, y1f, x2f, y2f)))
                    if cf >= conf_hud:
                        x1, y1, x2, y2 = int(x1f), int(y1f), int(x2f), int(y2f)
                        dets.append((cn, cf, x1, y1, x2, y2, (x2 - x1) * (y2 - y1)))
            cands = [d for d in dets if target_f == "all" or d[0] == target_f]
            best_det = max(cands, key=lambda d: d[6]) if cands else None
            now = time.time()
            with self.lock:
                self.yolo_history.append((frame_time, raw_dets, w1, h1))
                self.yolo_dets = dets
                self.yolo_best = best_det
                self.yolo_shape = (h1, w1)
                self.cam1_det_count = len(dets)
                self.cam1_best = f"{best_det[0]} {best_det[1]:.2f}" if best_det else ""
                if best_det:
                    cn_b, cf_b, bx1, by1, bx2, by2, _ = best_det
                    cx_n = ((bx1 + bx2) * 0.5) / max(1, w1)
                    cy_n = ((by1 + by2) * 0.5) / max(1, h1)
                    bw_n = (bx2 - bx1) / max(1, w1)
                    bh_n = (by2 - by1) / max(1, h1)
                    dist_cm, clipped_b = fruit_distance_cm(cn_b, (bx1, by1, bx2, by2), w1, h1, cal)
                    self.cam1_best_box = (cn_b, cf_b, cx_n, cy_n, bw_n, bh_n, round(dist_cm, 1), clipped_b)
                    self.cam1_best_cls = cn_b
                    self.cam1_best_time = now
                else:
                    self.cam1_best_box = None
                self.yolo_cond.notify_all()

    def cam1_loop(self):
        s = requests.Session()
        cnt = 0
        t0 = time.perf_counter()
        last_ok = time.time()
        while self.alive:
            with self.lock:
                ip = self.cam1_ip
            if not ip:
                time.sleep(0.25)
                continue
            got_any = False
            for frame in self._iter_cam_frames(ip, s):
                got_any = True
                now = time.time()
                last_ok = now
                if self.cam1_flip180:
                    frame = cv2.rotate(frame, cv2.ROTATE_180)
                vis = cv2.resize(frame, (480, 360))
                # Tâm quang học (xám mờ) & tâm ngắm ngàm kẹp động (xanh lá — bù +2.5cm phải, -3.5cm xuống theo thị sai)
                cv2.line(vis, (232, 180), (248, 180), (140, 140, 140), 1)
                cv2.line(vis, (240, 172), (240, 188), (140, 140, 140), 1)
                with self.lock:
                    self.cam1_raw = frame
                    self.cam1_raw_time = now
                    self.cam1_raw_seq += 1
                    dets = self.yolo_dets
                    best_det = self.yolo_best
                    best_box = self.cam1_best_box
                    box_fresh = (best_box is not None) and ((now - self.cam1_best_time) <= 1.0)
                    yh, yw = self.yolo_shape

                u_t, v_t = gripper_target_uv(best_box[6] if box_fresh else 20.0)
                ax, ay = int(u_t * 480), int(v_t * 360)
                cv2.line(vis, (ax - 14, ay), (ax + 14, ay), (0, 255, 160), 2)
                cv2.line(vis, (ax, ay - 14), (ax, ay + 14), (0, 255, 160), 2)
                cv2.circle(vis, (ax, ay), 4, (0, 255, 160), 1)
                cv2.putText(vis, "GRIP", (min(430, ax + 8), max(16, ay - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 160), 1, cv2.LINE_AA)

                sx, sy = 480.0 / max(1, yw), 360.0 / max(1, yh)
                for d in dets:
                    cn, cf, x1, y1, x2, y2, _ = d
                    col = CLASS_COLORS.get(cn, (0, 230, 118))
                    is_b = (d is best_det)
                    cv2.rectangle(vis, (int(x1 * sx), int(y1 * sy)), (int(x2 * sx), int(y2 * sy)), col, 3 if is_b else 2)
                    clip_tag = " (cat)" if (is_b and box_fresh and len(best_box) > 7 and best_box[7]) else ""
                    extra = f" ~{best_box[6]:.0f}cm{clip_tag}" if (is_b and box_fresh) else ""
                    lbl = f"{cn} {cf:.2f}{extra}" + (" [LOCK]" if is_b else "")
                    cv2.putText(vis, lbl, (int(x1 * sx), max(18, int(y1 * sy) - 6)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.52, col, 2, cv2.LINE_AA)

                cnt += 1
                now_p = time.perf_counter()
                if now_p - t0 >= 1.0:
                    with self.lock:
                        self.cam1_fps = cnt / (now_p - t0)
                    cnt = 0
                    t0 = now_p

                _, buf = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
                with self.cam1_cond:
                    self.cam1_jpeg = buf.tobytes()
                    self.cam1_seen = now
                    self.cam1_seq += 1
                    self.cam1_cond.notify_all()
            if not got_any:
                if time.time() - last_ok > 4.0:
                    with self.cam1_cond:
                        self.cam1_jpeg = make_placeholder_jpeg("Camera 1 (Mat ket noi)", "Dang thu ket noi lai...")
                        self.cam1_fps = 0.0
                        self.cam1_seq += 1
                        self.cam1_cond.notify_all()
                time.sleep(0.15)

    def cam2_loop(self):
        s = requests.Session()
        cnt = 0
        t0 = time.perf_counter()
        last_ok = time.time()
        while self.alive:
            with self.lock:
                ip = self.cam2_ip
            if not ip:
                time.sleep(0.25)
                continue
            got_any = False
            for frame in self._iter_cam_frames(ip, s):
                got_any = True
                now = time.time()
                last_ok = now
                h2, w2 = frame.shape[:2]
                self.cam2_frame_idx += 1
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                found_map = detect_aruco_enhanced(self.detect_aruco, gray, allow_upscale=False)

                vis = cv2.resize(frame, (480, 360))
                dists = {}
                if found_map:
                    sx, sy = 480.0 / max(1, w2), 360.0 / max(1, h2)
                    for mid, pts_raw in sorted(found_map.items()):
                        dist_cm = estimate_aruco_dist_cm(mid, pts_raw, w2, h2)
                        dists[mid] = dist_cm
                        pts = pts_raw.copy()
                        pts[:, 0] *= sx
                        pts[:, 1] *= sy
                        pts_i = pts.astype(int)
                        col = (0, 255, 120) if 1 <= mid <= 6 else (80, 220, 255)
                        cv2.polylines(vis, [pts_i], True, col, 2)
                        cx, cy = int(pts_i[:, 0].mean()), int(pts_i[:, 1].mean())
                        d_str = f" {dist_cm:.0f}cm" if dist_cm is not None else ""
                        txt = (f"T{mid}" if 1 <= mid <= 6 else f"#{mid}") + d_str
                        cv2.putText(vis, txt, (max(4, cx - 22), max(20, cy - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.72, col, 2, cv2.LINE_AA)
                        if 1 <= mid <= 6:
                            with self.lock:
                                self.last_tree_id = mid
                                self.last_tree_seen = now

                newly_confirmed = self.aruco_filter.update(found_map.keys())
                with self.lock:
                    self.cam2_active_codes = sorted(self.aruco_filter.active)
                    self.cam2_seen_codes = sorted(self.aruco_filter.confirmed_counts.keys())
                for mid in newly_confirmed:
                    label_m = f"Cây T{mid}" if mid <= 6 else f"Quả #{mid}"
                    d_val = dists.get(mid)
                    self.add_log("ok", f"CAM2 xác nhận mã: {label_m}" + (f" (~{d_val:.1f} cm)" if d_val is not None else ""))
                    try:
                        write_hdr = not ARUCO_CSV_FILE.exists()
                        with open(ARUCO_CSV_FILE, "a", newline="", encoding="utf-8-sig") as fp:
                            wcsv = csv.writer(fp)
                            if write_hdr:
                                wcsv.writerow(["gio", "ma", "ten", "cach_cm"])
                            wcsv.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), mid, label_m, "" if d_val is None else d_val])
                    except OSError:
                        pass

                cnt += 1
                now_p = time.perf_counter()
                if now_p - t0 >= 1.0:
                    with self.lock:
                        self.cam2_fps = cnt / (now_p - t0)
                    cnt = 0
                    t0 = now_p

                _, buf = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
                with self.cam2_cond:
                    self.cam2_jpeg = buf.tobytes()
                    self.cam2_seen = now
                    self.cam2_seq += 1
                    self.cam2_cond.notify_all()
            if not got_any:
                if time.time() - last_ok > 4.0:
                    with self.cam2_cond:
                        self.cam2_jpeg = make_placeholder_jpeg("Camera 2 (Mat ket noi)", "Dang thu ket noi lai...")
                        self.cam2_fps = 0.0
                        self.cam2_seq += 1
                        self.cam2_cond.notify_all()
                time.sleep(0.15)

    def get_state_dict(self):
        now = time.time()
        with self.lock:
            r_dict = self._readiness_locked(now, self.mode)
            r_list = [r_dict[k] for k in ("laptop", "cam1", "cam2", "master")]
            missing = [x["name"] for x in r_list if x["required"] and not x["online"]]
            msec = self._mission_sec_locked(now)
            label = MODE_LABEL.get(self.mode, self.mode)
            t_lbl = TARGET_LABEL.get(self.target, self.target)
            total = sum(self.counts.values())

            step_map = {"SEARCH_TREE": 1, "VERIFY_FRUIT": 2, "PICKING": 3, "NEXT_TREE": 4}
            phase_step = step_map.get(self.auto_phase, 0)

            if self.estop_active:
                s_lvl = "err"
                s_txt = "ĐÃ DỪNG KHẨN CẤP"
                s_sub = "Đã ngắt 2 motor và 6 servo. Kiểm tra an toàn rồi bấm Mở khóa."
            elif (not self.running) and self.auto_phase == "DONE":
                s_lvl = "ok"
                s_txt = "HOÀN THÀNH NHIỆM VỤ"
                s_sub = f"Đã hái {total} quả · Thời gian {fmt_mmss(msec)}"
            elif not self.running:
                if missing:
                    s_lvl = "warn"
                    s_txt = "CHƯA ĐỦ THIẾT BỊ"
                    s_sub = "Thiếu: " + ", ".join(missing)
                else:
                    s_lvl = "idle"
                    s_txt = "SẴN SÀNG"
                    s_sub = f"Chế độ: {label}. Bấm BẮT ĐẦU để chạy."
            else:
                s_lvl = "run"
                n = self.active_tree or self.last_tree_id or "?"
                if self.auto_phase == "PREPARE":
                    s_txt = "Đang đưa cánh tay về vị trí HOME…"
                elif self.auto_phase == "MANUAL_RUN":
                    s_txt = "Đang điều khiển tay"
                elif self.auto_phase == "SEARCH_TREE":
                    s_txt = "Đang tự chạy tìm cây (T1–T6)" if self.mode == "FULL-AUTO" else "Bạn lái xe – robot chờ thấy cây + quả để tự gắp"
                elif self.auto_phase == "VERIFY_FRUIT":
                    s_txt = f"Đã tới cây T{n} – đang soi quả"
                elif self.auto_phase == "PICKING":
                    pcls = TARGET_LABEL.get(self.pending_pick_cls, self.pending_pick_cls)
                    s_txt = f"Đang gắp quả {pcls} ở cây T{n}".replace("  ", " ")
                elif self.auto_phase == "NEXT_TREE":
                    s_txt = "Đang di chuyển sang cây tiếp theo"
                else:
                    s_txt = f"Đang chạy – {label}"
                s_sub = f"{label} · {fmt_mmss(msec)} · Quả mục tiêu: {t_lbl}"

            return {
                "model_name": self.model_name,
                "model_switching": self.model_switching,
                "available_models_count": len(self.available_models),
                "fw_v2": self.fw_v2,
                "target": self.target,
                "mode": self.mode,
                "mode_label": label,
                "running": self.running,
                "auto_phase": self.auto_phase,
                "phase_step": phase_step,
                "auto_speed": self.auto_speed,
                "estop_active": self.estop_active,
                "mission_sec": msec,
                "readiness": r_list,
                "missing": missing,
                "status_level": s_lvl,
                "status_text": s_txt,
                "status_sub": s_sub,
                "tree_id": self.last_tree_id,
                "tree_fresh": bool(self.last_tree_id and (now - self.last_tree_seen) <= 3.0),
                "active_tree": self.active_tree,
                "visited_trees": sorted(self.visited_trees),
                "counts": dict(self.counts),
                "cam1": {
                    "online": r_dict["cam1"]["online"],
                    "ip": self.cam1_ip,
                    "fps": self.cam1_fps,
                    "det_count": self.cam1_det_count,
                    "best": self.cam1_best,
                    "flash": self.flash_on,
                    "flip180": self.cam1_flip180,
                    "dist_cm": self.cam1_best_box[6] if (self.cam1_best_box is not None and (now - self.cam1_best_time) <= 1.0) else None,
                },
                "vision_pick_active": self.vision_pick_active,
                "vision_pick_stage": self.vision_pick_stage,
                "vision_cfg": self._vision_cfg_locked(),
                "cam2": {
                    "online": r_dict["cam2"]["online"],
                    "ip": self.cam2_ip,
                    "fps": self.cam2_fps,
                    "active_codes": list(self.cam2_active_codes),
                    "seen_codes": list(self.cam2_seen_codes),
                    "mirror": self.cam2_mirror,
                },
                "master": {
                    "online": r_dict["master"]["online"],
                    "ip": self.master_ip,
                    "rssi": self.rssi,
                    "left": self.left,
                    "right": self.right,
                    "en": self.en,
                },
                "slave": {
                    "online": r_dict["slave"]["online"],
                    "state": self.slave_state,
                    "pca": self.slave_pca,
                    "pose": list(self.slave_pose),
                },
                "servo_health": self._compute_servo_health_locked(now),
                "logs": list(self.logs)[-45:],
            }

    def start_threads(self):
        for fn in (self.beacon_loop, self.udp_reply_loop, self.master_poll_loop, self.yolo_loop, self.cam1_loop, self.cam2_loop, self.auto_loop):
            threading.Thread(target=fn, daemon=True).start()


def make_handler(hub: RobotHub, lan_token: str = ""):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _auth_ok(self) -> bool:
            if self.client_address[0] in ("127.0.0.1", "::1"):
                return True
            if not lan_token:
                return False
            qs = parse_qs(urlparse(self.path).query)
            got = qs.get("ma", [""])[0]
            return secrets.compare_digest(got.encode("utf-8"), lan_token.encode("utf-8"))

        def _json(self, obj, code=200):
            data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _stream(self, which: str):
            try:
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            cond = hub.cam1_cond if which == "cam1" else hub.cam2_cond
            last_seq = -1
            try:
                while hub.alive:
                    with cond:
                        cur_seq = hub.cam1_seq if which == "cam1" else hub.cam2_seq
                        if cur_seq == last_seq:
                            cond.wait(timeout=0.5)
                            cur_seq = hub.cam1_seq if which == "cam1" else hub.cam2_seq
                            if cur_seq == last_seq:
                                continue
                        last_seq = cur_seq
                        jpg = hub.cam1_jpeg if which == "cam1" else hub.cam2_jpeg
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass

        def do_GET(self):
            if not self._auth_ok():
                self._json({"error": "Sai mã truy cập LAN"}, 403)
                return
            p = urlparse(self.path).path
            if p == "/" or p == "/index.html":
                raw = DASHBOARD_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
            elif p == "/api/state":
                self._json(hub.get_state_dict())
            elif p == "/stream/cam1":
                self._stream("cam1")
            elif p == "/stream/cam2":
                self._stream("cam2")
            else:
                self._json({"error": "not found"}, 404)

        def do_POST(self):
            if not self._auth_ok():
                self._json({"error": "Sai mã truy cập LAN"}, 403)
                return
            p = urlparse(self.path).path
            length = int(self.headers.get("Content-Length") or 0)
            body = {}
            if length > 0:
                try:
                    body = json.loads(self.rfile.read(length).decode("utf-8"))
                except Exception:
                    body = {}

            if p == "/api/select_mode":
                hub.select_mode(str(body.get("mode", "MANUAL")))
                self._json({"ok": True})
            elif p == "/api/start":
                res = hub.start_run(bool(body.get("allow_missing", False)))
                self._json(res)
            elif p == "/api/stop_run":
                hub.stop_run()
                self._json({"ok": True})
            elif p == "/api/estop":
                hub.estop()
                self._json({"ok": True})
            elif p == "/api/clear_estop":
                hub.clear_estop()
                self._json({"ok": True})
            elif p == "/api/stop":
                hub.stop_wheels()
                self._json({"ok": True})
            elif p == "/api/drive":
                hub.manual_drive(body.get("left", 0), body.get("right", 0))
                self._json({"ok": True})
            elif p == "/api/arm":
                hub.send_arm(str(body.get("cmd", "")))
                self._json({"ok": True})
            elif p == "/api/arm_cool":
                hub.arm_cool()
                self._json({"ok": True})
            elif p == "/api/cam1_flip":
                with hub.lock:
                    hub.cam1_flip180 = not hub.cam1_flip180
                    fl = hub.cam1_flip180
                hub.add_log("info", f"Lật ảnh CAM #1 (180°) -> {'BẬT' if fl else 'TẮT'}")
                self._json({"ok": True, "flip180": fl})
            elif p == "/api/vision_pick":
                if hub.vision_pick_active:
                    hub.stop_vision_pick()
                    self._json({"ok": True, "active": False})
                else:
                    res = hub.start_vision_pick()
                    self._json(res)
            elif p == "/api/vision_config":
                self._json(hub.set_vision_config(body))
            elif p == "/api/vision_calibrate":
                res = hub.start_vision_calibrate(float(body.get("dist_cm", 20.0)))
                self._json(res)
            elif p == "/api/vision_calib_reset":
                self._json(hub.reset_vision_calib())
            elif p == "/api/vision_forget_size":
                self._json(hub.forget_vision_auto_size())
            elif p == "/api/switch_model":
                self._json(hub.switch_model())
            elif p == "/api/clear_aruco":
                hub.clear_aruco_codes()
                self._json({"ok": True})
            elif p == "/api/arm_move_all":
                self._json(hub.move_all_manual(body.get("pose"), body.get("speed", 25)))
            elif p == "/api/auto_speed":
                spd = max(60, min(200, int(body.get("speed", 95))))
                with hub.lock:
                    hub.auto_speed = spd
                hub.add_log("info", f"Tốc độ tự chạy -> {spd}")
                self._json({"ok": True})
            elif p == "/api/reset_mission":
                hub.reset_mission()
                self._json({"ok": True})
            elif p == "/api/toggle_tree":
                tid = int(body.get("id", 0))
                if 1 <= tid <= 6:
                    with hub.lock:
                        if not hub.running:
                            if tid in hub.visited_trees:
                                hub.visited_trees.remove(tid)
                            else:
                                hub.visited_trees.add(tid)
                self._json({"ok": True})
            elif p == "/api/flash":
                hub.toggle_flash()
                self._json({"ok": True})
            elif p == "/api/snapshot":
                hub.take_snapshot()
                self._json({"ok": True})
            elif p == "/api/filter":
                t = str(body.get("target", "all"))
                if t in ("all", "xoai", "bi_ngo", "hong"):
                    with hub.lock:
                        hub.target = t
                    hub.add_log("info", f"Chọn quả cần hái -> {TARGET_LABEL[t]}")
                self._json({"ok": True})
            elif p == "/api/action":
                if body.get("name") == "ping_master":
                    hub.send_udp_raw("PING")
                self._json({"ok": True})
            elif p == "/api/clear_log":
                with hub.lock:
                    hub.logs.clear()
                self._json({"ok": True})
            else:
                self._json({"error": "not found"}, 404)

    return Handler


def main():
    ap = argparse.ArgumentParser(description="Trung Tam Dieu Khien Robot Thu Hoach Thong Minh")
    ap.add_argument("--port", type=int, default=5050, help="Cổng web nội bộ")
    ap.add_argument("--master", default="", help="IP tĩnh S3 #1 (tuỳ chọn)")
    ap.add_argument("--cam1", default="", help="IP tĩnh CAM #1 (tuỳ chọn)")
    ap.add_argument("--cam2", default="", help="IP tĩnh CAM #2 (tuỳ chọn)")
    ap.add_argument("--model", default="", help="Đường dẫn model YOLO (mặc định ưu tiên best.pt V4 ổn định, có nút chuyển sang V5)")
    ap.add_argument("--imgsz", type=int, default=320, help="Kích thước suy luận YOLO (320 nhanh mượt trên CPU, có thể đặt 512)")
    ap.add_argument("--conf", type=float, default=0.45, help="Ngưỡng confidence YOLO")
    ap.add_argument("--dien-thoai", dest="dien_thoai", action="store_true", help="Cho phép điện thoại cùng WiFi truy cập bằng mã bảo mật")
    ap.add_argument("--no-yolo", action="store_true", help="Tắt YOLO để test nhanh")
    ap.add_argument("--no-browser", action="store_true", help="Không tự mở trình duyệt")
    args = ap.parse_args()

    lan_token = secrets.token_urlsafe(6) if args.dien_thoai else ""
    bind_host = "0.0.0.0" if args.dien_thoai else "127.0.0.1"

    hub = RobotHub(args)
    hub.start_threads()

    url = f"http://127.0.0.1:{args.port}"
    srv = ThreadingHTTPServer((bind_host, args.port), make_handler(hub, lan_token=lan_token))
    print(f"\n=======================================================")
    print(f"  TRUNG TAM DIEU KHIEN: {url}")
    if lan_token:
        s_ip = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s_ip.connect(("10.255.255.255", 1))
            print(f"  MO TREN DIEN THOAI:   http://{s_ip.getsockname()[0]}:{args.port}/?ma={lan_token}")
        except OSError:
            print("  (Chua co WiFi LAN de hien link dien thoai)")
        finally:
            s_ip.close()
    print(f"  Nhan Ctrl+C trong PowerShell de tat an toan.")
    print(f"=======================================================\n")

    if not args.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()

    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n[EXIT] Dang gui STOP va dong server...")
    finally:
        hub.alive = False
        hub.stop_wheels()
        srv.server_close()


if __name__ == "__main__":
    main()
