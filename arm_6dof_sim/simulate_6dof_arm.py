"""
Mô phỏng động học 2D (Side View + Top View CH0) cánh tay robot 6DOF thực tế
(theo đúng kích thước IC ĐÂY RỒI 50.5cm tổng / 43cm từ vai & ảnh/video thật của bạn)

Xuất:
  - d:\\Thi robot 1\\arm_6dof_sim\\arm_6dof_pick_place_sim.mp4  (1280x720 @ 30 FPS)
  - d:\\Thi robot 1\\arm_6dof_sim\\sim_keyframes.jpg            (bảng 8 bước)

Chạy:
  py simulate_6dof_arm.py
"""
import math
from pathlib import Path

import cv2
import numpy as np

OUT_DIR = Path(__file__).resolve().parent
VIDEO_OUT = OUT_DIR / "arm_6dof_pick_place_sim.mp4"
STORYBOARD_OUT = OUT_DIR / "sim_keyframes.jpg"

# Kích thước thực tế (cm) khớp thông số 50.5 cm tổng / 43 cm từ vai J1
BASE_Y = 7.5      # tâm khớp vai J1 cách mặt bàn/đế
L1 = 10.5         # J1 (Shoulder) -> J2 (Elbow) : khung đen 2 thanh
L2 = 12.5         # J2 (Elbow)    -> J3 (Wrist) : ống nhôm bạc
L3 = 8.5          # J3 (Wrist)    -> Gripper base (gồm J4 Roll cố định 90°)
L4 = 11.5         # Gripper base  -> Tip (108 mm ~ 11 cm)

W, H = 1280, 720
FPS = 30
CANVAS_W = 860
SCALE = 9.8       # px / cm
ORIGIN_X = 435    # tâm trục X của đế robot trên canvas
ORIGIN_Y = 580    # mặt sàn/đế robot (Y = 0 cm)

# Màu BGR (Dark industrial robotics HUD)
BG_DARK = (18, 14, 11)
SIDE_BG = (24, 19, 15)
GRID_MAIN = (46, 38, 30)
GRID_SUB = (32, 26, 21)
TEXT_LIGHT = (238, 232, 224)
TEXT_MUTED = (162, 148, 132)
CYAN = (248, 189, 56)
GREEN = (94, 197, 34)
YELLOW = (21, 204, 250)
ORANGE = (60, 146, 251)
RED = (68, 68, 239)
PURPLE = (210, 100, 175)
SILVER = (205, 208, 212)
ARM_BLACK = (48, 48, 52)
ARM_EDGE = (128, 128, 135)
CORD_BLUE = (245, 165, 50)
PINE_GREEN = (62, 115, 50)


def w2p(x_cm: float, y_cm: float):
    """Chuyển tọa độ thế giới (cm, +X phải, +Y lên) sang pixel màn hình."""
    return (int(round(ORIGIN_X + x_cm * SCALE)), int(round(ORIGIN_Y - y_cm * SCALE)))


def ease_in_out(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def fk_side(j1: float, j2: float, j3: float):
    """
    Quy ước góc theo video thật của bạn:
      - J1=J2=J3=90° => duỗi thẳng đứng lên trên (+Y).
      - Góc > 90°    => gập sang TRÁI (phía cây thông / hái trái).
      - Góc < 90°    => gập sang PHẢI (phía giỏ chứa sau lưng).
    """
    t1 = math.radians(j1 - 90.0)
    t2 = t1 + math.radians(j2 - 90.0)
    t3 = t2 + math.radians(j3 - 90.0)

    def step(x, y, length, ang_from_up):
        # ang > 0 quay sang trái (-X), ang < 0 quay sang phải (+X)
        return x - length * math.sin(ang_from_up), y + length * math.cos(ang_from_up)

    p0 = (0.0, 0.0)
    p1 = (0.0, BASE_Y)
    p2 = step(p1[0], p1[1], L1, t1)
    p3 = step(p2[0], p2[1], L2, t2)
    p4 = step(p3[0], p3[1], L3, t3)
    p_tip = step(p4[0], p4[1], L4, t3)
    # Điểm tâm kẹp quả (cách gốc ngàm ~8.0 cm)
    p_grasp = step(p4[0], p4[1], 8.0, t3)
    return p0, p1, p2, p3, p4, p_grasp, p_tip, t1, t2, t3


def draw_thick_link(img, pa, pb, half_w_px, fill_col, edge_col, angle_rad=None):
    dx = pb[0] - pa[0]
    dy = pb[1] - pa[1]
    dist = math.hypot(dx, dy)
    if dist < 1:
        return
    nx = -dy / dist * half_w_px
    ny = dx / dist * half_w_px
    pts = np.array([
        [pa[0] + nx, pa[1] + ny],
        [pb[0] + nx, pb[1] + ny],
        [pb[0] - nx, pb[1] - ny],
        [pa[0] - nx, pa[1] - ny],
    ], dtype=np.int32)
    cv2.fillConvexPoly(img, pts, fill_col, lineType=cv2.LINE_AA)
    cv2.polylines(img, [pts], True, edge_col, 2, lineType=cv2.LINE_AA)


def draw_servo_box(img, center_pt, ang_from_up, w_cm, h_cm, offset_normal_cm, body_col, label_col):
    """Vẽ khối servo lệch theo pháp tuyến bên trái (+offset) hoặc phải (-offset)."""
    # Hướng dọc từ tâm lên (trên màn hình y hướng xuống nên đảo dy)
    ux, uy = -math.sin(ang_from_up), -math.cos(ang_from_up)
    nx, ny = -uy, ux  # pháp tuyến phía phải của hướng tiến (+X khi hướng lên)
    # Nếu hướng thẳng trái (ux=-1, uy=0) thì pháp tuyến (0, -1) => HƯỚNG LÊN TRÊN!
    cx = center_pt[0] + nx * offset_normal_cm * SCALE
    cy = center_pt[1] + ny * offset_normal_cm * SCALE
    hw = w_cm * SCALE / 2.0
    hh = h_cm * SCALE / 2.0
    pts = np.array([
        [cx - ux * hw - nx * hh, cy - uy * hw - ny * hh],
        [cx + ux * hw - nx * hh, cy + uy * hw - ny * hh],
        [cx + ux * hw + nx * hh, cy + uy * hw + ny * hh],
        [cx - ux * hw + nx * hh, cy - uy * hw + ny * hh],
    ], dtype=np.int32)
    cv2.fillConvexPoly(img, pts, body_col, lineType=cv2.LINE_AA)
    cv2.polylines(img, [pts], True, label_col, 2, lineType=cv2.LINE_AA)


def draw_grid_and_scene(img, basket_rect_cm, tree_fruit_home_cm, cord_top_cm):
    # Lưới tọa độ 5cm & 10cm
    for x in range(-45, 46, 5):
        p_top = w2p(x, 58)
        p_bot = w2p(x, -4)
        col = GRID_MAIN if (x % 10 == 0) else GRID_SUB
        cv2.line(img, p_top, p_bot, col, 1)
        if x % 10 == 0 and x != 0:
            cv2.putText(img, f"{x}", (p_bot[0] - 10, ORIGIN_Y + 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, TEXT_MUTED, 1, cv2.LINE_AA)
    for y in range(0, 56, 5):
        p_l = w2p(-42, y)
        p_r = w2p(42, y)
        col = GRID_MAIN if (y % 10 == 0) else GRID_SUB
        cv2.line(img, p_l, p_r, col, 1)
        if y % 10 == 0:
            cv2.putText(img, f"{y}cm", (10, p_l[1] + 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, TEXT_MUTED, 1, cv2.LINE_AA)

    # Cung tầm với tối đa 43 cm từ vai J1
    sh = w2p(0, BASE_Y)
    cv2.ellipse(img, sh, (int(43 * SCALE), int(43 * SCALE)), 0, 180, 360, (55, 65, 78), 1, cv2.LINE_AA)
    cv2.putText(img, "Max reach R=43cm (from J1)", (ORIGIN_X - 95, sh[1] - int(43 * SCALE) - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (110, 130, 150), 1, cv2.LINE_AA)

    # Mặt sàn / đế xe
    cv2.line(img, (0, ORIGIN_Y), (CANVAS_W, ORIGIN_Y), (100, 115, 130), 2)
    cv2.putText(img, "MAT XE / DE ROBOT (Y = 0)", (14, ORIGIN_Y + 34),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, TEXT_MUTED, 1, cv2.LINE_AA)

    # Cành cây thông phía bên TRÁI
    tx = tree_fruit_home_cm[0] - 12
    for dy, span in [(8, 12), (4, 15), (0, 13)]:
        b1 = w2p(tx, cord_top_cm[1] + dy)
        b2 = w2p(cord_top_cm[0] + 1, cord_top_cm[1] + dy - 2.5)
        b3 = w2p(tx - 1, cord_top_cm[1] + dy - 5)
        pts = np.array([b1, b2, b3], dtype=np.int32)
        cv2.fillConvexPoly(img, pts, PINE_GREEN, lineType=cv2.LINE_AA)
    cv2.line(img, w2p(tx, cord_top_cm[1] + 14), w2p(tx, 0), (45, 70, 42), 8, cv2.LINE_AA)
    cv2.putText(img, "CAY THONG (LEFT / FRONT)", (16, 86),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (130, 210, 120), 1, cv2.LINE_AA)

    # Dây treo xanh dương + khớp nối xám có gờ
    pt_top = w2p(*cord_top_cm)
    pt_coupler = w2p(cord_top_cm[0], cord_top_cm[1] - 4.5)
    cv2.line(img, pt_top, pt_coupler, CORD_BLUE, 2, cv2.LINE_AA)
    cv2.rectangle(img, (pt_coupler[0] - 4, pt_coupler[1] - 5), (pt_coupler[0] + 4, pt_coupler[1] + 5), (170, 175, 180), -1)
    cv2.rectangle(img, (pt_coupler[0] - 4, pt_coupler[1] - 5), (pt_coupler[0] + 4, pt_coupler[1] + 5), (90, 95, 100), 1)
    # Đoạn dây xanh dưới khớp chỉ dính với trái khi chưa tách

    # Giỏ chứa phía bên PHẢI (sau lưng robot)
    bx1, by1, bx2, by2 = basket_rect_cm
    p_tl = w2p(bx1, by2)
    p_br = w2p(bx2, by1)
    cv2.rectangle(img, (p_tl[0], p_tl[1]), (p_br[0], p_br[1]), (42, 52, 66), -1)
    cv2.polylines(img, [np.array([
        w2p(bx1, by2), w2p(bx1, by1), w2p(bx2, by1), w2p(bx2, by2)
    ], dtype=np.int32)], False, (120, 200, 255), 3, cv2.LINE_AA)
    cv2.putText(img, "GIO CHUA", (p_tl[0] + 22, p_br[1] - 16),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (150, 215, 255), 1, cv2.LINE_AA)


def draw_fruit(img, center_cm, kind="hong", attached_to_cord_top=None):
    p = w2p(*center_cm)
    if attached_to_cord_top is not None:
        pc = w2p(attached_to_cord_top[0], attached_to_cord_top[1] - 4.5)
        cv2.line(img, pc, (p[0], p[1] - 16), CORD_BLUE, 2, cv2.LINE_AA)
    r = int(2.0 * SCALE)
    cv2.circle(img, p, r, ORANGE, -1, lineType=cv2.LINE_AA)
    cv2.circle(img, (p[0], p[1] + 4), int(r * 0.78), (60, 82, 235), -1, lineType=cv2.LINE_AA)
    cv2.circle(img, (p[0] - 5, p[1] - 6), 5, (140, 240, 255), -1, lineType=cv2.LINE_AA)
    # Đài lá xanh của quả hồng
    cv2.ellipse(img, (p[0], p[1] - r + 2), (10, 4), 0, 0, 360, (60, 195, 85), -1, lineType=cv2.LINE_AA)
    cv2.circle(img, p, r, (240, 240, 240), 1, lineType=cv2.LINE_AA)


def draw_arm(img, angles, highlight_flipped_cam=True):
    j0, j1, j2, j3, j4, j5 = angles
    p0, p1, p2, p3, p4, p_grasp, p_tip, t1, t2, t3 = fk_side(j1, j2, j3)

    q0, q1, q2, q3, q4, qg, qt = [w2p(*pt) for pt in (p0, p1, p2, p3, p4, p_grasp, p_tip)]

    # Đế robot 9 x 8.4 cm
    bl = w2p(-4.5, 4.2)
    br = w2p(4.5, 0.0)
    cv2.rectangle(img, bl, br, ARM_BLACK, -1)
    cv2.rectangle(img, bl, br, ARM_EDGE, 2)
    # Servo J0 (Base)
    draw_thick_link(img, q0, q1, 16, (38, 38, 42), PURPLE)

    # Servo đỏ nhô cạnh J1 (giống ảnh thực tế)
    draw_servo_box(img, q1, 0.0, 2.2, 4.2, -2.5, (42, 34, 48), RED)

    # Link 1: J1 -> J2 (khung đen 2 thanh)
    draw_thick_link(img, q1, q2, 13, ARM_BLACK, ARM_EDGE)
    # Link 2: J2 -> J3 (ống nhôm bạc sáng!)
    draw_thick_link(img, q2, q3, 8, SILVER, (110, 115, 120))
    # Khối cổ tay J3 -> J4 (khung đen chứa servo MG996R tím)
    draw_thick_link(img, q3, q4, 15, ARM_BLACK, PURPLE)

    # Gripper servo (CH5) + ESP32-CAM LẬT LÊN PHÍA TRÊN khi vươn sang trái!
    # offset_normal_cm = +2.3 => khi hướng trái (-X), nằm PHÍA TRÊN thanh kẹp!
    draw_servo_box(img, q4, t3, 4.2, 2.3, +2.4, (36, 36, 40), GREEN)
    if highlight_flipped_cam:
        # Vẽ camera ESP32-CAM nhỏ màu xanh lá nằm trên khối servo kẹp
        ux, uy = -math.sin(t3), -math.cos(t3)
        nx, ny = -uy, ux
        cam_cx = q4[0] + ux * 18 + nx * 4.0 * SCALE
        cam_cy = q4[1] + uy * 18 + ny * 4.0 * SCALE
        cv2.circle(img, (int(cam_cx), int(cam_cy)), 7, GREEN, -1, lineType=cv2.LINE_AA)
        cv2.circle(img, (int(cam_cx), int(cam_cy)), 3, (15, 15, 15), -1, lineType=cv2.LINE_AA)
        cv2.putText(img, "CAM (TOP)", (int(cam_cx) - 26, int(cam_cy) - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.36, GREEN, 1, cv2.LINE_AA)

    # Ngàm kẹp 2 má (CH5: 90° đóng -> 160° mở tối đa 55mm)
    open_frac = max(0.0, min(1.0, (j5 - 90.0) / 70.0))
    half_gap_cm = 0.65 + open_frac * 2.15  # 1.3 cm (đóng/ôm) -> 5.6 cm (mở tối đa)
    ux, uy = -math.sin(t3), -math.cos(t3)
    nx, ny = -uy, ux
    jaw_len = L4 * SCALE
    jaw1_a = (int(q4[0] + nx * half_gap_cm * 0.6 * SCALE), int(q4[1] + ny * half_gap_cm * 0.6 * SCALE))
    jaw1_b = (int(q4[0] + ux * jaw_len + nx * half_gap_cm * SCALE), int(q4[1] + uy * jaw_len + ny * half_gap_cm * SCALE))
    jaw2_a = (int(q4[0] - nx * half_gap_cm * 0.6 * SCALE), int(q4[1] - ny * half_gap_cm * 0.6 * SCALE))
    jaw2_b = (int(q4[0] + ux * jaw_len - nx * half_gap_cm * SCALE), int(q4[1] + uy * jaw_len - ny * half_gap_cm * SCALE))
    draw_thick_link(img, jaw1_a, jaw1_b, 4, (195, 198, 204), (95, 98, 102))
    draw_thick_link(img, jaw2_a, jaw2_b, 4, (195, 198, 204), (95, 98, 102))

    # Vẽ khớp tròn tâm quay
    for pt, col, lbl in [
        (q1, RED, "J1"),
        (q2, PURPLE, "J2"),
        (q3, PURPLE, "J3"),
        (q4, GREEN, "J4/5"),
    ]:
        cv2.circle(img, pt, 7, col, -1, lineType=cv2.LINE_AA)
        cv2.circle(img, pt, 3, (15, 15, 15), -1, lineType=cv2.LINE_AA)
        cv2.putText(img, lbl, (pt[0] + 10, pt[1] + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.36, col, 1, cv2.LINE_AA)

    return p_grasp, p_tip


def draw_sidebar(img, phase_title, phase_sub, elapsed, total_dur, angles, speeds, note_text):
    cv2.rectangle(img, (CANVAS_W, 0), (W, H), SIDE_BG, -1)
    cv2.line(img, (CANVAS_W, 0), (CANVAS_W, H), (65, 72, 85), 2)

    sx = CANVAS_W + 22
    cv2.putText(img, "6-DOF ARM TELEMETRY", (sx, 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.68, CYAN, 2, cv2.LINE_AA)
    cv2.putText(img, f"TIME: {elapsed:5.2f}s / {total_dur:5.2f}s", (sx, 60),
                cv2.FONT_HERSHEY_SIMPLEX, 0.44, TEXT_MUTED, 1, cv2.LINE_AA)

    # Progress bar
    bar_w = W - sx - 24
    cv2.rectangle(img, (sx, 72), (sx + bar_w, 80), (45, 50, 60), -1)
    pw = int(bar_w * min(1.0, elapsed / total_dur))
    cv2.rectangle(img, (sx, 72), (sx + pw, 80), GREEN, -1)

    # Phase card
    cv2.rectangle(img, (sx, 96), (W - 22, 162), (34, 28, 22), -1)
    cv2.rectangle(img, (sx, 96), (W - 22, 162), (72, 65, 56), 1)
    cv2.putText(img, phase_title, (sx + 10, 124),
                cv2.FONT_HERSHEY_SIMPLEX, 0.56, YELLOW, 2, cv2.LINE_AA)
    cv2.putText(img, phase_sub, (sx + 10, 148),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, TEXT_LIGHT, 1, cv2.LINE_AA)

    # 6 Channel bars (CH0..CH5)
    meta = [
        ("CH0 | J0 BASE_YAW",       0, 180, PURPLE, "Home 0 (khuyen 90)"),
        ("CH1 | J1 SHOULDER_PITCH", 0, 180, RED,    "90=dung, >90 trai"),
        ("CH2 | J2 ELBOW_PITCH",    0, 180, PURPLE, "90=dung, >90 trai"),
        ("CH3 | J3 WRIST_PITCH",    0, 180, PURPLE, "90=dung, >90 trai"),
        ("CH4 | J4 WRIST_ROLL",     0, 180, (140, 140, 150), "LOCKED 90 deg"),
        ("CH5 | J5 GRIPPER",       90, 160, GREEN,  "Safe [90..160]"),
    ]
    y0 = 186
    for i, (label, lo, hi, col, hint) in enumerate(meta):
        yy = y0 + i * 56
        ang = angles[i]
        spd = speeds[i]
        cv2.putText(img, label, (sx, yy),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.44, TEXT_LIGHT, 1, cv2.LINE_AA)
        cv2.putText(img, f"{ang:5.1f} deg ({spd:2.0f} d/s)", (sx + 215, yy),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, col, 1, cv2.LINE_AA)
        # Track background
        bx1, bx2 = sx, W - 24
        cv2.rectangle(img, (bx1, yy + 8), (bx2, yy + 22), (38, 42, 50), -1)
        # Safe region highlight
        sx1 = bx1 + int((lo / 180.0) * (bx2 - bx1))
        sx2 = bx1 + int((hi / 180.0) * (bx2 - bx1))
        cv2.rectangle(img, (sx1, yy + 8), (sx2, yy + 22), (55, 65, 78), -1)
        # Marker
        mx = bx1 + int((max(0.0, min(180.0, ang)) / 180.0) * (bx2 - bx1))
        cv2.rectangle(img, (mx - 4, yy + 4), (mx + 4, yy + 26), col, -1)
        cv2.putText(img, hint, (sx, yy + 37),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, TEXT_MUTED, 1, cv2.LINE_AA)

    # Top view mini-diagram for CH0 (BASE_YAW)
    ty = 532
    cv2.rectangle(img, (sx, ty), (W - 22, ty + 114), (30, 25, 20), -1)
    cv2.rectangle(img, (sx, ty), (W - 22, ty + 114), (65, 60, 52), 1)
    cv2.putText(img, "TOP VIEW: CH0 BASE_YAW", (sx + 10, ty + 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, CYAN, 1, cv2.LINE_AA)
    cx, cy = sx + 95, ty + 68
    cv2.circle(img, (cx, cy), 34, (70, 78, 90), 1, cv2.LINE_AA)
    yaw_rad = math.radians(angles[0] - 90.0)  # 90=thẳng trái
    ex = int(cx - 32 * math.cos(yaw_rad))
    ey = int(cy - 32 * math.sin(yaw_rad))
    cv2.line(img, (cx, cy), (ex, ey), PURPLE, 4, cv2.LINE_AA)
    cv2.circle(img, (cx, cy), 5, TEXT_LIGHT, -1)
    cv2.putText(img, f"CH0 = {angles[0]:5.1f} deg", (sx + 150, ty + 54),
                cv2.FONT_HERSHEY_SIMPLEX, 0.46, PURPLE, 1, cv2.LINE_AA)
    cv2.putText(img, "Giu nguyen trong demo", (sx + 150, ty + 74),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, TEXT_MUTED, 1, cv2.LINE_AA)
    cv2.putText(img, "quay mat phang canh tay", (sx + 150, ty + 90),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, TEXT_MUTED, 1, cv2.LINE_AA)

    # Bottom note
    cv2.putText(img, note_text, (sx, H - 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, GREEN, 1, cv2.LINE_AA)


def main():
    # Kiểm tra trước tọa độ trái trên cây để trùng khít với tư thế Phase 2 (Grasp)
    HOME = [0.0, 90.0, 90.0, 90.0, 90.0, 90.0]
    APPROACH = [0.0, 108.0, 112.0, 140.0, 90.0, 155.0]   # vươn ngang trái, mở kẹp 155°
    GRASP = [0.0, 108.0, 112.0, 140.0, 90.0, 105.0]      # kẹp chắc quả 105°
    PULL_DOWN = [0.0, 114.0, 122.0, 124.0, 90.0, 105.0]  # kéo thẳng xuống tách khớp xám
    TRANSIT = [0.0, 90.0, 90.0, 90.0, 90.0, 105.0]       # dựng thẳng đứng mang quả
    DROP_POSE = [0.0, 82.0, 15.0, 12.0, 90.0, 105.0]     # gập vòm chữ U ngược sang phải
    RELEASE = [0.0, 82.0, 15.0, 12.0, 90.0, 155.0]       # mở kẹp 155° thả quả vào giỏ
    HOME_END = [0.0, 90.0, 90.0, 90.0, 90.0, 90.0]       # về đứng thẳng an toàn

    # Tọa độ trái treo trên cây = đúng tâm ngàm kẹp ở tư thế APPROACH/GRASP!
    fruit_home = fk_side(APPROACH[1], APPROACH[2], APPROACH[3])[5]
    cord_top = (fruit_home[0], fruit_home[1] + 9.0)

    # Tọa độ giỏ chứa = ngay dưới tâm ngàm kẹp ở tư thế DROP_POSE!
    drop_grasp = fk_side(DROP_POSE[1], DROP_POSE[2], DROP_POSE[3])[5]
    basket_cx = drop_grasp[0]
    basket_rect = (basket_cx - 7.5, 0.0, basket_cx + 7.5, 11.0)

    phases = [
        ("PHASE 1: HOME (DOI 3s)",       "Tat ca khop dung thang 90 deg",         3.0, HOME,      HOME,      "attached"),
        ("PHASE 2: VUON TOI & MO KEP",   "CAM o phia TREN, CH5 mo toi 155 deg",   2.8, HOME,      APPROACH,  "attached"),
        ("PHASE 3: KEP TRAI (GRASP)",    "Dong CH5 tu 155 -> 105 deg",            1.2, APPROACH,  GRASP,     "attached"),
        ("PHASE 4: KEO XUONG TACH KHOP", "Tach khop xam tren day xanh",           1.5, GRASP,     PULL_DOWN, "held"),
        ("PHASE 5: NANG VE TRUC DUNG",   "Giu trai an toan tai CH5=105",          2.5, PULL_DOWN, TRANSIT,   "held"),
        ("PHASE 6: GAP SANG GIO CHUA",   "Vom chu U nguoc ra sau (phai)",         3.0, TRANSIT,   DROP_POSE, "held"),
        ("PHASE 7: THA TRAI VAO GIO",    "Mo CH5 -> 155 deg, trai roi vao gio",   1.2, DROP_POSE, RELEASE,   "falling"),
        ("PHASE 8: VE HOME AN TOAN",     "Dong CH5 -> 90, tra ve 90/90/90",       2.8, RELEASE,   HOME_END,  "in_basket"),
    ]

    total_dur = sum(p[2] for p in phases)
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(str(VIDEO_OUT), fourcc, FPS, (W, H))
    if not writer.isOpened():
        raise RuntimeError("Không mở được VideoWriter mp4v!")

    elapsed = 0.0
    prev_angles = list(HOME)
    keyframes = []
    fruit_in_basket_pos = (basket_cx, 2.2)

    for p_idx, (title, sub, dur, a0, a1, fstate) in enumerate(phases):
        n_frames = max(1, int(round(dur * FPS)))
        capture_idx = int(n_frames * 0.85) if p_idx in (0, 1, 2, 3, 4, 5, 6, 7) else n_frames - 1

        for k in range(n_frames):
            t_lin = (k + 1) / float(n_frames)
            t_e = ease_in_out(t_lin)
            cur = [a0[i] + (a1[i] - a0[i]) * t_e for i in range(6)]
            speeds = [abs(cur[i] - prev_angles[i]) * FPS for i in range(6)]
            prev_angles = list(cur)

            frame = np.full((H, W, 3), BG_DARK, dtype=np.uint8)
            cv2.putText(frame, "6-DOF ROBOT ARM PICK & PLACE SIMULATION (REAL ASSEMBLY)",
                        (18, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.62, TEXT_LIGHT, 2, cv2.LINE_AA)
            cv2.putText(frame, "Servo CH5 (Gripper) lat nguoc LEN TREN de gan ESP32-CAM | Slow S-curve motion",
                        (18, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.42, GREEN, 1, cv2.LINE_AA)

            draw_grid_and_scene(frame, basket_rect, fruit_home, cord_top)
            p_grasp, _ = draw_arm(frame, cur, highlight_flipped_cam=True)

            # Vị trí quả theo trạng thái
            if fstate == "attached":
                draw_fruit(frame, fruit_home, attached_to_cord_top=cord_top)
            elif fstate == "held":
                draw_fruit(frame, p_grasp, attached_to_cord_top=None)
            elif fstate == "falling":
                fall_t = min(1.0, t_lin / 0.75)
                fy = drop_grasp[1] - (drop_grasp[1] - 2.2) * (fall_t * fall_t)
                fx = drop_grasp[0]
                draw_fruit(frame, (fx, fy), attached_to_cord_top=None)
            else:
                draw_fruit(frame, fruit_in_basket_pos, attached_to_cord_top=None)

            # Lưu dấu độ trễ ở trạng thái thực
            note = "Gioi han an toan: CH5 [90..160] | Khong vuot nguong!"
            draw_sidebar(frame, title, sub, elapsed, total_dur, cur, speeds, note)

            writer.write(frame)
            if k == capture_idx:
                keyframes.append((title, frame.copy()))
            elapsed += 1.0 / FPS

    writer.release()

    # Xuất bảng 8 khung hình chính (4x2) để duyệt nhanh
    cols, rows = 4, 2
    cw, ch = 480, 270
    board = np.zeros((rows * ch, cols * cw, 3), dtype=np.uint8)
    for i, (ttl, kf) in enumerate(keyframes[:8]):
        r, c = i // cols, i % cols
        thumb = cv2.resize(kf, (cw, ch), interpolation=cv2.INTER_AREA)
        board[r * ch:(r + 1) * ch, c * cw:(c + 1) * cw] = thumb
    cv2.imwrite(str(STORYBOARD_OUT), board, [cv2.IMWRITE_JPEG_QUALITY, 90])

    print(f"Video saved: {VIDEO_OUT} ({VIDEO_OUT.stat().st_size / 1024:.1f} KB)")
    print(f"Storyboard saved: {STORYBOARD_OUT} ({STORYBOARD_OUT.stat().st_size / 1024:.1f} KB)")
    print(f"Total duration: {total_dur:.2f}s @ {FPS} FPS")
    print(f"Fruit home: ({fruit_home[0]:.1f}, {fruit_home[1]:.1f}) cm | Basket center X: {basket_cx:.1f} cm")


if __name__ == "__main__":
    main()
