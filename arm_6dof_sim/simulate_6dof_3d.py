"""
Mô phỏng 3D cánh tay robot 6-DOF giống đúng kết cấu thực tế (IC ĐÂY RỒI 50.5 cm):
  - Đế 9 x 8.4 cm + Servo CH0 (BASE_YAW) xoay 0° -> 180° ra rổ sau lưng
  - Servo đỏ lực kéo lớn ở CH1 (SHOULDER_PITCH) + 2 thanh nhôm đen song song
  - Ống nhôm bạc tròn 12 mặt (Forearm) + Servo tím MG996R ở CH2, CH3, CH4
  - Cụm kẹp CH5 (90°..160°) với servo kẹp & ESP32-CAM LẬT LÊN TRÊN
  - Cây thông + trái treo dây xanh/khớp xám ở phía TRƯỚC (+X, CH0 = 0°)
  - Rổ chứa ở phía SAU (-X, CH0 = 180°)

Xuất:
  - d:\\Thi robot 1\\arm_6dof_sim\\arm_6dof_3d_sim.mp4    (1280x720 @ 30 FPS)
  - d:\\Thi robot 1\\arm_6dof_sim\\sim_3d_keyframes.jpg  (bảng 8 bước)

Chạy:
  py simulate_6dof_3d.py
"""
import math
from pathlib import Path

import cv2
import numpy as np

OUT_DIR = Path(__file__).resolve().parent
VIDEO_OUT = OUT_DIR / "arm_6dof_3d_sim.mp4"
STORYBOARD_OUT = OUT_DIR / "sim_3d_keyframes.jpg"

# Kích thước thực tế (cm): 7.5 + 10.5 + 12.5 + 8.5 + 11.5 = 50.5 cm
BASE_Z = 7.5
L1 = 10.5   # Upper arm (2 thanh đen song song)
L2 = 12.5   # Forearm (ống nhôm bạc)
L3 = 8.5    # Wrist housing (CH3 + CH4 khóa 90°)
L4 = 11.5   # Gripper (từ gốc ngàm đến mũi kẹp)

W, H = 1280, 720
VIEW_W = 880
FPS = 30

# Màu BGR cơ bản
BG_TOP = (22, 18, 14)
SIDE_BG = (24, 19, 15)
TEXT_LIGHT = (238, 234, 228)
TEXT_MUTED = (160, 148, 134)
CYAN = (248, 189, 56)
GREEN = (94, 197, 34)
YELLOW = (21, 204, 250)
ORANGE = (60, 146, 251)
RED = (68, 68, 239)
PURPLE = (205, 95, 175)
SILVER = (215, 218, 222)
DARK_METAL = (52, 54, 60)
BLACK_SERVO = (38, 40, 46)
CORD_BLUE = (245, 165, 50)
PINE_DARK = (55, 105, 45)
PINE_LIGHT = (75, 135, 60)

# Hướng ánh sáng chuẩn hóa trong không gian 3D
LIGHT_DIR = np.array([0.45, -0.55, 0.70], dtype=np.float64)
LIGHT_DIR /= np.linalg.norm(LIGHT_DIR)


def ease_in_out(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def mat_trans(x, y, z):
    M = np.eye(4, dtype=np.float64)
    M[0, 3], M[1, 3], M[2, 3] = x, y, z
    return M


def mat_rz(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    M = np.eye(4, dtype=np.float64)
    M[0, 0], M[0, 1] = c, -s
    M[1, 0], M[1, 1] = s, c
    return M


def mat_ry(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    M = np.eye(4, dtype=np.float64)
    M[0, 0], M[0, 2] = c, s
    M[2, 0], M[2, 2] = -s, c
    return M


def xform_pts(M, pts):
    # pts: (N, 3)
    return (pts @ M[:3, :3].T) + M[:3, 3]


def add_box(faces, M, cx, cy, cz, sx, sy, sz, color_bgr, edge_bgr=None):
    """Thêm khối hộp 3D tâm (cx,cy,cz), kích thước (sx,sy,sz) trong hệ M."""
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    v = np.array([
        [cx - hx, cy - hy, cz - hz],
        [cx + hx, cy - hy, cz - hz],
        [cx + hx, cy + hy, cz - hz],
        [cx - hx, cy + hy, cz - hz],
        [cx - hx, cy - hy, cz + hz],
        [cx + hx, cy - hy, cz + hz],
        [cx + hx, cy + hy, cz + hz],
        [cx - hx, cy + hy, cz + hz],
    ], dtype=np.float64)
    vw = xform_pts(M, v)
    quads = [
        (0, 3, 2, 1),  # -Z
        (4, 5, 6, 7),  # +Z
        (0, 1, 5, 4),  # -Y
        (2, 3, 7, 6),  # +Y
        (1, 2, 6, 5),  # +X
        (3, 0, 4, 7),  # -X
    ]
    for q in quads:
        faces.append((vw[list(q)], color_bgr, edge_bgr))


def add_cylinder(faces, M, z0, z1, radius, color_bgr, sides=12, edge_bgr=None):
    """Thêm hình trụ dọc trục +Z từ z0 đến z1 trong hệ M."""
    ang = np.linspace(0, 2 * math.pi, sides, endpoint=False)
    xs = radius * np.cos(ang)
    ys = radius * np.sin(ang)
    bot = np.stack([xs, ys, np.full_like(xs, z0)], axis=1)
    top = np.stack([xs, ys, np.full_like(xs, z1)], axis=1)
    bw = xform_pts(M, bot)
    tw = xform_pts(M, top)
    for i in range(sides):
        j = (i + 1) % sides
        quad = np.array([bw[i], bw[j], tw[j], tw[i]])
        faces.append((quad, color_bgr, edge_bgr))
    faces.append((tw, color_bgr, edge_bgr))
    faces.append((bw[::-1], color_bgr, edge_bgr))


def add_cone(faces, M, z0, z1, radius, color_bgr, sides=12):
    ang = np.linspace(0, 2 * math.pi, sides, endpoint=False)
    xs = radius * np.cos(ang)
    ys = radius * np.sin(ang)
    bot = np.stack([xs, ys, np.full_like(xs, z0)], axis=1)
    apex = np.array([[0.0, 0.0, z1]], dtype=np.float64)
    bw = xform_pts(M, bot)
    aw = xform_pts(M, apex)[0]
    for i in range(sides):
        j = (i + 1) % sides
        tri = np.array([bw[i], bw[j], aw])
        faces.append((tri, color_bgr, None))


def make_camera(eye, target, up=(0, 0, 1), fov_deg=44.0):
    eye = np.array(eye, dtype=np.float64)
    target = np.array(target, dtype=np.float64)
    up = np.array(up, dtype=np.float64)
    fwd = target - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, fwd)
    f = (VIEW_W * 0.5) / math.tan(math.radians(fov_deg * 0.5))
    return eye, right, cam_up, fwd, f


def project_pts(pts, cam):
    eye, right, cam_up, fwd, f = cam
    rel = pts - eye
    z = rel @ fwd
    x = rel @ right
    y = rel @ cam_up
    safe_z = np.maximum(z, 1.0)
    u = VIEW_W * 0.5 + f * (x / safe_z)
    v = H * 0.53 - f * (y / safe_z)
    return u, v, z


def render_faces(img, faces, cam):
    eye, right, cam_up, fwd, f = cam
    draw_list = []
    for poly, col, edge in faces:
        rel = poly - eye
        zs = rel @ fwd
        if np.any(zs < 2.0):
            continue
        depth = float(np.mean(zs))
        # Pháp tuyến mặt để tính ánh sáng Lambert + specular nhẹ
        v1 = poly[1] - poly[0]
        v2 = poly[2] - poly[0]
        n = np.cross(v1, v2)
        nlen = np.linalg.norm(n)
        if nlen > 1e-6:
            n = n / nlen
            # Hướng pháp tuyến về phía ánh sáng (2-sided shading để mặt nào cũng sáng đẹp)
            ndotl = abs(float(np.dot(n, LIGHT_DIR)))
        else:
            ndotl = 0.5
        shade = 0.38 + 0.62 * ndotl
        c_shaded = tuple(int(min(255, max(0, c * shade))) for c in col)

        xs = rel @ right
        ys = rel @ cam_up
        u = VIEW_W * 0.5 + f * (xs / zs)
        v = H * 0.53 - f * (ys / zs)
        pts2d = np.stack([u, v], axis=1).astype(np.int32)
        draw_list.append((depth, pts2d, c_shaded, edge))

    # Vẽ từ xa tới gần (Painter's algorithm)
    draw_list.sort(key=lambda item: item[0], reverse=True)
    for _, pts2d, col, edge in draw_list:
        cv2.fillConvexPoly(img, pts2d, col, lineType=cv2.LINE_AA)
        if edge is not None:
            cv2.polylines(img, [pts2d], True, edge, 1, lineType=cv2.LINE_AA)


def compute_fk_frames(angles):
    j0, j1, j2, j3, j4, j5 = angles
    M0 = mat_rz(j0)                                       # xoay đế CH0 (0°=+X, 180°=-X)
    M1 = M0 @ mat_trans(0, 0, BASE_Z) @ mat_ry(j1 - 90)   # vai J1
    M2 = M1 @ mat_trans(0, 0, L1) @ mat_ry(j2 - 90)       # khuỷu J2
    M3 = M2 @ mat_trans(0, 0, L2) @ mat_ry(j3 - 90)       # cổ tay gập J3
    M4 = M3 @ mat_trans(0, 0, L3) @ mat_rz(j4 - 90)       # cổ tay xoay J4 (90°=0)
    p_grasp = xform_pts(M4, np.array([[0.0, 0.0, 7.8]]))[0]
    p_tip = xform_pts(M4, np.array([[0.0, 0.0, L4]]))[0]
    return M0, M1, M2, M3, M4, p_grasp, p_tip


def build_arm_faces(faces, angles):
    j0, j1, j2, j3, j4, j5 = angles
    M0, M1, M2, M3, M4, p_grasp, p_tip = compute_fk_frames(angles)

    # 1. Đế cố định 9.0 x 8.4 cm (2 tấm đen chồng + ốc bạc)
    I = np.eye(4, dtype=np.float64)
    add_box(faces, I, 0, 0, 0.3, 9.0, 8.4, 0.6, DARK_METAL, (90, 95, 102))
    add_box(faces, I, 0, 0, 2.2, 5.4, 5.2, 3.2, BLACK_SERVO, (80, 84, 92))
    # Tem tím MG996R ở đế CH0
    add_box(faces, M0, 0, -2.65, 2.5, 2.2, 0.15, 1.0, PURPLE, None)
    # Đĩa xoay bạc CH0
    add_cylinder(faces, M0, 3.9, 4.7, 2.5, SILVER, sides=14)
    # Khung chữ U đỡ khớp vai J1
    add_box(faces, M0, 0, 0, 5.2, 4.6, 5.2, 0.6, DARK_METAL, (95, 100, 110))
    add_box(faces, M0, 0, -2.35, 6.6, 4.2, 0.45, 2.8, DARK_METAL, (95, 100, 110))
    add_box(faces, M0, 0, 2.35, 6.6, 4.2, 0.45, 2.8, DARK_METAL, (95, 100, 110))

    # 2. Khớp vai J1 (servo đỏ lực kéo lớn nhô ra sau/cạnh giống ảnh thực tế)
    add_box(faces, M1, -1.6, 0.0, 0.2, 4.4, 3.8, 2.4, BLACK_SERVO, (75, 78, 86))
    add_box(faces, M1, -3.85, 0.0, 0.2, 0.2, 2.8, 1.3, RED, None)  # tem đỏ DS3218
    # 2 thanh nhôm đen song song của Upper Arm (L1 = 10.5 cm)
    add_box(faces, M1, 0, -2.0, L1 * 0.5, 2.6, 0.4, L1, DARK_METAL, (100, 105, 115))
    add_box(faces, M1, 0, 2.0, L1 * 0.5, 2.6, 0.4, L1, DARK_METAL, (100, 105, 115))
    # Thanh giằng giữa 2 thanh đen
    add_box(faces, M1, 0, 0, L1 * 0.45, 1.8, 3.6, 0.8, (64, 68, 76), None)

    # 3. Khớp khuỷu J2 (servo tím MG996R + bích nối ống nhôm)
    add_box(faces, M2, 0, 0, 1.1, 3.6, 4.2, 2.6, BLACK_SERVO, (85, 90, 100))
    add_box(faces, M2, 0, -2.15, 1.1, 2.0, 0.15, 1.0, PURPLE, None)
    add_cylinder(faces, M2, 2.2, 2.9, 1.35, SILVER, sides=12)
    # ỐNG NHÔM BẠC SÁNG Forearm (L2 = 12.5 cm)
    add_cylinder(faces, M2, 2.9, L2 - 1.2, 0.95, SILVER, sides=12, edge_bgr=(140, 145, 152))
    add_cylinder(faces, M2, L2 - 1.2, L2 - 0.5, 1.35, SILVER, sides=12)

    # 4. Cổ tay J3 (gập) + hộp đen chứa J4 (WRIST_ROLL khóa 90°)
    add_box(faces, M3, 0, 0, 1.0, 3.6, 4.2, 2.6, BLACK_SERVO, (85, 90, 100))
    add_box(faces, M3, 0, -2.15, 1.0, 2.0, 0.15, 1.0, PURPLE, None)
    add_box(faces, M3, 0, 0, 4.6, 3.4, 3.8, 4.8, DARK_METAL, (100, 105, 115))
    # Đĩa tròn bạc nối cổ tay -> ngàm kẹp
    add_cylinder(faces, M4, -0.7, 0.2, 1.45, SILVER, sides=12)

    # 5. NGÀM KẸP CH5 (90°..160°) — SERVO KẸP + ESP32-CAM LẬT LÊN TRÊN (-x cục bộ)
    # Đế ngàm kẹp
    add_box(faces, M4, 0, 0, 1.2, 1.2, 5.4, 2.0, DARK_METAL, (125, 130, 140))
    # Khối servo CH5 lật lên trên (-x cục bộ -> khi vươn +X thì nằm PHÍA TRÊN!)
    add_box(faces, M4, -2.1, 0.2, 2.0, 2.6, 4.2, 2.4, BLACK_SERVO, GREEN)
    # Board ESP32-CAM màu xanh lá + ống kính đen gắn ngay trên servo kẹp
    add_box(faces, M4, -3.7, 0.2, 2.2, 0.6, 2.8, 2.2, (60, 165, 50), (140, 240, 140))
    add_cylinder(faces, M4 @ mat_trans(-3.7, 0.2, 3.2), 0.0, 0.8, 0.55, (25, 25, 30), sides=10)

    # 2 bánh răng ăn khớp màu bạc
    add_cylinder(faces, M4 @ mat_trans(0.2, -1.35, 2.6) @ mat_ry(90), -0.35, 0.35, 1.15, SILVER, sides=10)
    add_cylinder(faces, M4 @ mat_trans(0.2, 1.35, 2.6) @ mat_ry(90), -0.35, 0.35, 1.15, SILVER, sides=10)

    # 2 má kẹp mở/đóng theo CH5 (90° đóng -> 160° mở 55mm)
    open_frac = max(0.0, min(1.0, (j5 - 90.0) / 70.0))
    half_gap = 0.75 + open_frac * 2.15  # 1.5 cm .. 5.8 cm
    for side in (-1.0, 1.0):
        # Thanh dẫn gốc -> khủy ngàm
        add_box(faces, M4, 0.0, side * (1.3 + open_frac * 1.4), 5.0, 0.6, 0.65, 4.4, SILVER, (110, 115, 120))
        # Mũi kẹp song song bọc đệm
        add_box(faces, M4, 0.0, side * half_gap, 8.8, 0.7, 0.55, 4.8, (185, 190, 196), (95, 100, 108))

    return p_grasp, p_tip, [
        np.array([0, 0, 0.0]),
        M1[:3, 3],
        M2[:3, 3],
        M3[:3, 3],
        M4[:3, 3],
        p_tip,
    ]


def build_scene_faces(faces, fruit_home, cord_top, basket_center, fruit_pos, fruit_attached):
    # 1. Cây thông 3D ở phía TRƯỚC (+X)
    tx, ty = fruit_home[0] + 13.0, 0.0
    MT = mat_trans(tx, ty, 0.0)
    add_cylinder(faces, MT, 0.0, 42.0, 2.2, (42, 58, 72), sides=10)
    add_cone(faces, MT, 10.0, 28.0, 14.0, PINE_DARK, sides=12)
    add_cone(faces, MT, 22.0, 40.0, 12.0, PINE_LIGHT, sides=12)
    add_cone(faces, MT, 33.0, 49.0, 9.0, PINE_DARK, sides=12)

    # 2. Khớp nối xám trên dây xanh ở trên quả
    MC = mat_trans(cord_top[0], cord_top[1], cord_top[2] - 4.2)
    add_cylinder(faces, MC, -0.8, 0.8, 0.55, (180, 185, 190), sides=8)

    # 3. Rổ chứa ở phía SAU (-X, góc CH0 = 180°)
    bx, by = basket_center[0], basket_center[1]
    MB = mat_trans(bx, by, 0.0)
    bw, bd, bh = 15.0, 15.0, 11.0
    add_box(faces, MB, 0, 0, 0.35, bw, bd, 0.7, (58, 68, 82), (120, 190, 240))          # đáy rổ
    add_box(faces, MB, -bw / 2, 0, bh / 2, 0.6, bd, bh, (52, 66, 86), (120, 190, 240))  # thành sau
    add_box(faces, MB, bw / 2, 0, bh / 2, 0.6, bd, bh, (46, 58, 74), (120, 190, 240))   # thành trước
    add_box(faces, MB, 0, bd / 2, bh / 2, bw, 0.6, bh, (50, 62, 80), (120, 190, 240))   # thành trái
    add_box(faces, MB, 0, -bd / 2, bh / 2, bw, 0.6, bh, (42, 52, 68), (120, 190, 240))  # thành phải

    # 4. Quả hồng 3D (hình khối cầu dẹt + đài lá xanh)
    MF = mat_trans(fruit_pos[0], fruit_pos[1], fruit_pos[2])
    add_box(faces, MF, 0, 0, -0.3, 3.4, 3.4, 2.8, ORANGE, (80, 110, 255))
    add_cylinder(faces, MF, -1.5, 1.3, 1.85, (55, 95, 245), sides=10)
    add_cylinder(faces, MF, 1.3, 1.8, 1.15, (60, 195, 85), sides=8)  # đài lá xanh


def draw_floor_and_shadows(img, cam, joint_pts, cord_top, fruit_pos, fruit_attached, basket_center):
    # Lưới sàn Z = 0
    for g in range(-45, 46, 5):
        p1 = np.array([[g, -35, 0.0], [g, 35, 0.0]])
        u, v, z = project_pts(p1, cam)
        if np.all(z > 2):
            col = (44, 38, 32) if (g % 10 == 0) else (30, 26, 22)
            cv2.line(img, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), col, 1, cv2.LINE_AA)
    for g in range(-35, 36, 5):
        p1 = np.array([[-45, g, 0.0], [45, g, 0.0]])
        u, v, z = project_pts(p1, cam)
        if np.all(z > 2):
            col = (44, 38, 32) if (g % 10 == 0) else (30, 26, 22)
            cv2.line(img, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), col, 1, cv2.LINE_AA)

    # Vòng tròn tầm với 35cm trên sàn để thấy rõ độ đối xứng 0° <-> 180°
    ang = np.linspace(0, 2 * math.pi, 72)
    ring = np.stack([32.0 * np.cos(ang), 32.0 * np.sin(ang), np.zeros_like(ang)], axis=1)
    u, v, z = project_pts(ring, cam)
    pts2d = np.stack([u, v], axis=1).astype(np.int32)
    cv2.polylines(img, [pts2d], True, (65, 75, 88), 1, cv2.LINE_AA)

    # Nhãn hướng +X (CÂY THÔNG 0°) và -X (RỔ SAU 180°) trên sàn
    for pt3, txt, col in [
        (np.array([[36.0, -16.0, 0.0]]), "FRONT (+X): CAY THONG (CH0 = 0 deg)", GREEN),
        (np.array([[-32.0, -16.0, 0.0]]), "BACK (-X): RO SAU (CH0 = 180 deg)", CYAN),
    ]:
        u, v, z = project_pts(pt3, cam)
        cv2.putText(img, txt, (int(u[0]) - 80, int(v[0])),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, col, 1, cv2.LINE_AA)

    # Đổ bóng cánh tay xuống mặt sàn Z = 0
    sh_pts = np.array([[p[0], p[1], 0.0] for p in joint_pts], dtype=np.float64)
    u, v, z = project_pts(sh_pts, cam)
    for i in range(len(joint_pts) - 1):
        cv2.line(img, (int(u[i]), int(v[i])), (int(u[i + 1]), int(v[i + 1])), (14, 12, 10), 6, cv2.LINE_AA)

    # Dây treo xanh dương trên cây
    cord_pts = [cord_top, (cord_top[0], cord_top[1], cord_top[2] - 4.2)]
    if fruit_attached:
        cord_pts.append((fruit_pos[0], fruit_pos[1], fruit_pos[2] + 1.8))
    cp = np.array(cord_pts, dtype=np.float64)
    u, v, z = project_pts(cp, cam)
    for i in range(len(cp) - 1):
        cv2.line(img, (int(u[i]), int(v[i])), (int(u[i + 1]), int(v[i + 1])), CORD_BLUE, 2, cv2.LINE_AA)


def draw_sidebar(img, title, sub, elapsed, total_dur, angles, speeds):
    cv2.rectangle(img, (VIEW_W, 0), (W, H), SIDE_BG, -1)
    cv2.line(img, (VIEW_W, 0), (VIEW_W, H), (70, 76, 88), 2)

    sx = VIEW_W + 20
    cv2.putText(img, "6-DOF 3D TELEMETRY", (sx, 34),
                cv2.FONT_HERSHEY_SIMPLEX, 0.64, CYAN, 2, cv2.LINE_AA)
    cv2.putText(img, f"TIME: {elapsed:5.2f}s / {total_dur:5.2f}s", (sx, 58),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, TEXT_MUTED, 1, cv2.LINE_AA)

    bar_w = W - sx - 20
    cv2.rectangle(img, (sx, 68), (sx + bar_w, 76), (45, 50, 60), -1)
    cv2.rectangle(img, (sx, 68), (sx + int(bar_w * min(1.0, elapsed / total_dur)), 76), GREEN, -1)

    cv2.rectangle(img, (sx, 90), (W - 20, 152), (34, 28, 22), -1)
    cv2.rectangle(img, (sx, 90), (W - 20, 152), (72, 65, 56), 1)
    cv2.putText(img, title, (sx + 10, 116),
                cv2.FONT_HERSHEY_SIMPLEX, 0.50, YELLOW, 2, cv2.LINE_AA)
    cv2.putText(img, sub, (sx + 10, 139),
                cv2.FONT_HERSHEY_SIMPLEX, 0.39, TEXT_LIGHT, 1, cv2.LINE_AA)

    meta = [
        ("CH0 | J0 BASE_YAW",       0, 180, PURPLE, "0=Cay -> 180=Ro sau"),
        ("CH1 | J1 SHOULDER_PITCH", 0, 180, RED,    "90=dung thang"),
        ("CH2 | J2 ELBOW_PITCH",    0, 180, PURPLE, "90=dung thang"),
        ("CH3 | J3 WRIST_PITCH",    0, 180, PURPLE, "90=dung thang"),
        ("CH4 | J4 WRIST_ROLL",     0, 180, (145, 145, 155), "LOCKED 90 deg"),
        ("CH5 | J5 GRIPPER",       90, 160, GREEN,  "Safe [90..160]"),
    ]
    y0 = 178
    for i, (label, lo, hi, col, hint) in enumerate(meta):
        yy = y0 + i * 54
        ang = angles[i]
        spd = speeds[i]
        cv2.putText(img, label, (sx, yy),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, TEXT_LIGHT, 1, cv2.LINE_AA)
        cv2.putText(img, f"{ang:5.1f}d ({spd:2.0f}d/s)", (sx + 218, yy),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, col, 1, cv2.LINE_AA)
        bx1, bx2 = sx, W - 20
        cv2.rectangle(img, (bx1, yy + 7), (bx2, yy + 20), (38, 42, 50), -1)
        sx1 = bx1 + int((lo / 180.0) * (bx2 - bx1))
        sx2 = bx1 + int((hi / 180.0) * (bx2 - bx1))
        cv2.rectangle(img, (sx1, yy + 7), (sx2, yy + 20), (58, 68, 82), -1)
        mx = bx1 + int((max(0.0, min(180.0, ang)) / 180.0) * (bx2 - bx1))
        cv2.rectangle(img, (mx - 4, yy + 3), (mx + 4, yy + 24), col, -1)
        cv2.putText(img, hint, (sx, yy + 34),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.34, TEXT_MUTED, 1, cv2.LINE_AA)

    # Radar Top-View CH0 (0° -> 180°)
    ty = 512
    cv2.rectangle(img, (sx, ty), (W - 20, ty + 148), (30, 25, 20), -1)
    cv2.rectangle(img, (sx, ty), (W - 20, ty + 148), (65, 60, 52), 1)
    cv2.putText(img, "TOP-VIEW RADAR: CH0 (0 -> 180 DEG)", (sx + 10, ty + 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, CYAN, 1, cv2.LINE_AA)
    cx, cy = sx + 92, ty + 84
    cv2.circle(img, (cx, cy), 42, (70, 78, 90), 1, cv2.LINE_AA)
    cv2.ellipse(img, (cx, cy), (42, 42), 0, 180, 360, PURPLE, 2, cv2.LINE_AA)
    # 0° = phải (+X cây), 180° = trái (-X rổ sau)
    rad = math.radians(angles[0])
    ex = int(cx + 38 * math.cos(rad))
    ey = int(cy - 38 * math.sin(rad))
    cv2.line(img, (cx, cy), (ex, ey), YELLOW, 4, cv2.LINE_AA)
    cv2.circle(img, (cx, cy), 5, TEXT_LIGHT, -1)
    cv2.putText(img, "0 (CAY)", (cx + 46, cy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.34, GREEN, 1, cv2.LINE_AA)
    cv2.putText(img, "180 (RO)", (cx - 88, cy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.34, CYAN, 1, cv2.LINE_AA)
    cv2.putText(img, f"CH0 = {angles[0]:5.1f} deg", (sx + 185, ty + 70),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, YELLOW, 1, cv2.LINE_AA)
    cv2.putText(img, "Xoay cham ~47 d/s", (sx + 185, ty + 94),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, TEXT_MUTED, 1, cv2.LINE_AA)
    cv2.putText(img, "tranh cang day servo", (sx + 185, ty + 112),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, TEXT_MUTED, 1, cv2.LINE_AA)

    cv2.putText(img, "CH5 Gripper: [90..160] | Servo + CAM o TREN", (sx, H - 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, GREEN, 1, cv2.LINE_AA)


def main():
    HOME =       [0.0,   90.0,  90.0,  90.0, 90.0,  90.0]
    APPROACH =   [0.0,  108.0, 112.0, 140.0, 90.0, 155.0]
    GRASP =      [0.0,  108.0, 112.0, 140.0, 90.0, 105.0]
    PULL_DOWN =  [0.0,  114.0, 122.0, 124.0, 90.0, 105.0]
    LIFT_COMP =  [0.0,   94.0,  96.0, 102.0, 90.0, 105.0]
    YAW_BACK =   [180.0, 94.0,  96.0, 102.0, 90.0, 105.0]
    DROP_POSE =  [180.0, 106.0, 118.0, 146.0, 90.0, 105.0]
    RELEASE =    [180.0, 106.0, 118.0, 146.0, 90.0, 155.0]
    RAISE_BACK = [180.0, 90.0,  90.0,  90.0, 90.0,  90.0]
    HOME_END =   [0.0,   90.0,  90.0,  90.0, 90.0,  90.0]

    # Tọa độ trái treo trên cây = đúng tâm ngàm kẹp ở tư thế APPROACH/GRASP
    fruit_home = compute_fk_frames(APPROACH)[5]
    cord_top = np.array([fruit_home[0], fruit_home[1], fruit_home[2] + 10.0])

    # Tọa độ rổ sau = đúng dưới tâm ngàm kẹp ở tư thế DROP_POSE (CH0 = 180°)
    drop_grasp = compute_fk_frames(DROP_POSE)[5]
    basket_center = np.array([drop_grasp[0], drop_grasp[1], 0.0])
    fruit_in_basket = np.array([drop_grasp[0], drop_grasp[1], 2.4])

    # 8 phase (gộp nhẹ Phase 7a+7b và 8a+8b để storyboard 8 khung đầy đủ mọi bước)
    segments = [
        ("PHASE 1: HOME (DOI 3s)",          "Dung thang 90 deg, CH0 = 0 (huong cay)", 3.0, HOME,       HOME,       "attached", 0),
        ("PHASE 2: VUON TOI & MO KEP",      "Servo + CAM o TREN, CH5 -> 155 deg",     2.6, HOME,       APPROACH,   "attached", 1),
        ("PHASE 3: KEP TRAI (GRASP)",       "Dong CH5: 155 -> 105 deg",               1.2, APPROACH,   GRASP,      "attached", 2),
        ("PHASE 4: KEO XUONG TACH KHOP",    "Tach khop xam tren day xanh",            1.4, GRASP,      PULL_DOWN,  "held",     3),
        ("PHASE 5: NANG GON CHUAN BI XOAY", "Thu ve gan truc dung, giam quan tinh",   2.0, PULL_DOWN,  LIFT_COMP,  "held",     4),
        ("PHASE 6: XOAY DE CH0: 0 -> 180",  "Quay cham 180 deg ra ro phia sau",       3.8, LIFT_COMP,  YAW_BACK,   "held",     5),
        ("PHASE 7: VUON RA RO SAU",         "Dua trai ngay tren mieng ro sau (-X)",   1.6, YAW_BACK,   DROP_POSE,  "held",     None),
        ("PHASE 7: THA TRAI VAO RO SAU",    "Mo CH5 -> 155 deg, trai roi vao ro",     1.2, DROP_POSE,  RELEASE,    "falling",  6),
        ("PHASE 8: THU VE TRUC DUNG",       "Dong CH5 -> 90, nang dung thang",        1.6, RELEASE,    RAISE_BACK, "in_basket", None),
        ("PHASE 8: XOAY CH0: 180 -> 0",     "Tra cham de CH0 ve Home 0 deg",          2.6, RAISE_BACK, HOME_END,   "in_basket", 7),
    ]

    total_dur = sum(s[2] for s in segments)
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(str(VIDEO_OUT), fourcc, FPS, (W, H))
    if not writer.isOpened():
        raise RuntimeError("Không mở được VideoWriter mp4v!")

    cam = make_camera(eye=(4.0, -76.0, 44.0), target=(0.0, 0.0, 21.0), fov_deg=46.0)

    elapsed = 0.0
    prev_angles = list(HOME)
    keyframes = {}

    for title, sub, dur, a0, a1, fstate, kf_slot in segments:
        n_frames = max(1, int(round(dur * FPS)))
        cap_k = int(n_frames * (0.55 if kf_slot == 5 else 0.85))
        for k in range(n_frames):
            t_lin = (k + 1) / float(n_frames)
            t_e = ease_in_out(t_lin)
            cur = [a0[i] + (a1[i] - a0[i]) * t_e for i in range(6)]
            speeds = [abs(cur[i] - prev_angles[i]) * FPS for i in range(6)]
            prev_angles = list(cur)

            frame = np.full((H, W, 3), BG_TOP, dtype=np.uint8)
            faces = []
            p_grasp, _, jpts = build_arm_faces(faces, cur)

            if fstate == "attached":
                fpos = fruit_home
                attached = True
            elif fstate == "held":
                fpos = p_grasp
                attached = False
            elif fstate == "falling":
                ft = min(1.0, t_lin / 0.72)
                fpos = np.array([
                    drop_grasp[0],
                    drop_grasp[1],
                    drop_grasp[2] - (drop_grasp[2] - 2.4) * (ft * ft),
                ])
                attached = False
            else:
                fpos = fruit_in_basket
                attached = False

            build_scene_faces(faces, fruit_home, cord_top, basket_center, fpos, attached)
            draw_floor_and_shadows(frame, cam, jpts, cord_top, fpos, attached, basket_center)
            render_faces(frame, faces, cam)

            cv2.putText(frame, "3D SIMULATION: 6-DOF ROBOT ARM (CH0: 0 -> 180 DEG TO REAR BASKET)",
                        (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.58, TEXT_LIGHT, 2, cv2.LINE_AA)
            cv2.putText(frame, "Real kit: Dual-plate J1->J2 | Silver Tube J2->J3 | Red J1 Servo | Flipped-Up Gripper + CAM",
                        (16, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.40, GREEN, 1, cv2.LINE_AA)

            draw_sidebar(frame, title, sub, elapsed, total_dur, cur, speeds)
            writer.write(frame)

            if kf_slot is not None and k == cap_k:
                keyframes[kf_slot] = frame.copy()
            elapsed += 1.0 / FPS

    writer.release()

    # Xuất bảng 8 khung hình 3D (4x2)
    cols, rows = 4, 2
    cw, ch = 480, 270
    board = np.zeros((rows * ch, cols * cw, 3), dtype=np.uint8)
    for i in range(8):
        r, c = i // cols, i % cols
        thumb = cv2.resize(keyframes[i], (cw, ch), interpolation=cv2.INTER_AREA)
        board[r * ch:(r + 1) * ch, c * cw:(c + 1) * cw] = thumb
    cv2.imwrite(str(STORYBOARD_OUT), board, [cv2.IMWRITE_JPEG_QUALITY, 92])

    print(f"3D Video saved: {VIDEO_OUT} ({VIDEO_OUT.stat().st_size / 1024:.1f} KB)")
    print(f"3D Storyboard saved: {STORYBOARD_OUT} ({STORYBOARD_OUT.stat().st_size / 1024:.1f} KB)")
    print(f"Total duration: {total_dur:.2f}s @ {FPS} FPS")
    print(f"Fruit home (+X): ({fruit_home[0]:.1f}, {fruit_home[1]:.1f}, {fruit_home[2]:.1f}) cm")
    print(f"Rear basket (-X): ({basket_center[0]:.1f}, {basket_center[1]:.1f}, 0.0) cm")


if __name__ == "__main__":
    main()
