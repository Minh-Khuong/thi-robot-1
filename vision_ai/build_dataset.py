"""
Tự động phân loại, cắt/chuẩn hóa kích thước, gán nhãn YOLO 3 class và tạo dataset
từ thư mục nguồn: D:\\Project Robot 1\\All ảnh train

Class ID:
  0: xoai    (vàng)
  1: bi_ngo  (cam)
  2: hong    (mix vàng-cam-đỏ + đài lá xanh)

Không chỉnh sửa bất kỳ file nào trong thư mục nguồn!
Chạy:
  py build_dataset.py
"""
import io
import random
import shutil
import zipfile
from collections import deque
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageOps

SOURCE_DIR = Path(r"D:\Project Robot 1\All ảnh train")
BASE_DIR = Path(__file__).resolve().parent
ORGANIZED_DIR = BASE_DIR / "phan_loai_theo_loai"
PREVIEW_DIR = ORGANIZED_DIR / "_preview_kiem_tra"
DATASET_DIR = BASE_DIR / "dataset"
ZIP_OUT = BASE_DIR / "fruit_3class_yolo_dataset.zip"

CLASS_NAMES = {0: "xoai", 1: "bi_ngo", 2: "hong"}
CLASS_COLORS = {
    0: (250, 204, 21),   # vàng
    1: (251, 146, 60),   # cam
    2: (244, 63, 94),    # đỏ hồng
}

# 24 ảnh chụp chung đã được kiểm tra bằng mắt với ROI (x1, y1, x2, y2) chuẩn hóa [0..1]
MULTI_FRUIT_ROIS = {
    "hong_1797845153987.jpg": [(2, 0.05, 0.44, 0.25, 0.68), (1, 0.65, 0.16, 0.82, 0.33)],
    "hong_1797845176199.jpg": [(2, 0.20, 0.49, 0.36, 0.69), (1, 0.58, 0.68, 0.72, 0.83)],
    "hong_1797845273302.jpg": [(2, 0.13, 0.24, 0.29, 0.46), (2, 0.60, 0.43, 0.72, 0.56), (1, 0.80, 0.68, 0.92, 0.81)],
    "hong_1797845383718.jpg": [(2, 0.32, 0.45, 0.60, 0.85), (1, 0.56, 0.38, 0.85, 0.80)],
    "hong_1797845404979.jpg": [(2, 0.18, 0.28, 0.45, 0.64), (1, 0.40, 0.06, 0.62, 0.36)],
    "hong_1797845444302.jpg": [(1, 0.25, 0.32, 0.50, 0.64), (2, 0.48, 0.28, 0.70, 0.58)],
    "hong_1797845456764.jpg": [(0, 0.08, 0.36, 0.30, 0.72), (1, 0.24, 0.18, 0.46, 0.46), (2, 0.31, 0.36, 0.55, 0.68)],
    "hong_1797845478043.jpg": [(0, 0.03, 0.50, 0.24, 0.82), (1, 0.28, 0.28, 0.48, 0.52), (2, 0.42, 0.72, 0.63, 0.99)],
    "hong_1797845507491.jpg": [(0, 0.09, 0.32, 0.19, 0.48), (2, 0.43, 0.68, 0.54, 0.84), (1, 0.78, 0.37, 0.93, 0.55)],
    "hong_1797845526740.jpg": [(2, 0.09, 0.53, 0.23, 0.72), (1, 0.40, 0.71, 0.58, 0.94)],
    "hong_1797845567864.jpg": [(2, 0.00, 0.60, 0.22, 0.90), (1, 0.82, 0.12, 1.00, 0.35)],
    "hong_1797845618875.jpg": [(2, 0.17, 0.24, 0.34, 0.46), (0, 0.60, 0.45, 0.82, 0.76)],
    "hong_1797845637439.jpg": [(2, 0.21, 0.28, 0.39, 0.50), (0, 0.68, 0.36, 0.89, 0.69)],
    "hong_1797845648977.jpg": [(2, 0.15, 0.39, 0.33, 0.63), (0, 0.48, 0.17, 0.60, 0.32)],
    "hong_1797845686563.jpg": [(2, 0.03, 0.56, 0.24, 0.82), (1, 0.73, 0.26, 0.99, 0.56)],
    "hong_1797845694844.jpg": [(2, 0.08, 0.68, 0.27, 0.90), (1, 0.73, 0.52, 0.97, 0.78)],
    "hong_1797845716676.jpg": [(2, 0.00, 0.46, 0.14, 0.69), (1, 0.65, 0.04, 0.84, 0.28)],
    "hong_1797845735530.jpg": [(2, 0.00, 0.54, 0.18, 0.75), (1, 0.75, 0.25, 0.97, 0.47)],
    "hong_1797846056426.jpg": [(2, 0.00, 0.58, 0.12, 0.80), (2, 0.60, 0.55, 0.79, 0.78)],
    "hong_1797846093331.jpg": [(2, 0.33, 0.43, 0.49, 0.63), (1, 0.73, 0.08, 0.93, 0.32)],
    "hong_1797846298847.jpg": [(2, 0.38, 0.70, 0.53, 0.89), (1, 0.67, 0.18, 0.86, 0.37)],
    "hong_1797846421848.jpg": [(2, 0.18, 0.59, 0.33, 0.79), (1, 0.43, 0.17, 0.63, 0.39)],
    "xoai_1797846188789.jpg": [(0, 0.52, 0.24, 0.68, 0.48), (0, 0.67, 0.78, 0.81, 0.96)],
}

PHONE_MIX_SUFFIX = "ycgi8v1de1.jpg"
PHONE_MIX_ROIS = [(2, 0.00, 0.46, 0.16, 0.61), (0, 0.48, 0.49, 0.72, 0.73)]

# Sửa tay chính xác tuyệt đối đã kiểm tra bằng lưới 5% (fix_01..fix_06):
# "ten_file.jpg": [(cls_id, x1, y1, x2, y2), ...]
MANUAL_OVERRIDES = {
    # ESP32-CAM xoai (bị lóa sáng phần trên)
    "esp_xoai_01.jpg": [(0, 0.42, 0.41, 0.56, 0.56)],
    "esp_xoai_02.jpg": [(0, 0.30, 0.21, 0.52, 0.58)],
    "esp_xoai_03.jpg": [(0, 0.59, 0.26, 0.82, 0.64)],
    # ESP32-CAM bi_ngo (bị lóa sáng phần trên)
    "esp_bi_ngo_01.jpg": [(1, 0.28, 0.31, 0.81, 0.82)],
    "esp_bi_ngo_06.jpg": [(1, 0.10, 0.08, 0.53, 0.60)],
    "esp_bi_ngo_07.jpg": [(1, 0.17, 0.36, 0.43, 0.67)],
    "esp_bi_ngo_08.jpg": [(1, 0.40, 0.37, 0.63, 0.68)],
    "esp_bi_ngo_09.jpg": [(1, 0.29, 0.41, 0.62, 0.78)],
    "esp_bi_ngo_14.jpg": [(1, 0.33, 0.16, 0.68, 0.55)],
    "esp_bi_ngo_15.jpg": [(1, 0.35, 0.31, 0.61, 0.64)],
    "esp_bi_ngo_16.jpg": [(1, 0.37, 0.57, 0.56, 0.77)],
    # Phone bi_ngo (siết chặt không dính da tay)
    "phone_bi_ngo_12.jpg": [(1, 0.24, 0.52, 0.47, 0.69)],
    "phone_bi_ngo_14.jpg": [(1, 0.36, 0.53, 0.56, 0.67)],
    # ESP32-CAM hong (bị lóa sáng phần trên / mất đài lá)
    "esp_hong_05.jpg": [(2, 0.25, 0.48, 0.44, 0.75)],
    "esp_hong_09.jpg": [(2, 0.51, 0.47, 0.63, 0.64)],
    "esp_hong_10.jpg": [(2, 0.18, 0.37, 0.32, 0.52)],
    "esp_hong_12.jpg": [(2, 0.48, 0.17, 0.71, 0.47)],
    # ESP32-CAM chụp chung (mix)
    "esp_mix_01.jpg": [(2, 0.06, 0.44, 0.22, 0.66), (1, 0.67, 0.17, 0.78, 0.32)],
    "esp_mix_04.jpg": [(2, 0.36, 0.47, 0.59, 0.80), (1, 0.56, 0.40, 0.79, 0.74)],
    "esp_mix_09.jpg": [(0, 0.11, 0.33, 0.17, 0.45), (2, 0.45, 0.69, 0.53, 0.83), (1, 0.80, 0.38, 0.91, 0.53)],
    "esp_mix_10.jpg": [(2, 0.11, 0.54, 0.20, 0.69), (1, 0.43, 0.73, 0.55, 0.89)],
    "esp_mix_11.jpg": [(2, 0.01, 0.61, 0.19, 0.84), (1, 0.83, 0.14, 1.00, 0.33)],
    "esp_mix_12.jpg": [(2, 0.20, 0.28, 0.31, 0.44), (0, 0.63, 0.46, 0.78, 0.74)],
    "esp_mix_14.jpg": [(2, 0.17, 0.41, 0.30, 0.60), (0, 0.50, 0.18, 0.57, 0.30)],
    "esp_mix_15.jpg": [(2, 0.04, 0.56, 0.20, 0.76), (1, 0.76, 0.28, 0.98, 0.54)],
    "esp_mix_16.jpg": [(2, 0.11, 0.68, 0.24, 0.85), (1, 0.75, 0.54, 0.95, 0.76)],
    "esp_mix_17.jpg": [(2, 0.00, 0.49, 0.11, 0.66), (1, 0.67, 0.08, 0.82, 0.26)],
    "esp_mix_18.jpg": [(2, 0.02, 0.56, 0.15, 0.73), (1, 0.78, 0.27, 0.95, 0.45)],
    "esp_mix_19.jpg": [(2, 0.00, 0.60, 0.09, 0.76), (2, 0.63, 0.56, 0.76, 0.74)],
    "esp_mix_20.jpg": [(2, 0.35, 0.45, 0.46, 0.61), (1, 0.75, 0.10, 0.91, 0.31)],
    "esp_mix_21.jpg": [(2, 0.40, 0.71, 0.50, 0.86), (1, 0.69, 0.20, 0.84, 0.36)],
    "esp_mix_22.jpg": [(2, 0.20, 0.61, 0.31, 0.74), (1, 0.45, 0.18, 0.61, 0.37)],
    "esp_mix_23.jpg": [(0, 0.53, 0.25, 0.65, 0.47), (0, 0.69, 0.80, 0.78, 0.95)],
}


def rgb_to_hsv_np(arr_rgb: np.ndarray):
    arr = arr_rgb.astype(np.float32) / 255.0
    r, g, b = arr[..., 0], arr[..., 1], arr[..., 2]
    mx = np.maximum(np.maximum(r, g), b)
    mn = np.minimum(np.minimum(r, g), b)
    diff = mx - mn

    h = np.zeros_like(mx)
    nz = diff > 1e-6
    mask_r = nz & (mx == r)
    mask_g = nz & (mx == g)
    mask_b = nz & (mx == b)
    h[mask_r] = ((g[mask_r] - b[mask_r]) / diff[mask_r]) % 6.0
    h[mask_g] = ((b[mask_g] - r[mask_g]) / diff[mask_g]) + 2.0
    h[mask_b] = ((r[mask_b] - g[mask_b]) / diff[mask_b]) + 4.0
    h = h * 60.0

    s = np.where(mx > 1e-6, diff / np.maximum(mx, 1e-6), 0.0)
    v = mx
    return h, s, v


def fruit_mask(h: np.ndarray, s: np.ndarray, v: np.ndarray, cls_id: int) -> np.ndarray:
    if cls_id == 0:  # xoai: vàng tươi
        return (h >= 34.0) & (h <= 72.0) & (s >= 0.46) & (v >= 0.46)
    elif cls_id == 1:  # bi_ngo: cam tươi (loại da người S thấp và quả châu đỏ đậm)
        return (h >= 5.0) & (h <= 46.0) & (s >= 0.54) & (v >= 0.45)
    else:  # hong: thân vàng-cam-đỏ cam bão hòa cao
        return ((h <= 64.0) | (h >= 350.0)) & (s >= 0.50) & (v >= 0.42)


def calyx_green_mask(h: np.ndarray, s: np.ndarray, v: np.ndarray) -> np.ndarray:
    # Đài lá xanh của trái hồng sáng hơn và ngả vàng-lục hơn lá thông
    return (h >= 66.0) & (h <= 122.0) & (s >= 0.36) & (v >= 0.42)


def find_components(mask: np.ndarray, min_pixels: int = 8):
    hh, ww = mask.shape
    visited = np.zeros((hh, ww), dtype=np.uint8)
    comps = []
    ys, xs = np.nonzero(mask)
    for y0, x0 in zip(ys, xs):
        if visited[y0, x0]:
            continue
        q = deque([(int(y0), int(x0))])
        visited[y0, x0] = 1
        min_x = max_x = int(x0)
        min_y = max_y = int(y0)
        area = 0
        while q:
            cy, cx = q.popleft()
            area += 1
            if cx < min_x: min_x = cx
            if cx > max_x: max_x = cx
            if cy < min_y: min_y = cy
            if cy > max_y: max_y = cy
            for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                ny, nx = cy + dy, cx + dx
                if 0 <= ny < hh and 0 <= nx < ww and not visited[ny, nx] and mask[ny, nx]:
                    visited[ny, nx] = 1
                    q.append((ny, nx))
        if area >= min_pixels:
            comps.append((area, min_x, min_y, max_x, max_y))
    return comps


def clamp01(val: float) -> float:
    return max(0.0, min(1.0, float(val)))


def expand_hong_calyx(h, s, v, x1, y1, x2, y2):
    H, W = h.shape
    bw = max(1, x2 - x1)
    bh = max(1, y2 - y1)
    cx1 = max(0, int(x1 - bw * 0.12))
    cx2 = min(W, int(x2 + bw * 0.12))
    cy1 = max(0, int(y1 - bh * 0.34))
    cy2 = min(H, int(y1 + bh * 0.22))
    if cy2 <= cy1 or cx2 <= cx1:
        return x1, y1, x2, y2

    gmask = calyx_green_mask(h[cy1:cy2, cx1:cx2], s[cy1:cy2, cx1:cx2], v[cy1:cy2, cx1:cx2])
    ys, xs = np.nonzero(gmask)
    min_calyx_px = max(6, int(0.008 * bw * bh))
    if len(ys) >= min_calyx_px:
        # Chỉ lấy các pixel xanh tập trung gần phần đỉnh quả
        gy_top = cy1 + int(np.percentile(ys, 8))
        gx_left = cx1 + int(np.percentile(xs, 5))
        gx_right = cx1 + int(np.percentile(xs, 95))
        y1 = min(y1, gy_top)
        x1 = min(x1, gx_left)
        x2 = max(x2, gx_right)
    return x1, y1, x2, y2


def detect_single_box(h, s, v, cls_id: int, pad_ratio: float = 0.03):
    H, W = h.shape
    mask = fruit_mask(h, s, v, cls_id)

    # Giảm 2x để BFS nhanh và khử nhiễu điểm lẻ
    step = 2 if max(H, W) <= 480 else 4
    small = mask[::step, ::step]
    comps = find_components(small, min_pixels=max(6, int(0.0008 * small.size)))
    if not comps:
        # Thử nới nhẹ ngưỡng S/V cho ảnh bị mờ hoặc ngược sáng
        if cls_id == 0:
            mask = (h >= 30.0) & (h <= 75.0) & (s >= 0.34) & (v >= 0.38)
        elif cls_id == 1:
            mask = (h >= 4.0) & (h <= 50.0) & (s >= 0.40) & (v >= 0.35)
        else:
            mask = ((h <= 68.0) | (h >= 345.0)) & (s >= 0.36) & (v >= 0.34)
        small = mask[::step, ::step]
        comps = find_components(small, min_pixels=4)

    if not comps:
        return None

    sh, sw = small.shape
    def score_comp(c):
        area, x1, y1, x2, y2 = c
        cx = (x1 + x2) / 2.0 / sw
        cy = (y1 + y2) / 2.0 / sh
        dist = ((cx - 0.5) ** 2 + (cy - 0.5) ** 2) ** 0.5
        # Ưu tiên cụm lớn và gần trung tâm (giảm ưu tiên chùm quả đỏ sát góc)
        weight = max(0.35, 1.15 - 0.9 * dist)
        return area * weight

    best = max(comps, key=score_comp)
    _, sx1, sy1, sx2, sy2 = best

    x1 = max(0, sx1 * step)
    y1 = max(0, sy1 * step)
    x2 = min(W - 1, (sx2 + 1) * step)
    y2 = min(H - 1, (sy2 + 1) * step)

    # Tinh chỉnh chặt lại trên mask độ phân giải gốc trong vùng vừa tìm
    rmask = mask[y1:y2 + 1, x1:x2 + 1]
    ry, rx = np.nonzero(rmask)
    if len(ry) >= 10:
        nx1 = x1 + int(rx.min())
        nx2 = x1 + int(rx.max())
        ny1 = y1 + int(ry.min())
        ny2 = y1 + int(ry.max())
        x1, y1, x2, y2 = nx1, ny1, nx2, ny2

    if cls_id == 2:
        x1, y1, x2, y2 = expand_hong_calyx(h, s, v, x1, y1, x2, y2)

    bw = x2 - x1
    bh = y2 - y1
    px = max(2, int(bw * pad_ratio))
    py = max(2, int(bh * pad_ratio))
    return (
        cls_id,
        clamp01((x1 - px) / W),
        clamp01((y1 - py) / H),
        clamp01((x2 + px) / W),
        clamp01((y2 + py) / H),
    )


def detect_roi_box(h, s, v, cls_id: int, roi, pad_ratio: float = 0.04):
    H, W = h.shape
    rx1 = max(0, int(roi[0] * W))
    ry1 = max(0, int(roi[1] * H))
    rx2 = min(W, max(rx1 + 4, int(roi[2] * W)))
    ry2 = min(H, max(ry1 + 4, int(roi[3] * H)))

    sub_h = h[ry1:ry2, rx1:rx2]
    sub_s = s[ry1:ry2, rx1:rx2]
    sub_v = v[ry1:ry2, rx1:rx2]
    sub_mask = fruit_mask(sub_h, sub_s, sub_v, cls_id)

    comps = find_components(sub_mask, min_pixels=8)
    if not comps:
        # Nới ngưỡng trong ROI đã khoanh tay
        if cls_id == 0:
            sub_mask = (sub_h >= 28.0) & (sub_h <= 78.0) & (sub_s >= 0.30) & (sub_v >= 0.42)
        elif cls_id == 1:
            sub_mask = (sub_h >= 2.0) & (sub_h <= 52.0) & (sub_s >= 0.35) & (sub_v >= 0.34)
        else:
            sub_mask = ((sub_h <= 68.0) | (sub_h >= 342.0)) & (sub_s >= 0.32) & (sub_v >= 0.32)
        comps = find_components(sub_mask, min_pixels=6)

    if not comps:
        # Fallback chính ROI đã kiểm tra mắt
        return (cls_id, roi[0], roi[1], roi[2], roi[3], True)

    best = max(comps, key=lambda c: c[0])
    _, bx1, by1, bx2, by2 = best
    x1 = rx1 + bx1
    y1 = ry1 + by1
    x2 = rx1 + bx2
    y2 = ry1 + by2

    if cls_id == 2:
        x1, y1, x2, y2 = expand_hong_calyx(h, s, v, x1, y1, x2, y2)

    bw = x2 - x1
    bh = y2 - y1
    px = max(2, int(bw * pad_ratio))
    py = max(2, int(bh * pad_ratio))
    return (
        cls_id,
        clamp01((x1 - px) / W),
        clamp01((y1 - py) / H),
        clamp01((x2 + px) / W),
        clamp01((y2 + py) / H),
        False,
    )


def resize_max_side(im: Image.Image, max_side: int = 640) -> Image.Image:
    w, h = im.size
    if max(w, h) <= max_side:
        return im
    scale = max_side / float(max(w, h))
    return im.resize((int(round(w * scale)), int(round(h * scale))), Image.Resampling.LANCZOS)


def box_to_yolo_line(box) -> str:
    cls_id, x1, y1, x2, y2 = box
    x1, x2 = min(x1, x2), max(x1, x2)
    y1, y2 = min(y1, y2), max(y1, y2)
    cx = clamp01((x1 + x2) / 2.0)
    cy = clamp01((y1 + y2) / 2.0)
    bw = clamp01(x2 - x1)
    bh = clamp01(y2 - y1)
    return f"{int(cls_id)} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}"


def make_preview_sheets(items, cols=4, rows=4, cell_w=360, cell_h=290):
    if PREVIEW_DIR.exists():
        shutil.rmtree(PREVIEW_DIR)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

    per_page = cols * rows
    sheet_paths = []
    for start in range(0, len(items), per_page):
        chunk = items[start:start + per_page]
        sheet = Image.new("RGB", (cols * cell_w, rows * cell_h), (18, 22, 28))
        draw = ImageDraw.Draw(sheet)
        for idx, rec in enumerate(chunk):
            r, c = idx // cols, idx % cols
            x0, y0 = c * cell_w, r * cell_h
            im = rec["im"].copy()
            idraw = ImageDraw.Draw(im)
            W, H = im.size
            for cls_id, bx1, by1, bx2, by2 in rec["boxes"]:
                col = CLASS_COLORS[cls_id]
                px1, py1, px2, py2 = int(bx1 * W), int(by1 * H), int(bx2 * W), int(by2 * H)
                idraw.rectangle([px1, py1, px2, py2], outline=col, width=max(2, W // 160))
                tag = CLASS_NAMES[cls_id]
                tw = len(tag) * 6 + 6
                ty = max(0, py1 - 13)
                idraw.rectangle([px1, ty, px1 + tw, ty + 13], fill=col)
                idraw.text((px1 + 3, ty + 1), tag, fill=(10, 10, 10))

            im_fit = ImageOps.contain(im, (cell_w - 8, cell_h - 28))
            ox = x0 + (cell_w - im_fit.width) // 2
            oy = y0 + 24 + (cell_h - 28 - im_fit.height) // 2
            sheet.paste(im_fit, (ox, oy))

            header_col = (55, 45, 30) if rec["split"] == "val" else (30, 38, 48)
            draw.rectangle([x0, y0, x0 + cell_w - 1, y0 + 22], fill=header_col)
            title = f"{rec['out_name']} [{rec['split'].upper()}] ({len(rec['boxes'])})"
            draw.text((x0 + 5, y0 + 5), title[:48], fill=(255, 255, 200))
            draw.rectangle([x0, y0, x0 + cell_w - 1, y0 + cell_h - 1], outline=(70, 82, 96))

        sp = PREVIEW_DIR / f"preview_{start // per_page + 1:02d}.jpg"
        sheet.save(sp, quality=90)
        sheet_paths.append(sp)
    return sheet_paths


def main():
    if not SOURCE_DIR.exists():
        raise FileNotFoundError(f"Không tìm thấy thư mục nguồn: {SOURCE_DIR}")

    # Xóa sạch output cũ để chạy lại tái lập 100%
    if ORGANIZED_DIR.exists():
        shutil.rmtree(ORGANIZED_DIR)
    if DATASET_DIR.exists():
        shutil.rmtree(DATASET_DIR)

    for sub in ("xoai", "bi_ngo", "hong", "chup_chung"):
        (ORGANIZED_DIR / sub).mkdir(parents=True, exist_ok=True)
    for split in ("train", "val"):
        (DATASET_DIR / "images" / split).mkdir(parents=True, exist_ok=True)
        (DATASET_DIR / "labels" / split).mkdir(parents=True, exist_ok=True)

    records = []
    fallbacks = []

    def add_record(im, bucket, folder, out_name, orig_name, target_cls=None, rois=None):
        im = resize_max_side(ImageOps.exif_transpose(im).convert("RGB"), max_side=640)
        arr = np.asarray(im)
        h, s, v = rgb_to_hsv_np(arr)

        if out_name in MANUAL_OVERRIDES:
            boxes = list(MANUAL_OVERRIDES[out_name])
        elif rois is not None:
            boxes = []
            for cls_id, rx1, ry1, rx2, ry2 in rois:
                bx = detect_roi_box(h, s, v, cls_id, (rx1, ry1, rx2, ry2))
                if bx[5]:
                    fallbacks.append((out_name, orig_name, CLASS_NAMES[cls_id], (rx1, ry1, rx2, ry2)))
                boxes.append(bx[:5])
        else:
            b = detect_single_box(h, s, v, target_cls)
            if b is None:
                fallbacks.append((out_name, orig_name, CLASS_NAMES[target_cls], "EMPTY"))
                boxes = []
            else:
                boxes = [b]

        records.append({
            "im": im,
            "bucket": bucket,
            "folder": folder,
            "out_name": out_name,
            "orig_name": orig_name,
            "boxes": boxes,
            "split": "train",
        })

    # 1. Đọc 59 ảnh ESP32-CAM rời
    esp_files = sorted([p for p in SOURCE_DIR.iterdir() if p.is_file() and p.suffix.lower() == ".jpg"])
    counters = {"esp_xoai": 0, "esp_bi_ngo": 0, "esp_hong": 0, "esp_mix": 0}
    for p in esp_files:
        im = Image.open(p)
        if p.name in MULTI_FRUIT_ROIS:
            counters["esp_mix"] += 1
            out_name = f"esp_mix_{counters['esp_mix']:02d}.jpg"
            add_record(im, "esp_mix", "chup_chung", out_name, p.name, rois=MULTI_FRUIT_ROIS[p.name])
        elif p.name.startswith("xoai_"):
            counters["esp_xoai"] += 1
            out_name = f"esp_xoai_{counters['esp_xoai']:02d}.jpg"
            add_record(im, "esp_xoai", "xoai", out_name, p.name, target_cls=0)
        elif p.name.startswith("bi_ngo_"):
            counters["esp_bi_ngo"] += 1
            out_name = f"esp_bi_ngo_{counters['esp_bi_ngo']:02d}.jpg"
            add_record(im, "esp_bi_ngo", "bi_ngo", out_name, p.name, target_cls=1)
        elif p.name.startswith("hong_"):
            counters["esp_hong"] += 1
            out_name = f"esp_hong_{counters['esp_hong']:02d}.jpg"
            add_record(im, "esp_hong", "hong", out_name, p.name, target_cls=2)

    # 2. Đọc 104 ảnh điện thoại từ 3 file zip
    zip_specs = [
        ("Xoài.zip", "phone_xoai", "xoai", 0),
        ("Bí Ngô.zip", "phone_bi_ngo", "bi_ngo", 1),
        ("Hồng.zip", "phone_hong", "hong", 2),
    ]
    p_counters = {"phone_xoai": 0, "phone_bi_ngo": 0, "phone_hong": 0, "phone_mix": 0}
    for zname, bucket, folder, cls_id in zip_specs:
        zp = SOURCE_DIR / zname
        with zipfile.ZipFile(zp) as zf:
            names = sorted([n for n in zf.namelist() if not n.endswith("/") and "__MACOSX" not in n and n.lower().endswith(".jpg")])
            for n in names:
                im = Image.open(io.BytesIO(zf.read(n)))
                if zname == "Xoài.zip" and n.endswith(PHONE_MIX_SUFFIX):
                    p_counters["phone_mix"] += 1
                    out_name = f"phone_mix_{p_counters['phone_mix']:02d}.jpg"
                    add_record(im, "phone_mix", "chup_chung", out_name, f"{zname}/{n}", rois=PHONE_MIX_ROIS)
                else:
                    p_counters[bucket] += 1
                    out_name = f"{bucket}_{p_counters[bucket]:02d}.jpg"
                    add_record(im, bucket, folder, out_name, f"{zname}/{n}", target_cls=cls_id)

    # 3. Stratified 80/20 split (seed=42)
    rng = random.Random(42)
    by_bucket = {}
    for rec in records:
        by_bucket.setdefault(rec["bucket"], []).append(rec)

    for bucket, group in sorted(by_bucket.items()):
        shuffled = list(group)
        rng.shuffle(shuffled)
        if len(shuffled) == 1:
            n_val = 0
        else:
            n_val = max(1, int(round(len(shuffled) * 0.20)))
        for idx, rec in enumerate(shuffled):
            rec["split"] = "val" if idx < n_val else "train"

    # 4. Ghi file ảnh phân loại + dataset YOLO + labels
    mix_lines = [
        "DANH SÁCH 24 ẢNH CHỤP CHUNG (ĐÃ TÁCH TỪ HONG/XOAI/PHONE)",
        "=" * 68,
    ]
    class_counts = {"train": {0: 0, 1: 0, 2: 0}, "val": {0: 0, 1: 0, 2: 0}}
    split_counts = {"train": 0, "val": 0}
    folder_counts = {}

    for rec in records:
        out_name = rec["out_name"]
        stem = Path(out_name).stem
        split = rec["split"]

        # Lưu vào thư mục phân loại theo loại để người dùng dễ xem
        rec["im"].save(ORGANIZED_DIR / rec["folder"] / out_name, quality=92)
        folder_counts[rec["folder"]] = folder_counts.get(rec["folder"], 0) + 1

        # Lưu vào dataset YOLO
        rec["im"].save(DATASET_DIR / "images" / split / out_name, quality=92)
        label_lines = [box_to_yolo_line(b) for b in rec["boxes"]]
        (DATASET_DIR / "labels" / split / f"{stem}.txt").write_text("\n".join(label_lines) + ("\n" if label_lines else ""), encoding="utf-8")

        split_counts[split] += 1
        for b in rec["boxes"]:
            class_counts[split][int(b[0])] += 1

        if rec["folder"] == "chup_chung":
            desc = ", ".join(CLASS_NAMES[int(b[0])] for b in rec["boxes"])
            mix_lines.append(f"{out_name:18s} | {rec['orig_name']:28s} | [{desc}]")

    (ORGANIZED_DIR / "danh_sach_chup_chung.txt").write_text("\n".join(mix_lines) + "\n", encoding="utf-8")

    # Ghi dataset.yaml self-contained bên trong dataset/ cho Colab
    colab_yaml = (
        "path: .\n"
        "train: images/train\n"
        "val: images/val\n\n"
        "names:\n"
        "  0: xoai\n"
        "  1: bi_ngo\n"
        "  2: hong\n"
    )
    (DATASET_DIR / "dataset.yaml").write_text(colab_yaml, encoding="utf-8")

    # 5. Tạo preview contact sheets (4x4 = 16 ảnh/sheet)
    # Sắp xếp gọn: xoai -> bi_ngo -> hong -> chup_chung
    order = {"xoai": 0, "bi_ngo": 1, "hong": 2, "chup_chung": 3}
    sorted_recs = sorted(records, key=lambda r: (order[r["folder"]], r["out_name"]))
    sheets = make_preview_sheets(sorted_recs, cols=4, rows=4)

    # 6. Đóng gói fruit_3class_yolo_dataset.zip
    if ZIP_OUT.exists():
        ZIP_OUT.unlink()
    with zipfile.ZipFile(ZIP_OUT, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for p in sorted(DATASET_DIR.rglob("*")):
            if p.is_file():
                zf.write(p, arcname=p.relative_to(DATASET_DIR).as_posix())

    # 7. In báo cáo tóm tắt
    print(f"Tổng số ảnh đã xử lý: {len(records)}")
    print("Phân loại thư mục:", folder_counts)
    print("Chia tập train/val:", split_counts)
    print("Số bounding box theo class:")
    for sp in ("train", "val"):
        c = class_counts[sp]
        print(f"  {sp:5s}: xoai={c[0]}, bi_ngo={c[1]}, hong={c[2]} (tổng {sum(c.values())})")
    print(f"Preview sheets: {len(sheets)} file tại {PREVIEW_DIR}")
    print(f"Zip Colab: {ZIP_OUT} ({ZIP_OUT.stat().st_size / (1024*1024):.2f} MB)")
    print(f"Fallbacks / Empty boxes: {len(fallbacks)}")
    for fb in fallbacks:
        print("  FALLBACK:", fb)


if __name__ == "__main__":
    main()
