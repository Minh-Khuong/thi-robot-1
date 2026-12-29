"""
Tạo dataset_v2 từ dataset đã kiểm tra 100% tại vision_ai/dataset/
Mục tiêu: cân bằng domain giữa ảnh điện thoại sắc nét và ảnh ESP32-CAM hơi mờ,
tăng trọng số cho các mẫu ESP32-CAM (đặc biệt là esp_xoai_*) mà KHÔNG gây rò rỉ dữ liệu
sang tập validation (giữ nguyên 33 ảnh val gốc không augment).

Chạy:
  py build_dataset_v2.py
"""
import io
import random
import shutil
import zipfile
from pathlib import Path

from PIL import Image, ImageEnhance, ImageFilter

BASE_DIR = Path(__file__).resolve().parent
SRC_DATASET = BASE_DIR / "dataset"
DST_DATASET = BASE_DIR / "dataset_v2"
ZIP_OUT = BASE_DIR / "fruit_3class_yolo_dataset_v2.zip"

CLASS_NAMES = {0: "xoai", 1: "bi_ngo", 2: "hong"}


def jpeg_roundtrip(im: Image.Image, quality: int) -> Image.Image:
    buf = io.BytesIO()
    im.save(buf, format="JPEG", quality=quality)
    buf.seek(0)
    return Image.open(buf).convert("RGB")


def make_esp_sim(im: Image.Image) -> Image.Image:
    """Mô phỏng đặc tính ống kính OV2640 QVGA trên ảnh điện thoại."""
    w, h = im.size
    # Downsample về mức chi tiết QVGA (~240x320) giữ đúng tỉ lệ khung
    if h >= w:
        dw, dh = 240, max(1, int(round(240 * h / w)))
    else:
        dw, dh = 320, max(1, int(round(320 * h / w)))
    low = im.resize((dw, dh), Image.Resampling.BILINEAR)
    up = low.resize((w, h), Image.Resampling.BILINEAR)
    up = up.filter(ImageFilter.GaussianBlur(radius=0.7))
    up = ImageEnhance.Brightness(up).enhance(1.08)
    return up


def count_boxes_by_class(label_dir: Path):
    counts = {0: 0, 1: 0, 2: 0}
    for lp in sorted(label_dir.glob("*.txt")):
        for ln in lp.read_text(encoding="utf-8").splitlines():
            ln = ln.strip()
            if not ln:
                continue
            cls_id = int(ln.split()[0])
            counts[cls_id] = counts.get(cls_id, 0) + 1
    return counts


def main():
    if not SRC_DATASET.exists():
        raise FileNotFoundError(f"Không tìm thấy dataset nguồn: {SRC_DATASET}")

    if DST_DATASET.exists():
        shutil.rmtree(DST_DATASET)

    for split in ("train", "val"):
        (DST_DATASET / "images" / split).mkdir(parents=True, exist_ok=True)
        (DST_DATASET / "labels" / split).mkdir(parents=True, exist_ok=True)

    rng = random.Random(42)

    # 1. Copy nguyên vẹn 33 ảnh val (tuyệt đối KHÔNG augment để đánh giá khách quan)
    val_imgs = sorted((SRC_DATASET / "images" / "val").glob("*.jpg"))
    for ip in val_imgs:
        lp = SRC_DATASET / "labels" / "val" / f"{ip.stem}.txt"
        shutil.copy2(ip, DST_DATASET / "images" / "val" / ip.name)
        shutil.copy2(lp, DST_DATASET / "labels" / "val" / lp.name)

    # 2. Copy 130 ảnh train gốc + tạo các biến thể cân bằng domain (chỉ trên tập train)
    train_imgs = sorted((SRC_DATASET / "images" / "train").glob("*.jpg"))
    aug_stats = {"esp_xoai_aug": 0, "esp_other_aug": 0, "phone_espsim": 0}

    phone_by_group = {}

    for ip in train_imgs:
        lp = SRC_DATASET / "labels" / "train" / f"{ip.stem}.txt"
        lbl_text = lp.read_text(encoding="utf-8")

        # Bản gốc
        shutil.copy2(ip, DST_DATASET / "images" / "train" / ip.name)
        shutil.copy2(lp, DST_DATASET / "labels" / "train" / lp.name)

        stem = ip.stem
        im = Image.open(ip).convert("RGB")

        if stem.startswith("esp_xoai_"):
            # 3 biến thể cho esp_xoai_* (đang ít mẫu nhất)
            v1 = ImageEnhance.Brightness(im).enhance(1.08)
            v1 = ImageEnhance.Contrast(v1).enhance(1.08)
            v1.save(DST_DATASET / "images" / "train" / f"{stem}_v1.jpg", quality=92)
            (DST_DATASET / "labels" / "train" / f"{stem}_v1.txt").write_text(lbl_text, encoding="utf-8")

            v2 = ImageEnhance.Brightness(im).enhance(0.90)
            v2 = ImageEnhance.Sharpness(v2).enhance(1.2)
            v2.save(DST_DATASET / "images" / "train" / f"{stem}_v2.jpg", quality=92)
            (DST_DATASET / "labels" / "train" / f"{stem}_v2.txt").write_text(lbl_text, encoding="utf-8")

            v3 = im.filter(ImageFilter.GaussianBlur(radius=0.6))
            v3 = jpeg_roundtrip(v3, quality=65)
            v3.save(DST_DATASET / "images" / "train" / f"{stem}_v3.jpg", quality=65)
            (DST_DATASET / "labels" / "train" / f"{stem}_v3.txt").write_text(lbl_text, encoding="utf-8")
            aug_stats["esp_xoai_aug"] += 3

        elif stem.startswith("esp_"):
            # 1 biến thể tăng trọng số cho mọi ảnh ESP32-CAM còn lại
            b_fac = rng.uniform(0.90, 1.12)
            c_fac = rng.uniform(0.92, 1.10)
            v1 = ImageEnhance.Brightness(im).enhance(b_fac)
            v1 = ImageEnhance.Contrast(v1).enhance(c_fac)
            v1.save(DST_DATASET / "images" / "train" / f"{stem}_v1.jpg", quality=90)
            (DST_DATASET / "labels" / "train" / f"{stem}_v1.txt").write_text(lbl_text, encoding="utf-8")
            aug_stats["esp_other_aug"] += 1

        elif stem.startswith("phone_"):
            # Gom theo nhóm lớp để chọn chính xác 50% mỗi loại (deterministic)
            parts = stem.split("_")
            grp = "_".join(parts[:-1])  # phone_xoai | phone_bi_ngo | phone_hong | phone_mix
            phone_by_group.setdefault(grp, []).append((ip, lp))

    # Tạo bản mô phỏng ESP32-CAM cho 50% ảnh điện thoại mỗi nhóm
    for grp, pairs in sorted(phone_by_group.items()):
        pairs_sorted = sorted(pairs, key=lambda x: x[0].name)
        n_pick = max(1, len(pairs_sorted) // 2)
        for ip, lp in pairs_sorted[:n_pick]:
            im = Image.open(ip).convert("RGB")
            sim = make_esp_sim(im)
            out_stem = f"{ip.stem}_espsim"
            sim.save(DST_DATASET / "images" / "train" / f"{out_stem}.jpg", quality=55)
            shutil.copy2(lp, DST_DATASET / "labels" / "train" / f"{out_stem}.txt")
            aug_stats["phone_espsim"] += 1

    # 3. Ghi dataset.yaml self-contained bên trong dataset_v2/
    yaml_text = (
        "path: .\n"
        "train: images/train\n"
        "val: images/val\n\n"
        "names:\n"
        "  0: xoai\n"
        "  1: bi_ngo\n"
        "  2: hong\n"
    )
    (DST_DATASET / "dataset.yaml").write_text(yaml_text, encoding="utf-8")

    # 4. Đóng gói fruit_3class_yolo_dataset_v2.zip
    if ZIP_OUT.exists():
        ZIP_OUT.unlink()
    with zipfile.ZipFile(ZIP_OUT, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for p in sorted(DST_DATASET.rglob("*")):
            if p.is_file():
                zf.write(p, arcname=p.relative_to(DST_DATASET).as_posix())

    # 5. In báo cáo
    n_train = len(list((DST_DATASET / "images" / "train").glob("*.jpg")))
    n_val = len(list((DST_DATASET / "images" / "val").glob("*.jpg")))
    tr_cls = count_boxes_by_class(DST_DATASET / "labels" / "train")
    va_cls = count_boxes_by_class(DST_DATASET / "labels" / "val")

    print(f"Dataset V2 created at: {DST_DATASET}")
    print(f"Augmentation stats: {aug_stats}")
    print(f"Images -> train: {n_train} (gốc {len(train_imgs)} + aug {sum(aug_stats.values())}), val: {n_val}")
    print(f"Boxes train: xoai={tr_cls[0]}, bi_ngo={tr_cls[1]}, hong={tr_cls[2]} (tổng {sum(tr_cls.values())})")
    print(f"Boxes val  : xoai={va_cls[0]}, bi_ngo={va_cls[1]}, hong={va_cls[2]} (tổng {sum(va_cls.values())})")
    print(f"ZIP V2: {ZIP_OUT} ({ZIP_OUT.stat().st_size / (1024 * 1024):.2f} MB)")


if __name__ == "__main__":
    main()
