"""
Huấn luyện mô hình YOLOv8n nhận diện 3 loại trái cây:
  0: xoai    (vàng)
  1: bi_ngo  (cam)
  2: hong    (mix vàng-cam-đỏ)

Chạy:
  py train_yolo.py
"""
from pathlib import Path
from ultralytics import YOLO


def main():
    base_dir = Path(__file__).resolve().parent
    data_yaml = base_dir / "dataset.yaml"

    if not data_yaml.exists():
        raise FileNotFoundError(f"Không tìm thấy file cấu hình dataset: {data_yaml}")

    model = YOLO("yolov8n.pt")
    results = model.train(
        data=str(data_yaml),
        imgsz=416,
        epochs=120,
        patience=30,
        batch=16,
        hsv_h=0.01,
        hsv_s=0.4,
        hsv_v=0.35,
        degrees=15.0,
        scale=0.5,
        fliplr=0.5,
        mosaic=1.0,
        name="fruit_3class",
        project=str(base_dir / "runs" / "detect"),
        exist_ok=True,
    )

    best_pt = base_dir / "runs" / "detect" / "fruit_3class" / "weights" / "best.pt"
    print("\n==============================================")
    print("Huấn luyện hoàn tất!")
    print(f"File trọng số tốt nhất: {best_pt}")
    print("Chạy suy luận tự động bằng lệnh:")
    print(f'  py run_auto_yolo.py --model "{best_pt}"')
    print("==============================================")
    return results


if __name__ == "__main__":
    main()
