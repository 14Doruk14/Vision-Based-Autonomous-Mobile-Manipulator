"""B9 P6: YOLO11n'i Gazebo görüntüleriyle eğit (aktarımlı öğrenme: COCO ağırlıklarından başla)."""
import os
import shutil
import sys

import torch

from ultralytics import YOLO

KLASOR = os.path.dirname(os.path.abspath(__file__))
MODELLER = os.path.join(KLASOR, "..", "modeller")
HAZIR = os.path.join(MODELLER, "yolo11n.pt")
RASTGELE = len(sys.argv) > 1 and sys.argv[1] == "rastgele"   # 'python adim4i_egit.py rastgele'
VERI = os.path.join(KLASOR, "..", "olcumler", "yolo_rastgele" if RASTGELE else "yolo", "data.yaml")
GPU = torch.cuda.is_available()          # yolo_gpu ortamında True (RTX 5070), yolov8 ortamında False

if __name__ == "__main__":
    if not os.path.exists(HAZIR):                                  # COCO'da eğitilmiş başlangıç modeli
        os.makedirs(MODELLER, exist_ok=True)
        shutil.copy(r"C:\Users\USER\Desktop\Valiz2\yolo11n.pt", HAZIR)
    model = YOLO(HAZIR)
    model.train(data=VERI, epochs=60, imgsz=640, batch=16, device=0 if GPU else "cpu", seed=0,
                patience=20, project=MODELLER,
                name="b9_yolo11n_rastgele" if RASTGELE else ("b9_yolo11n_gpu" if GPU else "b9_yolo11n"), exist_ok=True)

    