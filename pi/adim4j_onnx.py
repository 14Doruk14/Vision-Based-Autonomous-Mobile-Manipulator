# B10 P1: YOLO-R modelini C++ düğümü için ONNX'e aktarır
import os
from ultralytics import YOLO

KLASOR = os.path.dirname(os.path.abspath(__file__))
PT = os.path.join(KLASOR, "..", "modeller", "b9_yolo11n_rastgele", "weights", "best.pt")

model = YOLO(PT)
print("sınıflar:", model.names)
yol = model.export(format="onnx", imgsz=640, opset=12, simplify=True, dynamic=False)
print("kaydedildi:", yol)