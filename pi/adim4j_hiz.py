"""B10 P6: C++ YOLO düğümü ile Python (ultralytics) aynı tespitleri veriyor mu, hangisi ne kadar sürüyor?
Önce başka terminalde yolo_dugumu çalışmalı. Bu betik WSL'de çalışır."""
import csv
import os
import time

os.environ["YOLO_AUTOINSTALL"] = "false"   # ultralytics kendi kendine paket kurmasın

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from ultralytics import YOLO
from vision_msgs.msg import Detection2DArray

KLASOR = os.path.dirname(os.path.abspath(__file__))
B8B = os.path.join(KLASOR, "..", "olcumler", "b8b")
ONNX = os.path.join(KLASOR, "..", "modeller", "b9_yolo11n_rastgele", "weights", "best.onnx")
IS_PARCACIGI = 4   # C++ düğümüyle aynı (is_parcacigi parametresi)

class Soran(Node):
    def __init__(self):
        super().__init__("yolo_hiz")
        self.kopru = CvBridge()
        self.cevap = None
        self.yayin = self.create_publisher(Image, "rover_kamera", 10)
        self.create_subscription(Detection2DArray, "yolo/tespitler", self.geldi, 10)

    def geldi(self, m):
        self.cevap = m

    def sor(self, goruntu, no):
        """Görüntüyü yayınla, aynı numaralı cevabı bekle. Döndürür: (tespit listesi, geçen ms)."""
        m = self.kopru.cv2_to_imgmsg(goruntu, "bgr8")
        m.header.stamp.sec = no
        t = time.perf_counter()
        self.yayin.publish(m)
        while time.perf_counter() - t < 3.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.cevap is not None and self.cevap.header.stamp.sec == no:
                ms = 1000 * (time.perf_counter() - t)
                return [cevir(d) for d in self.cevap.detections], ms
        raise TimeoutError(f"{no}. görüntüye cevap gelmedi, yolo_dugumu çalışıyor mu?")


def cevir(d):
    """Detection2D -> (sınıf, puan, (u0, v0, u1, v1))"""
    x, y = d.bbox.center.position.x, d.bbox.center.position.y
    w, h = d.bbox.size_x / 2, d.bbox.size_y / 2
    return d.results[0].hypothesis.class_id, d.results[0].hypothesis.score, (x - w, y - h, x + w, y + h)


def en_buyuk_fark(a, b):
    """Aynı sınıftan en yakın kutuları eşle; en büyük kenar farkı (piksel). Sayı ya da sınıf tutmuyorsa None."""
    if sorted(s for s, _, _ in a) != sorted(s for s, _, _ in b):
        return None
    fark = 0.0
    for sinif, _, kutu in a:
        fark = max(fark, min(np.abs(np.subtract(kutu, k)).max() for s, _, k in b if s == sinif))
    return fark


def dort_parcacikli_yolo():
    """ultralytics iş parçacığı sayısını seçtirmiyor: ORT oturumunu açarken ayarı araya sokarız."""
    asil = ort.InferenceSession

    def ayarli(yol, ayar=None, **k):
        ayar = ayar or ort.SessionOptions()
        ayar.intra_op_num_threads = IS_PARCACIGI
        return asil(yol, ayar, **k)

    ort.InferenceSession = ayarli
    return YOLO(ONNX, task="detect")

def main():
    with open(os.path.join(B8B, "etiketler.csv"), encoding="utf-8") as f:
        dosyalar = [s["dosya"] for s in csv.DictReader(f)]
    goruntuler = [cv2.imread(os.path.join(B8B, d)) for d in dosyalar]

    rclpy.init()
    soran = Soran()
    while soran.yayin.get_subscription_count() == 0 or soran.count_publishers("yolo/tespitler") == 0:
        rclpy.spin_once(soran, timeout_sec=0.1)
    soran.sor(goruntuler[0], 100000)   # ısınma
    cpp = [soran.sor(g, i + 1) for i, g in enumerate(goruntuler)]
    rclpy.shutdown()

    model = dort_parcacikli_yolo()
    model.predict(goruntuler[0], imgsz=640, device="cpu", verbose=False)   # ısınma
    py = []
    for g in goruntuler:
        t = time.perf_counter()
        r = model.predict(g, imgsz=640, device="cpu", verbose=False)[0]
        ms = 1000 * (time.perf_counter() - t)
        py.append(([(r.names[int(c)], p, k) for c, p, k in
                    zip(r.boxes.cls.tolist(), r.boxes.conf.tolist(), r.boxes.xyxy.tolist())], ms))

    farklar = [en_buyuk_fark(c[0], p[0]) for c, p in zip(cpp, py)]
    ayni = [f for f in farklar if f is not None]    
    print(f"aynı sayı ve sınıf: {len(ayni)}/{len(farklar)}, "
          f"kutu farkı ortanca {np.median(ayni):.2f} px, en çok {max(ayni):.2f} px")
    for ad, sonuc in (("C++ (ROS gidiş-dönüş)", cpp), ("Python (ROS yok)", py)):
        ms = [s[1] for s in sonuc]
        print(f"{ad:<24} ortanca {np.median(ms):5.1f} ms, %95 {np.percentile(ms, 95):5.1f} ms")


if __name__ == "__main__":
    main()