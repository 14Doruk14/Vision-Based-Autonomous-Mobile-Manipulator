"""B9 P7: YOLO11n ile klasik yöntemin kıyası, B8b'nin 180 test görüntüsünde."""
import csv
import os
import sys
import time

import cv2
import numpy as np
from ultralytics import YOLO

import harita
import rover
import tespit
import yolo_etiket as ye
KLASOR = os.path.dirname(os.path.abspath(__file__))
EN_IYI = os.path.join(KLASOR, "..", "modeller", "b9_yolo11n", "weights", "best.pt")
EN_IYI_R = os.path.join(KLASOR, "..", "modeller", "b9_yolo11n_rastgele", "weights", "best.pt")
VERI = os.path.join(KLASOR, "..", "olcumler", "yolo", "data.yaml")
sys.path.insert(0, os.path.join(KLASOR, "..", "ros2", "kol3_ros", "worlds"))
from rover_dunya_olustur import ODA_NESNELER  # noqa: E402

H = np.load(os.path.join(KLASOR, "zemin_H.npy"))
B8B = os.path.join(KLASOR, "..", "olcumler", "b8b")
P8 = os.path.join(KLASOR, "..", "olcumler", "p8")
KOSULLAR = ("temiz", "los", "yan_isik", "desenli_zemin", "soluk", "yeni_renk")

def iou(a, b):
    """İki kutunun (u0, v0, u1, v1) kesişim / birleşim oranı: 1 birebir aynı, 0 hiç örtüşmüyor."""
    gen = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    yuk = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    kesisim = gen * yuk
    birlesim = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - kesisim
    return kesisim / birlesim


def yolo_sinifi(sonuc, hedef):
    """YOLO tespitlerinden hedef kutuyla en çok örtüşenin sınıfı; IoU 0,5'i geçen yoksa None."""
    en_iyi, en_iou = None, 0.5
    for kutu, sinif in zip(sonuc.boxes.xyxy.tolist(), sonuc.boxes.cls.tolist()):
        o = iou(kutu, hedef)
        if o >= en_iou:
            en_iyi, en_iou = ye.SINIFLAR[int(sinif)], o
    return en_iyi

def klasik_sinif(goruntu, rover_yeri, hedef_rover):
    """Keşif yolu (harita.gorulen_sekiller): hedefe 100 mm'den yakın en yakın nesnenin sınıfı; yoksa None.
    hedef_rover: hedefin rover'a göre yeri (etiketteki x_mm, y_mm)."""
    hedef = harita.odaya_cevir(hedef_rover, rover_yeri)
    en_iyi, en_yakin = None, 100.0
    for xy, sinif, aci in harita.gorulen_sekiller(goruntu, H, rover_yeri):
        uzaklik = np.hypot(xy[0] - hedef[0], xy[1] - hedef[1])
        if uzaklik < en_yakin:
            en_iyi, en_yakin = sinif, uzaklik
    return en_iyi


def klasik_hayalet(goruntu, rover_yeri):
    """Keşifteki yolla bulunan nesnelerden, gerçek hiçbir nesneye 100 mm'den yakın olmayanların sayısı."""
    return sum(1 for xy, sinif, aci in harita.gorulen_sekiller(goruntu, H, rover_yeri)
               if min(np.hypot(xy[0] - n[3], xy[1] - n[4]) for n in ODA_NESNELER) > 100)


def yolo_hayalet(sonuc, rover_yeri):
    """Gerçek nesnelerin hiçbirinin kutusuyla IoU >= 0,5 olmayan YOLO tespitlerinin sayısı."""
    gercek = []
    for ad, sekil, renk, x, y, donme in ODA_NESNELER:
        k = ye.kutu(sekil, x, y, donme, rover_yeri, H)
        if k is None:
            continue
        u0, v0, u1, v1 = max(k[0], 0), max(k[1], 0), min(k[2], 1280), min(k[3], 720)   # görüntüye kırp
        if u1 > u0 and v1 > v0:
            gercek.append((u0, v0, u1, v1))
    return sum(1 for kutu in sonuc.boxes.xyxy.tolist() if all(iou(kutu, g) < 0.5 for g in gercek))


def kiyasla(model, klasor):
    """klasor/ deki görüntülerde iki yöntem. Döndürür: {yöntem: (doğru, ortalama ms, hayalet)}, görüntü sayısı."""
    with open(os.path.join(klasor, "etiketler.csv"), encoding="utf-8") as f:
        satirlar = list(csv.DictReader(f))
    nesneler = {n[0]: n for n in ODA_NESNELER}
    dogru = {"klasik": 0, "yolo": 0}
    sure = {"klasik": [], "yolo": []}
    hayalet = {"klasik": 0, "yolo": 0}
    model.predict(np.zeros((720, 1280, 3), np.uint8), imgsz=640, device="cpu", verbose=False)   # ısınma
    for s in satirlar:
        g = cv2.imread(os.path.join(klasor, s["dosya"]))
        rover_yeri = (float(s["rover_x"]), float(s["rover_y"]), float(s["rover_yaw"]))
        t = time.perf_counter()
        klasik = klasik_sinif(g, rover_yeri, (float(s["x_mm"]), float(s["y_mm"])))
        sure["klasik"].append(time.perf_counter() - t)
        t = time.perf_counter()
        sonuc = model.predict(g, imgsz=640, device="cpu", verbose=False)[0]
        sure["yolo"].append(time.perf_counter() - t)
        ad, sekil, renk, x, y, donme = nesneler[s["nesne"]]
        hedef = ye.kutu(sekil, x, y, donme, rover_yeri, H)
        dogru["klasik"] += klasik == s["sinif"]
        dogru["yolo"] += yolo_sinifi(sonuc, hedef) == s["sinif"]
        hayalet["klasik"] += klasik_hayalet(g, rover_yeri)
        hayalet["yolo"] += yolo_hayalet(sonuc, rover_yeri)
    return {y: (dogru[y], 1000 * np.mean(sure[y]), hayalet[y]) for y in dogru}, len(satirlar)

if __name__ == "__main__":
    modeller = {"YOLO": YOLO(EN_IYI), "YOLO-R": YOLO(EN_IYI_R)}
    for ad, model in modeller.items():
        olcum = model.val(data=VERI, split="test", imgsz=640, device="cpu", plots=False, verbose=False)
        print(f"{ad} test: P {olcum.box.mp:.3f}, R {olcum.box.mr:.3f}, "
              f"mAP50 {olcum.box.map50:.3f}, mAP50-95 {olcum.box.map:.3f}")
    print(f"\n{'koşul':<15}{'klasik':>9}{'YOLO':>9}{'YOLO-R':>9}"
          f"{'hay. klasik':>13}{'hay. YOLO':>11}{'hay. YOLO-R':>13}")
    for kosul in KOSULLAR:
        klasor = B8B if kosul == "temiz" else os.path.join(P8, kosul)
        s1, n = kiyasla(modeller["YOLO"], klasor)
        s2, _ = kiyasla(modeller["YOLO-R"], klasor)
        print(f"{kosul:<15}{s1['klasik'][0]:>5}/{n:<3}{s1['yolo'][0]:>5}/{n:<3}{s2['yolo'][0]:>5}/{n:<3}"
              f"{s1['klasik'][2]:>13}{s1['yolo'][2]:>11}{s2['yolo'][2]:>13}")