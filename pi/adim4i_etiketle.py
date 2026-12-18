"""B9 P3b: etiketler.csv'deki her görüntüye YOLO etiketi yaz (Gazebo yer gerçeğinden), birkaçını çizip kontrol et."""
import csv
import os
import shutil
import sys

import cv2
import numpy as np

import yolo_etiket as ye

KLASOR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(KLASOR, "..", "ros2", "kol3_ros", "worlds"))
from rover_dunya_olustur import ODA_NESNELER  # noqa: E402

H = np.load(os.path.join(KLASOR, "zemin_H.npy"))
YOLO = os.path.join(KLASOR, "..", "olcumler", "yolo")


def etiketle(kaynak, bolum):
    """kaynak/ klasöründeki görüntüleri yolo/images/<bolum>'e kopyala, etiketlerini yolo/labels/<bolum>'e yaz."""
    os.makedirs(os.path.join(YOLO, "images", bolum), exist_ok=True)
    os.makedirs(os.path.join(YOLO, "labels", bolum), exist_ok=True)
    with open(os.path.join(kaynak, "etiketler.csv"), encoding="utf-8") as f:
        satirlar = list(csv.DictReader(f))
    toplam = 0
    for s in satirlar:
        rover_yeri = (float(s["rover_x"]), float(s["rover_y"]), float(s["rover_yaw"]))
        yolo = []
        for ad, sekil, renk, x, y, donme in ODA_NESNELER:
            k = ye.kutu(sekil, x, y, donme, rover_yeri, H)
            satir = ye.yolo_satiri(k, sekil) if k is not None else None
            if satir is not None:
                yolo.append(satir)
        shutil.copy(os.path.join(kaynak, s["dosya"]), os.path.join(YOLO, "images", bolum, s["dosya"]))
        with open(os.path.join(YOLO, "labels", bolum, s["dosya"][:-4] + ".txt"), "w") as f:
            f.write("\n".join(yolo))
        toplam += len(yolo)
    print(f"{bolum}: {len(satirlar)} görüntü, {toplam} nesne etiketi")

def kontrol_ciz(bolum, dosyalar, cikti):
    """YOLO etiket dosyalarını geri okuyup görüntülerin üstüne çiz (yeşil küp, mor silindir), yan yana kaydet."""
    kareler = []
    for dosya in dosyalar:
        g = cv2.imread(os.path.join(YOLO, "images", bolum, dosya))
        gy, gx = g.shape[:2]
        with open(os.path.join(YOLO, "labels", bolum, dosya[:-4] + ".txt")) as f:
            for satir in f.read().split("\n"):
                if not satir:
                    continue
                sinif, xc, yc, w, h = satir.split()
                xc, yc, w, h = float(xc) * gx, float(yc) * gy, float(w) * gx, float(h) * gy
                renk = (0, 255, 0) if sinif == "0" else (255, 0, 255)
                cv2.rectangle(g, (int(xc - w / 2), int(yc - h / 2)), (int(xc + w / 2), int(yc + h / 2)), renk, 2)
        kareler.append(cv2.resize(g, (640, 360)))
    cv2.imwrite(cikti, np.vstack([np.hstack(kareler[:2]), np.hstack(kareler[2:4])]))


if __name__ == "__main__":
    b8b = os.path.join(KLASOR, "..", "olcumler", "b8b")
    etiketle(b8b, "test")
    ornek = sorted(os.listdir(os.path.join(YOLO, "images", "test")))[::45]
    kontrol_ciz("test", ornek, os.path.join(KLASOR, "..", "goruntuler", "yolo_etiket_kontrol.png"))