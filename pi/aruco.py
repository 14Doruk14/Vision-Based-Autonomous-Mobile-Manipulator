"""Robot Kol V3 adım 4f (B5) - yerdeki ArUco işaretinden rover'ın odadaki yeri."""
import cv2
import numpy as np

import rover as r

SOZLUK = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def aruco_bul(goruntu, isaret_id=r.ARUCO_ID):
    """Görüntüde işareti bul: 4 köşenin pikseli (4x2 dizi) ya da None.
    Köşe sırası işaretin kendine göre: sol üst, sağ üst, sağ alt, sol alt."""
    gri = cv2.cvtColor(goruntu, cv2.COLOR_BGR2GRAY)
    if hasattr(cv2.aruco, "ArucoDetector"):                       # OpenCV 4.7+ (Windows 5.1)
        koseler, idler, _ = cv2.aruco.ArucoDetector(SOZLUK).detectMarkers(gri)
    else:                                                         # eski OpenCV (WSL 4.6)
        koseler, idler, _ = cv2.aruco.detectMarkers(gri, SOZLUK)
    if idler is None:
        return None
    for k, i in zip(koseler, idler.ravel()):
        if i == isaret_id:
            return k.reshape(4, 2)
    return None

def gercek_koseler(merkez=r.ARUCO_MERKEZ, kenar=r.ARUCO_KENAR):
    """İşaretin 4 köşesinin ODADAKİ yeri (mm), aruco_bul ile aynı sırada."""
    cx, cy = merkez
    y = kenar / 2
    return np.array([(cx + y, cy + y),     # sol üst: uzak (+x), sol (+y)
                     (cx + y, cy - y),     # sağ üst: uzak, sağ (-y)
                     (cx - y, cy - y),     # sağ alt: yakın (-x), sağ
                     (cx - y, cy + y)])    # sol alt: yakın, sol


def rover_konumu(olculen, gercek):
    """Rover'ın odadaki yeri: (x mm, y mm, yön derece).
    olculen: köşeler rover'a göre, gercek: aynı köşeler odaya göre.  oda = R(θ)·rover + t"""
    a = olculen - olculen.mean(axis=0)                         # köşeler kendi ortalarına göre
    b = gercek - gercek.mean(axis=0)
    capraz = np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])     # sin θ ile orantılı
    nokta = np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1])      # cos θ ile orantılı
    teta = np.arctan2(capraz, nokta)
    c, s = np.cos(teta), np.sin(teta)
    R = np.array([[c, -s], [s, c]])                            # θ kadar döndürme matrisi
    t = gercek.mean(axis=0) - R @ olculen.mean(axis=0)
    return t[0], t[1], np.degrees(teta)
