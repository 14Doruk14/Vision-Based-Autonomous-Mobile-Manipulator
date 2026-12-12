"""Robot Kol V3 adım 4c: rover kamerasında en yakın nesneyi bulur, rover'a göre yerini /hedef olarak yayınlar."""
import math
import os
import sys

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

_KOK = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", ".."))
sys.path.insert(0, os.path.join(_KOK, "pi"))
import homografi as hg  # noqa: E402
import rover as r  # noqa: E402
import tespit as ts  # noqa: E402

KUP_YARI = 10.0                     # lekenin ağırlık merkezi ~ küpün ortası (4b P4)
SEPET_Z = r.SASI_YUKSEKLIK + 2 + KUP_YARI   # sepetteki küpün ortası yerden: şasi 30 + taban 2 + yarı 10 = 42 mm

class HedefBulucu(Node):
    def __init__(self):
        super().__init__("hedef_bulucu")
        self.H = np.load(os.path.join(_KOK, "pi", "zemin_H.npy"))
        self.kopru = CvBridge()
        self.yayinci = self.create_publisher(PointStamped, "hedef", 10)
        self.create_subscription(Image, "rover_kamera", self.goruntu_geldi, 1)

    def goruntu_geldi(self, msg):
        goruntu = self.kopru.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        noktalar = []
        for n in ts.nesneleri_bul(ts.nesne_maskesi(goruntu), en_az_alan=100):
            ham = hg.piksel_mm(self.H, n["merkez"])
            sepette = ts.yukseklik_duzelt(ham, SEPET_Z, r.KAMERA[:2], r.KAMERA[2])
            if sepette[0] <= r.SASI_X[1]:       # 42 mm yüksekte sayınca şasinin üstüne düşüyor: sepetteki nesne
                continue
            noktalar.append(ts.yukseklik_duzelt(ham, KUP_YARI, r.KAMERA[:2], r.KAMERA[2]))
        if not noktalar:
            return                              # görüşte nesne yok: hiçbir şey yayınlama
        x, y = min(noktalar, key=lambda p: math.hypot(p[0], p[1]))   # kola en yakın nesne
        hedef = PointStamped()
        hedef.header.stamp = msg.header.stamp   # görüntünün çekildiği an
        hedef.header.frame_id = "rover"
        hedef.point.x, hedef.point.y = x / 1000.0, y / 1000.0       # ROS'ta birim metre
        self.yayinci.publish(hedef)


def main():
    rclpy.init()
    try:
        rclpy.spin(HedefBulucu())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass