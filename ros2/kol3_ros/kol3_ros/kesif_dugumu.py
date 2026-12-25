"""Robot Kol V3 adım 4f (B5): keşif turu - duraklarda 360° bak, nesne haritası çıkar (simülasyon)."""
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray

_KOK = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", ".."))
sys.path.insert(0, os.path.join(_KOK, "pi"))
import harita  # noqa: E402
import aruco  # noqa: E402
import homografi as hg  # noqa: E402
sys.path.insert(0, os.path.join(_KOK, "ros2", "kol3_ros", "worlds"))
from rover_dunya_olustur import ODA_NESNELER  # noqa: E402  (SADECE simülasyon: ölçüm için gerçek yerler)
H = np.load(os.path.join(_KOK, "pi", "zemin_H.npy"))             # zemin homografisi (B1)

DURAKLAR = [(1500, -500), (2000, 700), (1500, 900), (300, -700)]   # mm, oda; nesnelere >=221 mm uzak rota
BAKIS_ADIM = 30                                                     # her durakta kaç derecede bir bak


def yer_oku(msg):
    """Odometry mesajı -> (x mm, y mm, yön derece)."""
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return (p.x * 1000.0, p.y * 1000.0, math.degrees(2 * math.atan2(q.z, q.w)))

def aci_farki(hedef, simdi):
    """hedef - simdi, en kısa yoldan: -180..180 derece (350° ile 10° arası fark 20°, 340° değil)."""
    return (hedef - simdi + 180) % 360 - 180

class Kesif(Node):
    def __init__(self, ad="kesif"):
        super().__init__(ad)
        self.yer = None                  # odometriden (aks düzeltmeli): x mm, y mm, yön derece
        self.gercek = None               # SADECE ölçüm için: Gazebo'nun bildiği gerçek yer
        self.goruntu = None
        self.goruntu_zamani = 0.0
        self.kopru = CvBridge()
        self.algi = self.declare_parameter("algi", "klasik").value   # 'klasik' ya da 'yolo' (B10)
        self.kareler = {}                # son görüntüler: {zaman damgası: (geliş zamanı, görüntü)}
        self.tespit = None               # son YOLO cevabı: (zaman damgası, [(sınıf, kutu), ...])
        self.create_subscription(Detection2DArray, "yolo/tespitler", self.tespit_geldi, 10)
        self.nesneler = []               # harita: [{'xy', 'sayi'}, ...]
        self.create_subscription(Odometry, "odom", self.odom_geldi, 10)
        self.create_subscription(Odometry, "gercek_konum", self.gercek_geldi, 10)
        self.create_subscription(Image, "rover_kamera", self.kamera_geldi, 1)
        self.hiz = self.create_publisher(Twist, "cmd_vel", 10)
        

    def odom_geldi(self, msg):
        self.yer = harita.teker_duzelt(yer_oku(msg))

    def gercek_geldi(self, msg):
        self.gercek = yer_oku(msg)

    def baslat(self):
        """İş parçacığını başlat. __init__'te değil: alt sınıfın __init__'i bitmeden iş başlamasın."""
        threading.Thread(target=self.calis, daemon=True).start()

    def calis(self):
        """İş parçacığının yaptığı iş. Keşif düğümünde sadece keşif; alt sınıf (Toplama) bunu değiştirir."""
        self.kesif()
        
    def kamera_geldi(self, msg):
        self.goruntu = self.kopru.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        self.goruntu_zamani = time.time()
        damga = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.kareler = dict(list(self.kareler.items())[-19:])          # yalnız son 20 kare kalsın
        self.kareler[damga] = (self.goruntu_zamani, self.goruntu)

    def tespit_geldi(self, msg):
        """yolo_dugumu'nun cevabı: merkez + boy -> köşeler (u0, v0, u1, v1)."""
        liste = []
        for d in msg.detections:
            c, w, h = d.bbox.center.position, d.bbox.size_x / 2, d.bbox.size_y / 2
            liste.append((d.results[0].hypothesis.class_id, (c.x - w, c.y - h, c.x + w, c.y + h)))
        self.tespit = ((msg.header.stamp.sec, msg.header.stamp.nanosec), liste)

    def sur(self, v, w):
        """İleri hız v (m/s), dönme hızı w (rad/s)."""
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.hiz.publish(t)

    def don(self, hedef_derece):
        """Yerinde hedef yöne dön (P kontrolü: fark büyükse hızlı, küçükse yavaş)."""
        while rclpy.ok():
            fark = aci_farki(hedef_derece, self.yer[2])
            if abs(fark) < 1.0:                               # 1 dereceden yakın: yeter
                break
            w = max(min(math.radians(fark) * 2.0, 0.6), -0.6)   # en fazla 0.6 rad/s (~34°/s)
            if abs(w) < 0.08:
                w = math.copysign(0.08, w)                    # çok yavaşta tekerler dönmez: en az 0.08
            self.sur(0.0, w)
            time.sleep(0.05)                                  # 20 Hz
        self.sur(0.0, 0.0)

    def git(self, x, y):
        """Odada (x, y) mm noktasına git: önce yüzünü dön, sonra yönü düzelterek sür."""
        self.don(math.degrees(math.atan2(y - self.yer[1], x - self.yer[0])))
        while rclpy.ok():
            dx, dy = x - self.yer[0], y - self.yer[1]
            mesafe = math.hypot(dx, dy)
            if mesafe < 20:                                   # 2 cm yakın: vardık
                break
            fark = aci_farki(math.degrees(math.atan2(dy, dx)), self.yer[2])
            if abs(fark) > 60:                                # hedefi geçtik (arkamızda kaldı): dur
                break
            v = min(max(mesafe / 1000 * 0.5, 0.05), 0.15)      # uzakta 0.15 m/s, yaklaşınca yavaşla
            self.sur(v, math.radians(fark) * 1.5)
            time.sleep(0.05)
        self.sur(0.0, 0.0)

    def taze_goruntu(self):
        """Durduktan SONRA gelen görüntü: dönerken çekilmiş eski kare yanlış yere yazdırır."""
        dur = time.time()
        while self.goruntu_zamani < dur + 0.3:
            time.sleep(0.05)
        return self.goruntu

    def gor(self):
        """Durduktan sonraki görüntüde ne var: [(odaya göre xy, sınıf, küp açısı ya da None), ...].
        algi parametresi yöntemi seçer; çağıran hangisi olduğunu bilmez."""
        if self.algi == "klasik":
            return harita.gorulen_sekiller(self.taze_goruntu(), H, self.yer)
        dur, uyari = time.time(), False
        while rclpy.ok():
            if self.tespit is not None:
                damga, tespitler = self.tespit
                zaman, goruntu = self.kareler.get(damga, (0.0, None))    # tespitin yapıldığı kare
                if zaman >= dur + 0.3:                                   # biz durduktan sonra çekilmiş
                    return harita.yolo_sekiller(goruntu, tespitler, H, self.yer)
            if not uyari and time.time() > dur + 5:
                self.get_logger().warn("YOLO tespiti gelmiyor: yolo_dugumu çalışıyor mu?")
                uyari = True
            time.sleep(0.02)
        return []

    def bak(self):
        """Yerinde 360° dön; her BAKIS_ADIM derecede dur, görüleni haritaya işle."""
        for i in range(360 // BAKIS_ADIM):
            self.don(i * BAKIS_ADIM)
            time.sleep(0.3)                                   # rover tam dursun
            for xy, sinif, _ in self.gor():
                if not harita.birakmada(xy):
                    harita.haritaya_ekle(self.nesneler, xy, sinif)

    def yer_hatasi(self, ad):
        """Odometrinin bildiği yer ile Gazebo'nun gerçek yeri arasındaki fark (SADECE simülasyonda ölçülebilir)."""
        mesafe = math.hypot(self.yer[0] - self.gercek[0], self.yer[1] - self.gercek[1])
        aci = aci_farki(self.yer[2], self.gercek[2])
        self.get_logger().info(f"{ad}: odometri hatası {mesafe:.1f} mm, {aci:.2f}°")

    def aruco_kontrol(self):
        """Başlangıçta yerdeki işarete bakıp yeri kameradan ölç; odometri ve gerçekle karşılaştır."""
        koseler = aruco.aruco_bul(self.taze_goruntu())
        if koseler is None:
            self.get_logger().warn("ArUco görünmüyor!")
            return
        yer = aruco.rover_konumu(hg.piksel_mm(H, koseler), aruco.gercek_koseler())
        self.get_logger().info(f"ArUco: {np.round(yer, 1)}  odometri: {np.round(self.yer, 1)}  "
                               f"gerçek: {np.round(self.gercek, 1)}")

    def haritayi_olc(self):
        """Haritadaki her nesneyi en yakın gerçek nesneyle eşle, konum ve sınıf hatasını yaz, CSV'ye kaydet (SADECE simülasyon)."""
        satirlar = []
        for n in self.nesneler:
            bx, by = n["xy"]
            ad, gercek_sinif, _, gx, gy, _ = min(ODA_NESNELER, key=lambda g: math.hypot(g[3] - bx, g[4] - by))
            hata = math.hypot(gx - bx, gy - by)
            sinif = harita.sinif_karari(n)
            satirlar.append((ad, bx, by, gx, gy, hata, n["sayi"], sinif, gercek_sinif))
            self.get_logger().info(f"  {ad:6s} bulunan ({bx:.0f}, {by:.0f})  gerçek ({gx}, {gy})  "
                                   f"hata {hata:.1f} mm  {n['sayi']} kez  {sinif} {n['oy']}")
        bulunan = {s[0] for s in satirlar}
        eksik = [g[0] for g in ODA_NESNELER if g[0] not in bulunan]
        hatalar = [s[5] for s in satirlar]
        sinif_dogru = sum(1 for s in satirlar if s[7] == s[8])
        self.get_logger().info(f"ÖZET: {len(bulunan)}/{len(ODA_NESNELER)} bulundu, eksik {eksik}, "
                               f"fazla {len(satirlar) - len(bulunan)}, ortalama hata {np.mean(hatalar):.1f} mm, "
                               f"en büyük {max(hatalar):.1f} mm, sınıf doğru {sinif_dogru}/{len(satirlar)}")
        dosya = os.path.join(_KOK, "olcumler", time.strftime("kesif_%Y%m%d_%H%M%S.csv"))
        os.makedirs(os.path.dirname(dosya), exist_ok=True)
        with open(dosya, "w", encoding="utf-8") as f:
            f.write("ad,bulunan_x,bulunan_y,gercek_x,gercek_y,hata_mm,gorulme,sinif,gercek_sinif\n")
            for s in satirlar:
                f.write("%s,%.1f,%.1f,%d,%d,%.1f,%d,%s,%s\n" % s)
        self.get_logger().info(f"Kaydedildi: {dosya}")
    
    def kesif(self):
        while self.yer is None or self.goruntu is None or self.gercek is None:
            time.sleep(0.1)
        self.get_logger().info(f"Hazır. odom {np.round(self.yer, 1)}  gerçek {np.round(self.gercek, 1)}")
        t0 = time.time()
        for x, y in DURAKLAR:
            self.git(x, y)
            self.yer_hatasi(f"Durak ({x}, {y})")
            self.bak()
            self.get_logger().info(f"Durak ({x}, {y}) bitti, haritada {len(self.nesneler)} nesne")
        self.git(0, 0)                                        # başlangıca (ArUco'nun önüne) dön
        self.don(0)
        self.aruco_kontrol()
        self.get_logger().info(f"BİTTİ: {time.time() - t0:.0f} s, {len(self.nesneler)} nesne")
        self.haritayi_olc()

def main(sinif=Kesif):
    rclpy.init()
    dugum = sinif()
    dugum.baslat()
    try:
        rclpy.spin(dugum)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            dugum.sur(0.0, 0.0)          # ROS hâlâ açıksa rover'ı durdur (Ctrl+C'de zaten kapanmış olabilir)
        dugum.destroy_node()
        rclpy.try_shutdown()