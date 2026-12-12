"""Robot Kol V3 adım 4d: rover durunca yerdeki nesneyi alır, sepetin yuvasına koyar (simülasyon)."""
import math
import os
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from ros_gz_interfaces.srv import SetEntityPose
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool
from sensor_msgs.msg import JointState

_KOK = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", ".."))
sys.path.insert(0, os.path.join(_KOK, "pi"))
import gorev  # noqa: E402
import kinematik_mk2 as k  # noqa: E402
import rover as r  # noqa: E402

sys.path.insert(0, os.path.join(_KOK, "ros2", "kol3_ros", "worlds"))
from rover_dunya_olustur import KUPLER  # noqa: E402  (SADECE simülasyon: Gazebo'daki küp adları ve yerleri)

HZ = 20                                          # açı yayın sıklığı
ADIM_SURESI = 1.0                                # bir ara noktadan diğerine (s)
EV = [0.0, 90.0, 165.0, gorev.KISKAC_ACIK]       # taban, ust, tahrik, kiskac: kol yukarıda, kamerayı kapatmaz
SEPET_Z = r.SASI_YUKSEKLIK + 2 + 10 + 1        # sepetteki küpün ortası yerden: şasi 30 + taban 2 + yarı 10 + 1 pay

class RoverGorev(Node):
    def __init__(self):
        super().__init__("rover_gorev")
        self.aci = list(EV)
        self.hedef = None                               # (x, y) mm, rover'a göre; hedef_bulucu'dan
        self.hedef_zamani = 0.0
        self.rover = (0.0, 0.0, 0.0)                    # rover'ın dünyadaki yeri: x mm, y mm, yön (radyan)
        self.tutulan = None                             # kıskaçtaki küpün Gazebo adı
        self.alinan = set()                             # sepete konmuş küplerin adları
        self.sepettekiler = {}
        self.create_subscription(Odometry, "gercek_konum", self.konum_geldi, 10)
        self.konum = self.create_client(SetEntityPose, "/world/rover_dunya/set_pose")
        self.create_subscription(PointStamped, "hedef", self.hedef_geldi, 10)
        self.yayin = self.create_publisher(JointState, "joint_states", 10)
        self.mesgul = False                             # kol nesne alırken True: rover kıpırdamasın
        self.mesgul_yayin = self.create_publisher(Bool, "kol_mesgul", 10)
        self.create_timer(1.0 / HZ, self.tik)
        threading.Thread(target=self.gorev, daemon=True).start()

    def hedef_geldi(self, msg):
        self.hedef = (msg.point.x * 1000.0, msg.point.y * 1000.0)   # metre -> mm
        self.hedef_zamani = time.time()

    def konum_geldi(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.rover = (p.x * 1000.0, p.y * 1000.0, 2 * math.atan2(q.z, q.w))   # düz zeminde yön = z dönmesi

    def dunyaya(self, x, y):
        """Rover'a göre (x, y) mm -> dünyada (x, y) mm: önce rover'ın yönü kadar döndür, sonra rover'ın yerine kaydır."""
        rx, ry, yon = self.rover
        c, s = math.cos(yon), math.sin(yon)
        return rx + c * x - s * y, ry + s * x + c * y

    def koy(self, ad, x, y, z):
        """Gazebo'da küpü dünyada (x, y, z) mm'ye, rover'la aynı yöne bakacak şekilde koy; cevabı beklemeden."""
        istek = SetEntityPose.Request()
        istek.entity.name, istek.entity.type = ad, 2                 # 2 = MODEL
        istek.pose.position.x, istek.pose.position.y, istek.pose.position.z = x / 1000, y / 1000, z / 1000
        istek.pose.orientation.z = math.sin(self.rover[2] / 2)
        istek.pose.orientation.w = math.cos(self.rover[2] / 2)
        self.konum.call_async(istek)

    def gazebo_adi(self, x, y):
        """SADECE simülasyon: rover'a göre (x, y) mm'deki küpün Gazebo adı (alınmamışların en yakını)."""
        dx, dy = self.dunyaya(x, y)
        kalan = [kp for kp in KUPLER if kp[0] not in self.alinan]
        return min(kalan, key=lambda kp: math.hypot(kp[2] - dx, kp[3] - dy))[0]

    def yuvaya_koy(self, ad, yuva):
        """Bırakılan küpü sepetin yuvasına kaydet; tik onu her seferinde rover'la birlikte oraya koyar."""
        self.sepettekiler[ad] = r.yuvalar("kup")[yuva]
        self.alinan.add(ad)

    def tik(self):
        """20 Hz: kolun şu anki açılarını RViz'e yayınla."""
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name, m.position = k.URDF_EKLEMLER, k.urdf_eklem_acilari(*self.aci[:3])
        self.yayin.publish(m)
        self.mesgul_yayin.publish(Bool(data=self.mesgul))
        if self.tutulan:                                # kıskaçta küp varsa onu kıskaçla birlikte taşı
            x, y, z = k.tutma_noktasi_3b(*self.aci[:3])
            dx, dy = self.dunyaya(x, y)
            self.koy(self.tutulan, dx, dy, z + r.SASI_YUKSEKLIK)     # kolun z'si şasi üstünden, dünya yerden
        for ad, (x, y) in list(self.sepettekiler.items()):   # statik küpler kendiliğinden gitmez: sepetle taşı
            dx, dy = self.dunyaya(x, y)
            self.koy(ad, dx, dy, SEPET_Z)

    def git(self, hedef):
        """Şu anki açılardan hedefe ADIM_SURESI'nde, smoothstep ile (STM32 rampası gibi)."""
        bas, adim = list(self.aci), int(ADIM_SURESI * HZ)
        for i in range(1, adim + 1):
            t = i / adim
            s = t * t * (3 - 2 * t)
            self.aci = [b + (h - b) * s for b, h in zip(bas, hedef)]
            time.sleep(1.0 / HZ)

    def hedef_hazir(self):
        """Hedef taze mi (son 0,5 s) ve kolun yerden alma bandında mı (232-295 mm, ±10°)?"""
        if self.hedef is None or time.time() - self.hedef_zamani > 0.5:
            return False
        x, y = self.hedef
        return 240 < math.hypot(x, y) < 290 and abs(math.degrees(math.atan2(y, x))) < 10

    def gorev(self):
        dolu = 0                                         # kaç küp yuvası doldu
        while rclpy.ok() and dolu < 3:
            self.get_logger().info("Hedef bekleniyor (bantta, taze)...")
            while not self.hedef_hazir():
                time.sleep(0.1)
            self.mesgul = True
            time.sleep(1.0)                              # rover tam dursun, ölçüm otursun
            x, y = self.hedef
            plan = gorev.acilara_cevir(gorev.yerden_ara_noktalar((x, y), 20, "kup", dolu))
            if plan is None:
                self.get_logger().warn(f"ULAŞILAMAZ: ({x:.0f}, {y:.0f})")
                self.mesgul = False                      # alamıyoruz: rover yeniden yanaşsın
                time.sleep(1.0)
                continue
            gz = self.gazebo_adi(x, y)
            self.get_logger().info(f"Alınıyor: {gz} ({x:.0f}, {y:.0f}) -> küp yuvası {dolu}")
            for adim, hedef in plan:
                self.git(list(hedef))
                if adim == "kapat":
                    self.tutulan = gz
                elif adim == "birak":
                    self.tutulan = None
                    self.yuvaya_koy(gz, dolu)
            self.git(EV)
            self.mesgul = False                          # kol evde, kamera açık: rover serbest
            
            dolu += 1
        self.mesgul = True                               # sepet dolu: rover kalıcı olarak dursun
        self.get_logger().info(f"BİTTİ: {dolu} küp sepette, rover durdu")


def main():
    rclpy.init()
    dugum = RoverGorev()
    try:
        rclpy.spin(dugum)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        dugum.destroy_node()
        rclpy.try_shutdown()