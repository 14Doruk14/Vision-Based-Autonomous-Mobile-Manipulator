"""Robot Kol V3 adım 4h (B7): durum makinesi - keşif, plan, topla, dön, boşalt (simülasyon)."""
import csv
import glob
import math
import os
import time

import rclpy
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState

from kol3_ros import kesif_dugumu
from kol3_ros.kesif_dugumu import Kesif, _KOK, ODA_NESNELER, H
import plan  # noqa: E402  (pi/ klasörü: kesif_dugumu import edilince yola eklendi)
import harita  # noqa: E402
import gorev  # noqa: E402
import kinematik_mk2 as k  # noqa: E402
import rover as r  # noqa: E402
import aruco  # noqa: E402
import homografi as hg  # noqa: E402

YAKLASMA_MM = 263.0      # nesne kol ekseninin bu kadar önünde olsun (yerden alma bandı 232-295'in ortası)
DEPO_ARKA = -220.0       # depo koridoru: depoya hep arkadan girilir/çıkılır. Duvar x -500; yerinde dönerken
                         # şasi köşesi dönme merkezinden 180 mm savrulur, merkez 180° yönde 61 mm geride: -220 güvenli
DEPO_YAN = 600.0         # koridorun yan kapıları (-300, ±600): bırakma alanlarından (|y| < 230) uzak
HZ = 20                                          # kol açılarının yayın sıklığı
KOL_EV = [0.0, 90.0, 165.0, gorev.KISKAC_ACIK]   # taban, ust, tahrik, kiskac: kol yukarıda, kamerayı kapatmaz
ADIM_SURESI = 1.0                                # kolun bir ara noktadan diğerine geçişi (s)
NESNE_BOY = 20.0                                 # küp kenarı = silindir çapı ve yüksekliği (mm)
HIZALAMA_ESIK = 8.0      # küp ile kıskaç arası açı farkı bundan küçükse hizalamaya gerek yok (derece)
# SADECE simülasyon: sepetteki nesnenin ortası yerden. Nesneler statik ve set_pose rover'ı biraz geriden izliyor;
# sepetin İÇİNE koyunca dönüşlerde duvara girip rover'ı itiyordu (odometri 221-884 mm kaydı). 2 mm pay da yetmedi
# (rover sürerken sallanıyor); duvarın 10 mm üstü:
SEPET_Z = r.SASI_YUKSEKLIK + r.SEPET_YUKSEKLIK + NESNE_BOY / 2 + 10

def son_harita():
    """olcumler/ içindeki en yeni keşif CSV'sinden haritayı oku: [((x, y), sınıf), ...] mm mm.
    Keşif 217 s sürüyor; durum makinesini denerken her seferinde keşif yapmayalım."""
    dosyalar = sorted(glob.glob(os.path.join(_KOK, "olcumler", "kesif_*.csv")))
    with open(dosyalar[-1], encoding="utf-8") as f:
        satirlar = list(csv.DictReader(f))
        return [((float(s["bulunan_x"]), float(s["bulunan_y"])), s["sinif"]) for s in satirlar]
    

def rovere_gore(xy, yer):
    """Odaya göre (x, y) -> rover'a göre (x ileri, y sol) mm. harita.odaya_cevir'in tersi."""
    rx, ry, derece = yer
    a = math.radians(derece)
    dx, dy = xy[0] - rx, xy[1] - ry
    return (math.cos(a) * dx + math.sin(a) * dy,
            -math.sin(a) * dx + math.cos(a) * dy)

def sar90(a):
    """Açıyı -45..45 aralığına getir. Küp 90°'de bir kendine benzer: 0°, 90° ve 180° aynı duruştur."""
    return (a + 45) % 90 - 45

class Toplama(Kesif):
    def __init__(self):
        super().__init__("toplama")
        self.strateji = self.declare_parameter("strateji", "planli").value     # 'planli' ya da 'acgozlu' (B8)
        self.kesif_atla = self.declare_parameter("kesif_atla", False).value    # True: haritayı son CSV'den oku
        self.liste = []          # plan girdisi: [(sinif, (x, y)), ...]
        self.turlar = []         # plan çıktısı, örneğin [[3, 0, 7], [1, 2]]: nesne numaraları
        self.tur_no = 0          # şu an kaçıncı turdayız (0'dan)
        self.aci = list(KOL_EV)                  # kolun şu anki açıları
        self.dolu = {"kup": 0, "silindir": 0}    # sepette her sınıfın kaç yuvası dolu (sıradaki yuva no)
        self.eklem_yayin = self.create_publisher(JointState, "joint_states", 10)
        self.create_timer(1.0 / HZ, self.tik)
        # SADECE simülasyon: Gazebo'da nesneleri kıskaçla / sepetle birlikte taşımak için
        self.konum = self.create_client(SetEntityPose, "/world/rover_dunya/set_pose")
        self.tutulan = None                      # kıskaçtaki nesnenin Gazebo adı
        self.sepettekiler = {}                   # {Gazebo adı: (x, y) yuva, rover'a göre mm}
        self.alinan = set()                      # alınmış nesnelerin adları
        self.ham = None                          # Kesif'in hesapladığı (aks düzeltmeli) ham odometri
        self.duzeltme = (0.0, 0.0, 0.0)          # ArUco düzeltmesi: (açı derece, tx mm, ty mm); yer = R·ham + t
        self.sepet = []                          # sepettekiler: [(sinif, yuva, Gazebo adı), ...] (alındıkları sırayla)
        self.birakilan = {"kup": 0, "silindir": 0}   # her alanda kaç nesne var = sıradaki bırakma yeri (turlar boyu artar)
        self.atlanan = []                        # alınamayan nesnelerin numaraları (başarı oranı için)
        self.yol_mm = 0.0                        # gidilen toplam yol: dönme merkezinin izi (odometriden)
        self.onceki = None                       # önceki odometri noktası (yolu toplamak için)
        self.sureler = {}                        # her durumda geçen toplam süre (s)
        self.yollar = {}                         # her durumda gidilen toplam yol (mm)

    def odom_geldi(self, msg):
        """Kesif'inkini değiştirir: ham odometriye ArUco düzeltmesini uygula."""
        x, y, _ = kesif_dugumu.yer_oku(msg)      # ham odometri = dönme merkezinin yeri
        if self.onceki is not None:
            self.yol_mm += math.hypot(x - self.onceki[0], y - self.onceki[1])
        self.onceki = (x, y)
        ham = harita.teker_duzelt(kesif_dugumu.yer_oku(msg))
        a, tx, ty = self.duzeltme
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        hx, hy, hd = ham
        self.ham = ham
        self.yer = (c * hx - s * hy + tx, s * hx + c * hy + ty, hd + a)

    def tik(self):
        """20 Hz: kolun şu anki açılarını RViz'e yayınla. (P2c-3'te tutulan nesneyi de taşıyacak.)"""
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name, m.position = k.URDF_EKLEMLER, k.urdf_eklem_acilari(*self.aci[:3])
        self.eklem_yayin.publish(m)
        if self.gercek is None:
            return
        if self.tutulan:                         # kıskaçtaki nesne kıskaçla birlikte gitsin
            x, y, z = k.tutma_noktasi_3b(*self.aci[:3])
            self.koy(self.tutulan, x, y, z + r.SASI_YUKSEKLIK)      # kolun z'si şasi üstünden, Gazebo yerden
        for ad, (x, y) in list(self.sepettekiler.items()):          # statik nesneler kendiliğinden gitmez
            self.koy(ad, x, y, SEPET_Z)

    def koy(self, ad, x, y, z):
        """SADECE simülasyon: nesneyi rover'a göre (x, y) mm'ye, yerden z mm yüksekliğe koy.
        Rover'ın GERÇEK yerini kullanır (Gazebo'da doğru görünsün diye; odometri değil)."""
        dx, dy = harita.odaya_cevir((x, y), self.gercek)
        a = math.radians(self.gercek[2])
        istek = SetEntityPose.Request()
        istek.entity.name, istek.entity.type = ad, 2                 # 2 = MODEL
        istek.pose.position.x, istek.pose.position.y, istek.pose.position.z = dx / 1000, dy / 1000, z / 1000
        istek.pose.orientation.z, istek.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        self.konum.call_async(istek)                                 # cevabı beklemeden

    def gazebo_adi(self, xy):
        """SADECE simülasyon: odada xy'deki nesnenin Gazebo adı (alınmamışların en yakını)."""
        kalan = [g for g in ODA_NESNELER if g[0] not in self.alinan]
        return min(kalan, key=lambda g: math.hypot(g[3] - xy[0], g[4] - xy[1]))[0]

    def kol_git(self, hedef):
        """Kolu şu anki açılardan hedefe ADIM_SURESI'nde götür, smoothstep ile (STM32 rampası gibi).
        Adı git değil: Kesif.git() rover'ı sürüyor, onu ezmesin."""
        bas, adim = list(self.aci), int(ADIM_SURESI * HZ)
        for i in range(1, adim + 1):
            t = i / adim
            s = t * t * (3 - 2 * t)                   # yavaş başla, hızlan, yavaş dur
            self.aci = [b + (h - b) * s for b, h in zip(bas, hedef)]
            time.sleep(1.0 / HZ)

    def al(self, sinif, xy):
        """Önümdeki nesneyi (odaya göre xy) yerden al, sepette sınıfının sıradaki yuvasına koy.
        Döndürür: True alındı, False kol ulaşamıyor."""
        x, y = rovere_gore(xy, self.yer)                 # kol rover'a göre çalışır
        yuva = self.dolu[sinif]
        adimlar = gorev.acilara_cevir(gorev.yerden_ara_noktalar((x, y), NESNE_BOY, sinif, yuva))
        if adimlar is None:
            self.get_logger().warn(f"  ULAŞILAMAZ: ({x:.0f}, {y:.0f})")
            return False
        ad = self.gazebo_adi(xy)
        for adim, hedef in adimlar:                         # üstüne, in, kapat, kaldır, yuvaya, in, bırak, çık
            self.kol_git(list(hedef))
            if adim == "kapat":
                self.tutulan = ad                        # artık kıskaçla birlikte gider
            elif adim == "birak":
                self.tutulan = None
                self.sepettekiler[ad] = r.yuvalar(sinif)[yuva]   # artık sepetle birlikte gider
                self.alinan.add(ad)
                self.sepet.append((sinif, yuva, ad))
        self.kol_git(KOL_EV)                             # kol yukarı: kamera yine görsün
        self.dolu[sinif] += 1
        return True

    def bosalt_bir(self, sinif, yuva, ad):
        """Sepetin yuvasındaki nesneyi bırakma alanının sıradaki yerine koy. Döndürür: True koyuldu, False ulaşılamıyor."""
        sira = self.birakilan[sinif]
        hedef = rovere_gore(r.birakma_noktasi(sinif, sira), self.yer)   # alan odada sabit: rover'ın tam yerinden bak
        adimlar = gorev.acilara_cevir(gorev.yuvadan_ara_noktalar(sinif, yuva, hedef, NESNE_BOY))
        if adimlar is None:
            self.get_logger().warn(f"  ULAŞILAMAZ: {sinif} yuva {yuva} -> ({hedef[0]:.0f}, {hedef[1]:.0f})")
            return False
        for adim, aci in adimlar:
            self.kol_git(list(aci))
            if adim == "kapat":
                self.sepettekiler.pop(ad, None)          # artık sepetle değil, kıskaçla gider
                self.tutulan = ad
            elif adim == "birak":
                self.tutulan = None
                self.koy(ad, hedef[0], hedef[1], NESNE_BOY / 2)   # yere, son kez: artık kimse taşımıyor
        self.kol_git(KOL_EV)
        self.birakilan[sinif] += 1
        return True
    
    def yaklas(self, xy):
        """Nesneye doğru git ama YAKLASMA_MM önünde dur, sonra yüzünü tam ona dön."""
        x, y = xy
        dx, dy = x - self.yer[0], y - self.yer[1]
        uzaklik = math.hypot(dx, dy)
        k = (uzaklik - YAKLASMA_MM) / uzaklik          # yolun ne kadarını gideceğiz (0..1)
        self.git(self.yer[0] + dx * k, self.yer[1] + dy * k)
        self.don(math.degrees(math.atan2(y - self.yer[1], x - self.yer[0])))

    def ileri(self, mm):
        """Yönü değiştirmeden mm kadar düz git (eksi: geri). Odometriyle ölçer, yavaş: 5 cm/s."""
        bas = self.yer[:2]
        while rclpy.ok() and math.hypot(self.yer[0] - bas[0], self.yer[1] - bas[1]) < abs(mm) - 2:
            self.sur(math.copysign(0.05, mm), 0.0)
            time.sleep(0.05)
        self.sur(0.0, 0.0)

    def ince_ayar(self, xy):
        """Kameraya bak, nesneyi bul; tam karşına al ve YAKLASMA_MM'ye getir. En çok 3 deneme.
        Döndürür: nesnenin son görülen yeri (odaya göre)."""
        for deneme in range(3):
            gorulen = harita.gorulen_nesneler(self.taze_goruntu(), H, self.yer)
            yakinlar = [g for g in gorulen if math.hypot(g[0] - xy[0], g[1] - xy[1]) < 100]
            if not yakinlar:
                if deneme == 0:
                    self.get_logger().warn("  nesne görünmüyor")
                    return None                          # hiç görmedik: yerinde değil ya da görüş dışında
                break                                    # önceki bakışta gördük ve düzelttik: o yer yeterince iyi
            xy = min(yakinlar, key=lambda g: math.hypot(g[0] - xy[0], g[1] - xy[1]))
            x, y = rovere_gore(xy, self.yer)
            if abs(x - YAKLASMA_MM) < 5 and abs(y) < 5:          # 5 mm içinde: tamam
                break
            self.don(self.yer[2] + math.degrees(math.atan2(y, x)))
            self.ileri(math.hypot(x, y) - YAKLASMA_MM)
        return xy

    def kup_acisi(self, xy):
        """Taze görüntüde xy'ye 100 mm'den yakın nesnenin odaya göre küp açısı (0..90). Göremezse None."""
        for nokta, sinif, aci in harita.gorulen_sekiller(self.taze_goruntu(), H, self.yer):
            if math.hypot(nokta[0] - xy[0], nokta[1] - xy[1]) < 100:
                return aci
        return None

    def merkez(self):
        """Dönme merkezinin odadaki yeri: kol ekseni + R(yön)·c. Yerinde dönerken sabit kalan nokta budur."""
        cx, cy = r.TEKER_X, r.DONME_Y
        a = math.radians(self.yer[2])
        return (self.yer[0] + cx * math.cos(a) - cy * math.sin(a),
                self.yer[1] + cx * math.sin(a) + cy * math.cos(a))

    def merkeze_git(self, mx, my):
        """Dönme merkezini (mx, my)'ye götür: önce o yöne dön (merkez oynamaz), sonra düz sür."""
        x, y = self.merkez()
        if math.hypot(mx - x, my - y) < 10:
            return
        self.don(math.degrees(math.atan2(my - y, mx - x)))
        while rclpy.ok():
            x, y = self.merkez()
            mesafe = math.hypot(mx - x, my - y)
            fark = kesif_dugumu.aci_farki(math.degrees(math.atan2(my - y, mx - x)), self.yer[2])
            if mesafe < 5 or abs(fark) > 60:
                break
            self.sur(min(max(mesafe / 1000 * 0.5, 0.03), 0.15), math.radians(fark) * 1.5)
            time.sleep(0.05)
        self.sur(0.0, 0.0)

    def hizali_dur(self, xy, yon_derece):
        """Nesneye yon_derece yönünden bakarak YAKLASMA_MM + 150 önünde dur.
        Dönme merkezini hedeflenir: son dönüş onu oynatmaz, kol ekseni tam istenen yere gelir."""
        cx, cy = r.TEKER_X, r.DONME_Y
        a = math.radians(yon_derece)
        on = YAKLASMA_MM + 150
        px, py = xy[0] - on * math.cos(a), xy[1] - on * math.sin(a)   # son duruşta kol ekseni burada
        mx = px + cx * math.cos(a) - cy * math.sin(a)                  # o duruşta dönme merkezi
        my = py + cx * math.sin(a) + cy * math.cos(a)
        self.ileri(-150)
        self.merkeze_git(mx, my)
        self.don(yon_derece)

    def aruco_sifirla(self):
        """Yerdeki ArUco'ya bak, yerimizi kameradan ölç; düzeltmeyi öyle seç ki odometri bunu göstersin."""
        koseler = aruco.aruco_bul(self.taze_goruntu())
        if koseler is None:
            self.get_logger().warn("  ArUco görünmüyor: odometri düzeltilmedi")
            return
        gx, gy, gd = aruco.rover_konumu(hg.piksel_mm(H, koseler), aruco.gercek_koseler())
        hx, hy, hd = self.ham
        a = gd - hd
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        once = self.yer
        self.duzeltme = (a, gx - (c * hx - s * hy), gy - (s * hx + c * hy))
        self.yer = (gx, gy, gd)                  # sonraki odom mesajını bekleme: ölçülen yer hemen geçerli
        self.get_logger().info(f"  ArUco: odometri ({once[0]:.0f}, {once[1]:.0f}, {once[2]:.1f}°) -> "
                               f"({gx:.0f}, {gy:.0f}, {gd:.1f}°)")

    def depodan_cik(self, hedef):
        """Depodan, yere konmuş nesnelere çarpmadan çık: önce düz geri, sonra hedefin tarafındaki yan kapıya."""
        self.ileri(DEPO_ARKA - self.yer[0])                       # yön 0°: düz geri, (-300, 0)'a
        self.git(DEPO_ARKA, math.copysign(DEPO_YAN, hedef[1]))

    def depoya_gir(self):
        """Depoya arkadan gir: bulunduğumuz taraftaki yan kapı, sonra (-300, 0), yüz ileri. Sonra yanas düz gelir."""
        self.git(DEPO_ARKA, math.copysign(DEPO_YAN, self.yer[1]))
        self.git(DEPO_ARKA, 0)
        self.don(0)

    def yanas(self):
        """Depoya yanaş: sonunda kol ekseni (0, 0)'da, yön 0° olsun. ArUco ile ölç, gerekirse geri çekilip tekrarla.
        Yerinde dönerken kol ekseni değil dönme merkezi c = (TEKER_X, DONME_Y) sabit kalır (B5 bulgusu)."""
        cx, cy = r.TEKER_X, r.DONME_Y
        for deneme in range(3):
            yon = math.atan2(-self.yer[1], -self.yer[0])          # depoya doğru gideceğiz: varınca yönümüz bu
            hx = cx - (cx * math.cos(yon) - cy * math.sin(yon))   # bu yönde durunca dönme merkezi (cx, cy)'de
            hy = cy - (cx * math.sin(yon) + cy * math.cos(yon))   # olsun diye kol ekseni nerede durmalı
            self.git(hx, hy)
            self.ileri(math.hypot(hx - self.yer[0], hy - self.yer[1]))   # git 20 mm erken durur: kalanı düz git
            self.don(0)                                           # merkez yerinde kalır, kol ekseni (0, 0)'a gelir
            self.aruco_sifirla()
            hata = math.hypot(self.yer[0], self.yer[1])
            self.get_logger().info(f"  yanaşma {deneme + 1}: kol ekseni ({self.yer[0]:.0f}, {self.yer[1]:.0f}), "
                                   f"{hata:.0f} mm")
            if hata < 10:
                break
            self.ileri(-250)                                      # geri çekil, düz doğrultudan yeniden yanaş

    def topla_bir(self, i, sinif, xy):
        """Bir nesneye yaklaş, kamerayla bul, küpse yüzüne dik gel, al. 2 deneme: ikincisinde 150 mm geri çekilir.
        Döndürür: True alındı, False alınamadı."""
        for deneme in range(2):
            if deneme > 0:
                self.get_logger().warn(f"  {i}: yeniden deneniyor")
                self.ileri(-150)                             # geri çekil: yaklaşma ve bakış baştan
            self.yaklas(xy)
            bulunan = self.ince_ayar(xy)
            if bulunan is None:
                continue
            if sinif == "kup":
                for tur in range(3):
                    aci = self.kup_acisi(bulunan)
                    if aci is None:
                        break                                # açıyı göremedik: olduğu gibi al
                    bakis = math.degrees(math.atan2(bulunan[1] - self.yer[1], bulunan[0] - self.yer[0]))
                    fark = sar90(aci - bakis)
                    self.get_logger().info(f"  {i}: hizalama {tur}: küp {aci:.1f}°, bakış {bakis:.1f}°, "
                                           f"fark {fark:.1f}°")
                    if abs(fark) < HIZALAMA_ESIK or tur == 2:
                        break
                    self.hizali_dur(bulunan, bakis + fark)
                    yeni = self.ince_ayar(bulunan)
                    if yeni is not None:
                        bulunan = yeni
            x, y = rovere_gore(bulunan, self.gercek)         # SADECE ölçüm: gerçek yerden bakınca nesne nerede
            self.get_logger().info(f"  {i}: {sinif} önümde x {x:.0f} mm, y {y:.0f} mm, alınıyor")
            if self.al(sinif, bulunan):
                self.get_logger().info(f"  {i}: sepette, {sinif} yuvası {self.dolu[sinif] - 1}")
                return True
        return False
    
    def d_kesif(self):
        """KEŞİF: odayı gez, haritayı çıkar (ya da kesif_atla ile son CSV'den oku). Sınıf kameradan (B8b)."""
        if self.kesif_atla:
            while self.yer is None:                  # odometri gelsin (DON'da git() kullanacak)
                time.sleep(0.1)
            self.liste = [(sinif, xy) for xy, sinif in son_harita()]
        else:
            self.kesif()
            self.liste = [(harita.sinif_karari(n), tuple(n["xy"])) for n in self.nesneler]
        self.get_logger().info(f"Haritada {len(self.liste)} nesne: "
                               f"{sum(1 for s, _ in self.liste if s == 'kup')} küp, "
                               f"{sum(1 for s, _ in self.liste if s == 'silindir')} silindir")
        return "PLAN"

    def d_plan(self):
        """PLAN: hangi nesne hangi turda, hangi sırayla (B6)."""
        if self.strateji == "acgozlu":
            self.turlar = plan.acgozlu(self.liste)
        else:
            self.turlar = plan.planli(self.liste)[1]
        yol = sum(plan.tur_uzunlugu(t, self.liste) for t in self.turlar)
        self.get_logger().info(f"{self.strateji}: {self.turlar}, {yol / 1000:.2f} m")
        return "TOPLA"

    def d_topla(self):
        """TOPLA: bu turdaki nesnelere sırayla yaklaş, kamerayla ince ayar yap, kolla al, sepete koy."""
        ilk = self.liste[self.turlar[self.tur_no][0]][1]           # bu turun ilk nesnesinin yeri
        self.depodan_cik(ilk)
        for i in self.turlar[self.tur_no]:
            sinif, xy = self.liste[i]
            if not self.topla_bir(i, sinif, xy):
                self.atlanan.append(i)
                self.get_logger().warn(f"  {i}: {sinif} ATLANDI (2 denemede alınamadı)")
        return "DON"

    def d_don(self):
        """DÖN: depoya yanaş (ArUco'nun önü, oda orijini), işarete bakıp odometriyi sıfırla."""
        self.depoya_gir()
        self.yanas()
        return "BOSALT"

    def d_bosalt(self):
        """BOŞALT: sepetteki nesneleri tek tek sınıfının bırakma alanına koy. Tur kaldıysa yeniden TOPLA."""
        for sinif, yuva, ad in self.sepet:
            if self.bosalt_bir(sinif, yuva, ad):
                self.get_logger().info(f"  {sinif} yuva {yuva} -> {sinif} alanı, yer {self.birakilan[sinif] - 1}")
        self.sepet = []
        self.dolu = {"kup": 0, "silindir": 0}            # sepet boşaldı: yuvalar baştan
        self.tur_no += 1
        return "TOPLA" if self.tur_no < len(self.turlar) else "BITTI"

    def ozet_yaz(self, t0):
        """Görev özetini olcumler/gorev_ozet.csv'ye bir satır olarak ekle (B8: planlı ve açgözlü kıyası)."""
        dosya = os.path.join(_KOK, "olcumler", "gorev_ozet.csv")
        yeni = not os.path.exists(dosya)
        plan_m = sum(plan.tur_uzunlugu(t, self.liste) for t in self.turlar) / 1000
        surus_m = (self.yollar.get("TOPLA", 0.0) + self.yollar.get("DON", 0.0)) / 1000
        s = self.sureler
        with open(dosya, "a", encoding="utf-8") as f:
            if yeni:
                f.write("tarih,strateji,tur,plan_m,surus_m,toplam_s,topla_s,don_s,bosalt_s,alinan,toplam\n")
            f.write(f"{time.strftime('%Y-%m-%d %H:%M')},{self.strateji},{len(self.turlar)},{plan_m:.2f},"
                    f"{surus_m:.2f},{time.time() - t0:.0f},{s.get('TOPLA', 0):.0f},{s.get('DON', 0):.0f},"
                    f"{s.get('BOSALT', 0):.0f},{len(self.liste) - len(self.atlanan)},{len(self.liste)}\n")
        self.get_logger().info(f"Özet: {dosya}")

    def calis(self):
        """Durum makinesi: her durum işini yapar ve SIRADAKİ durumun adını döndürür. Süre ve yolu durum durum ölçer."""
        adimlar = {"KESIF": self.d_kesif, "PLAN": self.d_plan, "TOPLA": self.d_topla,
                   "DON": self.d_don, "BOSALT": self.d_bosalt}
        durum, t0 = "KESIF", time.time()
        while rclpy.ok() and durum != "BITTI":
            self.get_logger().info(f"=== {durum} ===")
            t, yol = time.time(), self.yol_mm
            sonraki = adimlar[durum]()
            self.sureler[durum] = self.sureler.get(durum, 0.0) + time.time() - t
            self.yollar[durum] = self.yollar.get(durum, 0.0) + self.yol_mm - yol
            durum = sonraki
        toplam = len(self.liste)
        self.get_logger().info(f"BİTTİ: {time.time() - t0:.0f} s, alınan {toplam - len(self.atlanan)}/{toplam}, "
                               f"atlanan {self.atlanan}")
        self.ozet_yaz(t0)
def main():
    kesif_dugumu.main(Toplama)