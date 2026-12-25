"""Robot Kol V3 - nesne tespiti (RobotKol2 adım 10 kodu). Sadece görüntü dizisi alır, dizi/sayı döndürür."""

import cv2
import numpy as np

import sahne

from homografi import piksel_mm

S_ESIK = 100          # doygunluk eşiği: tahta/gölge ~0, masa ~77, nesneler ~160+
CEKIRDEK = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def nesne_maskesi(goruntu, s_esik=S_ESIK):
    """Renkli (doygun) pikseller 255, gerisi 0 olan maske. Rengin kendisine bakmaz, sadece 'renkli mi'ye."""
    hsv = cv2.cvtColor(goruntu, cv2.COLOR_BGR2HSV)
    maske = np.where(hsv[:, :, 1] > s_esik, 255, 0).astype(np.uint8)
    maske = cv2.morphologyEx(maske, cv2.MORPH_OPEN, CEKIRDEK)    # tek tük gürültü noktalarını sil
    maske = cv2.morphologyEx(maske, cv2.MORPH_CLOSE, CEKIRDEK)   # nesne içindeki küçük delikleri kapat
    return maske

EN_AZ_ALAN = 300      # piksel²: bundan küçük lekeler gürültü (en küçük küp ~2100)


def nesneleri_bul(maske, en_az_alan=EN_AZ_ALAN):
    """Maskedeki her leke için {'kontur', 'alan', 'merkez' (u, v)} sözlüğü; büyükten küçüğe sıralı liste."""
    konturlar, _ = cv2.findContours(maske, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    nesneler = []
    for k in konturlar:
        M = cv2.moments(k)
        if M["m00"] < en_az_alan:          # m00 = alan
            continue
        merkez = (M["m10"] / M["m00"], M["m01"] / M["m00"])
        nesneler.append({"kontur": k, "alan": M["m00"], "merkez": merkez})
    return sorted(nesneler, key=lambda n: n["alan"], reverse=True)

KAMERA_AYAK_MM = sahne.TAHTA_ORTA     # kameranın tahtadaki dik izdüşümü (görüntü merkezi)
KAMERA_YUKSEKLIK_MM = sahne.KAMERA[2] - sahne.TAHTA_KALINLIK   # kameranın tahta yüzeyinden yüksekliği


def yukseklik_duzelt(xy, h, ayak=KAMERA_AYAK_MM, hc=KAMERA_YUKSEKLIK_MM):
    """Homografinin tahta düzleminde verdiği xy'yi, h mm yükseklikteki noktanın gerçek xy'sine çevirir."""
    oran = (hc - h) / hc
    return (ayak[0] + (xy[0] - ayak[0]) * oran,
            ayak[1] + (xy[1] - ayak[1]) * oran)

V_ESIK = 180          # parlaklık eşiği: üst yüz ~216-222, yan yüzler daha karanlık


def ust_yuz_maskesi(goruntu, kontur, v_esik=V_ESIK):
    """Konturun içindeki parlak (V > v_esik) pikseller 255, gerisi 0: nesnenin üst yüzü."""
    v = cv2.cvtColor(goruntu, cv2.COLOR_BGR2HSV)[:, :, 2]
    ic = np.zeros(v.shape, np.uint8)
    cv2.drawContours(ic, [kontur], -1, 255, -1)          # konturun içini 255 ile doldur
    return np.where((ic > 0) & (v > v_esik), 255, 0).astype(np.uint8)


def ust_yuz_merkezi(goruntu, kontur, v_esik=V_ESIK):
    """Üst yüzün merkezi (u, v); hiç parlak piksel yoksa None."""
    M = cv2.moments(ust_yuz_maskesi(goruntu, kontur, v_esik), binaryImage=True)
    if M["m00"] == 0:
        return None
    return (M["m10"] / M["m00"], M["m01"] / M["m00"])

DOLGUNLUK_ESIK = 0.89   # alan / en küçük dikdörtgen alanı: kare ~1.00, daire ~0.785 (pi/4)


def en_buyuk_kontur(maske):
    """Maskedeki en büyük lekenin konturu; leke yoksa None."""
    konturlar, _ = cv2.findContours(maske, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    return max(konturlar, key=cv2.contourArea) if konturlar else None


def sinifla(ust_maske, esik=DOLGUNLUK_ESIK):
    """Üst yüz maskesinden ('kup' ya da 'silindir', dolgunluk). Döndürmeye dayanıklı."""
    k = en_buyuk_kontur(ust_maske)                        # en büyük leke = üst yüz
    if k is None:
        return None, 0.0
    (_, (w, h), _) = cv2.minAreaRect(k)                   # merkez, (en, boy), açı
    if w * h == 0:
        return None, 0.0
    dolgunluk = cv2.contourArea(k) / (w * h)
    return ("kup" if dolgunluk > esik else "silindir"), dolgunluk


def ust_yuz_kenari_mm(ust_maske, H):
    """Üst yüzü saran en küçük dikdörtgenin ortalama kenarı (tahta düzleminde görünen, mm)."""
    k = en_buyuk_kontur(ust_maske)
    if k is None:
        return None
    kose = cv2.boxPoints(cv2.minAreaRect(k))                       # 4 köşe, piksel
    mm = np.array(piksel_mm(H, [tuple(p) for p in kose]))          # 4 köşe, mm
    return float(np.mean([np.linalg.norm(mm[i] - mm[(i + 1) % 4]) for i in range(4)]))


def yukseklik_tahmini(kenar_mm, hc=KAMERA_YUKSEKLIK_MM):
    """Yüksekliği genişliğine eşit nesne için (küp, bizim silindirler) görünen kenardan gerçek yükseklik."""
    return hc * kenar_mm / (hc + kenar_mm)

def renk_adi(goruntu, ust_maske):
    """Üst yüzün baskın rengi: 'kirmizi', 'mavi' ya da 'diger'. OpenCV'de ton (H) 0-179 arası."""
    ton = cv2.cvtColor(goruntu, cv2.COLOR_BGR2HSV)[:, :, 0][ust_maske > 0]
    if ton.size == 0:
        return "diger"
    h = float(np.median(ton))
    if h < 10 or h > 170:          # kırmızı tonun iki ucunda: 0'a ve 180'e yakın
        return "kirmizi"
    if 95 < h < 130:
        return "mavi"
    return "diger"

def nesneleri_tani(goruntu, H):
    """Görüntüdeki her nesne: {'sinif', 'renk', 'h', 'xy', 'merkez', 'kontur'}. Hepsi sadece görüntüden."""
    sonuc = []
    for n in nesneleri_bul(nesne_maskesi(goruntu)):
        ust = ust_yuz_maskesi(goruntu, n["kontur"])
        kenar = ust_yuz_kenari_mm(ust, H)
        if kenar is None:                      # üst yüz görünmüyor: güvenilir ölçüm yok, atla
            continue
        h = yukseklik_tahmini(kenar)
        merkez = ust_yuz_merkezi(goruntu, n["kontur"])
        sonuc.append({"sinif": sinifla(ust)[0], "renk": renk_adi(goruntu, ust), "h": h,
                      "xy": yukseklik_duzelt(piksel_mm(H, merkez), h),
                      "merkez": merkez, "kontur": n["kontur"]})
    return sonuc

def ust_yuz_zeminde(goruntu, kontur, H, h, ayak, hc):
    """Üst yüz konturunun noktaları, h mm yükseklikteki gerçek yerleri (mm). Eğik bakışta şekli düzeltir."""
    k = en_buyuk_kontur(ust_yuz_maskesi(goruntu, kontur))
    if k is None:
        return None
    mm = piksel_mm(H, [tuple(map(float, p[0])) for p in k])         # yerde sanılan yerler
    return np.array([yukseklik_duzelt(p, h, ayak, hc) for p in mm], np.float32)


def sekil_ve_aci(nokta_mm, esik=DOLGUNLUK_ESIK):
    """Zemine düzleştirilmiş üst yüzden (sınıf, dolgunluk, açı). Açı küp için 0..90 derece."""
    (_, (w, h), aci) = cv2.minAreaRect(nokta_mm)
    if w * h == 0:
        return None, 0.0, 0.0
    dolgunluk = cv2.contourArea(nokta_mm) / (w * h)
    return ("kup" if dolgunluk > esik else "silindir"), dolgunluk, aci % 90


KARE_SAPMA = 4.0      # mm: lekenin 20x20 kareden farkı bundan büyükse açıya güvenme


def kup_acisi_kutuda(goruntu, kutu, H, boy, ayak, hc):
    """YOLO kutusunun içinde küpün üst yüzünü bul, açısını döndür (0..90 derece); emin değilse None.
    Sabit eşik yok: birçok eşik denenir, zemine düzleştirilince boy x boy kareye en çok benzeyen leke seçilir."""
    u0, v0 = max(int(kutu[0]) - 4, 0), max(int(kutu[1]) - 4, 0)
    kesit = cv2.GaussianBlur(goruntu[v0:int(kutu[3]) + 5, u0:int(kutu[2]) + 5], (3, 3), 0)
    hsv = cv2.cvtColor(kesit, cv2.COLOR_BGR2HSV)
    en_iyi, en_az = None, KARE_SAPMA
    for kanal in (hsv[:, :, 1], hsv[:, :, 2], *cv2.split(kesit)):      # doygunluk, parlaklık, mavi, yeşil, kırmızı
        for esik in np.unique(np.percentile(kanal, range(15, 95, 5))):
            for maske in (kanal > esik, kanal <= esik):
                k = en_buyuk_kontur(maske.astype(np.uint8) * 255)
                if k is None or len(k) < 20:
                    continue
                mm = piksel_mm(H, k.reshape(-1, 2) + [u0, v0])
                mm = np.stack(yukseklik_duzelt(mm.T, boy, ayak, hc), axis=1).astype(np.float32)
                _, (w, h), aci = cv2.minAreaRect(mm)
                if w * h == 0:
                    continue
                sapma = abs(w - boy) + abs(h - boy) + boy * abs(1 - cv2.contourArea(mm) / (w * h))
                if sapma < en_az:
                    en_iyi, en_az = aci % 90, sapma
    return en_iyi

