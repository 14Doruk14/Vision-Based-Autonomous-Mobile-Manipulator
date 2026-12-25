"""Robot Kol V3 adım 4f (B5) - keşif haritası: rover'ın gördüğünü oda koordinatına çevirme."""
import numpy as np
import cv2
import homografi as hg
import rover as r
import tespit as ts

NESNE_YARI = 10.0          # 20 mm nesnenin yarısı: lekenin ortası yerden ~10 mm yüksekte

AYNI_NESNE_MM = 100.0      # iki görüş bundan yakınsa aynı nesne (en yakın iki nesne ~450 mm aralıklı)

def haritaya_ekle(nesneler, xy, sinif=None):
    """Yeni bir görüşü haritaya işle. nesneler: [{'xy': dizi, 'sayi': kaç kez görüldü, 'oy': {sınıf: sayı}}, ...]
    Yakında nesne varsa onun yerini ortalamayla güncelle ve sınıfına oy ver, yoksa yeni nesne ekle."""
    xy = np.asarray(xy, dtype=float)
    for n in nesneler:
        if np.hypot(*(n["xy"] - xy)) < AYNI_NESNE_MM:
            n["xy"] = (n["xy"] * n["sayi"] + xy) / (n["sayi"] + 1)     # yürüyen ortalama
            n["sayi"] += 1
            if sinif is not None:
                n["oy"][sinif] = n["oy"].get(sinif, 0) + 1
            return
    nesneler.append({"xy": xy, "sayi": 1, "oy": {sinif: 1} if sinif is not None else {}})

def sinif_karari(n):
    """Haritadaki nesnenin en çok oy alan sınıfı; hiç oy yoksa None."""
    return max(n["oy"], key=n["oy"].get) if n["oy"] else None

def teker_duzelt(odom_yeri, merkez=(r.TEKER_X, r.DONME_Y)):
    """Gazebo odometrisi rover'ın DÖNME MERKEZİNİ izler; biz kol ekseninin (rover orijininin) yerini istiyoruz.
    merkez: dönme merkezi, rover'a göre (x ileri, y sol) mm. Formül: orijin = odom + c - R(θ)·c"""
    x, y, derece = odom_yeri
    a = np.radians(derece)
    cx, cy = merkez
    return (x + cx - (cx * np.cos(a) - cy * np.sin(a)),
            y + cy - (cx * np.sin(a) + cy * np.cos(a)),
            derece)

BIRAKMA_PAYI = 120.0       # bırakma alanının merkezine bundan yakın lekeler nesne değil (alan yarısı 65 mm)


def birakmada(xy):
    """Odaya göre (x, y) bir bırakma alanının üstünde mi? (renkli yamalar nesne sanılmasın)"""
    return any(np.hypot(xy[0] - bx, xy[1] - by) < BIRAKMA_PAYI
               for bx, by in (r.birakma_merkezi("kup"), r.birakma_merkezi("silindir")))

def odaya_cevir(xy, rover_yeri):
    """Rover'a göre bir nokta (x, y mm) -> odaya göre (x, y mm).
    rover_yeri: (x mm, y mm, yön derece), rover_konumu'nun ya da odometrinin verdiği."""
    rx, ry, derece = rover_yeri
    teta = np.radians(derece)
    c, s = np.cos(teta), np.sin(teta)
    R = np.array([[c, -s], [s, c]])
    return R @ np.asarray(xy, dtype=float) + [rx, ry]

def kenara_degiyor(kontur, goruntu):
    """Leke görüntünün kenarına değiyor mu? (nesnenin bir kısmı görüntü dışında: ortası yanlış olur)"""
    x, y, w, h = cv2.boundingRect(kontur)                  # lekeyi saran dikdörtgen
    yukseklik, genislik = goruntu.shape[:2]
    return x <= 1 or y <= 1 or x + w >= genislik - 1 or y + h >= yukseklik - 1

def gorulen_nesneler(goruntu, H, rover_yeri):
    """Görüntüdeki her renkli leke -> odaya göre (x, y) mm. Liste döndürür."""
    sonuc = []
    for n in ts.nesneleri_bul(ts.nesne_maskesi(goruntu), en_az_alan=100):
        if kenara_degiyor(n["kontur"], goruntu):
                continue
        xy = hg.piksel_mm(H, n["merkez"])                                # rover'a göre, ama yerde sanıyor
        xy = ts.yukseklik_duzelt(xy, NESNE_YARI, r.KAMERA[:2], r.KAMERA[2])  # 10 mm yükseklik düzeltmesi
        sonuc.append(odaya_cevir(xy, rover_yeri))                        # rover'a göre -> odaya göre
    return sonuc

def gorulen_sekiller(goruntu, H, rover_yeri):
    """Görüntüdeki her nesne -> (odaya göre xy, sınıf, odaya göre küp açısı 0..90).
    Üst yüz zemine düzleştirilerek ölçülür (B8b)."""
    sonuc = []
    for n in ts.nesneleri_bul(ts.nesne_maskesi(goruntu), en_az_alan=100):
        if kenara_degiyor(n["kontur"], goruntu):
            continue
        nokta = ts.ust_yuz_zeminde(goruntu, n["kontur"], H, 2 * NESNE_YARI, r.KAMERA[:2], r.KAMERA[2])
        if nokta is None:
            continue
        sinif, _, aci = ts.sekil_ve_aci(nokta)
        xy = odaya_cevir(nokta.mean(axis=0), rover_yeri)
        sonuc.append((xy, sinif, (aci + rover_yeri[2]) % 90))
    return sonuc

def yolo_sekiller(goruntu, tespitler, H, rover_yeri):
    """gorulen_sekiller'in YOLO'lu hali, aynı biçimde döner: (odaya göre xy, sınıf, odaya göre küp açısı ya da None).
    tespitler: [(sınıf, (u0, v0, u1, v1)), ...] piksel, bu görüntüye ait."""
    yukseklik, genislik = goruntu.shape[:2]
    sonuc = []
    for sinif, (u0, v0, u1, v1) in tespitler:
        if u0 <= 1 or v0 <= 1 or u1 >= genislik - 1 or v1 >= yukseklik - 1:
            continue                                                     # yarısı dışarıda: ortası yanlış olur
        xy = hg.piksel_mm(H, ((u0 + u1) / 2, (v0 + v1) / 2))
        xy = ts.yukseklik_duzelt(xy, NESNE_YARI, r.KAMERA[:2], r.KAMERA[2])   # kutunun ortası ~ nesnenin ortası
        aci = None
        if sinif == "kup":
            aci = ts.kup_acisi_kutuda(goruntu, (u0, v0, u1, v1), H, 2 * NESNE_YARI, r.KAMERA[:2], r.KAMERA[2])
        if aci is not None:
            aci = (aci + rover_yeri[2]) % 90
        sonuc.append((odaya_cevir(xy, rover_yeri), sinif, aci))
    return sonuc