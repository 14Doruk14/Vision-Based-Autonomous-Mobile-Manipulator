"""B9 P8: oda dünyasının zorlaştırılmış varyantları (ışık, zemin, renk). rover_dunya_olustur.py'ye dokunmaz.
Her varyant, aynı odanın SDF'sinde tek bir şeyi değiştirir; B8b'nin 180 duruşu bu dünyalarda yeniden çekilir."""
import os

import cv2
import numpy as np

import rover_dunya_olustur as rd

KLASOR = os.path.dirname(os.path.abspath(__file__))
GUNES = '<light name="gunes" type="directional">'


def zemin_dokusu(yol, piksel=2048, tohum=0):
    """Desenli zemin: sıcak tonlu ahşap şeritler + damarlar. Renk doygunluğu (S) bilerek 60-140: klasik eşik 100."""
    rng = np.random.default_rng(tohum)
    hsv = np.zeros((piksel, piksel, 3), np.uint8)
    serit = piksel // 24                                       # 6 m / 24 = 250 mm genişliğinde tahtalar
    for i in range(24):
        h, s, v = rng.integers(10, 22), rng.integers(60, 140), rng.integers(120, 200)
        hsv[:, i * serit:(i + 1) * serit] = (h, s, v)
    damar = (np.sin(np.linspace(0, 400, piksel))[:, None] * 18 + rng.normal(0, 6, (piksel, piksel))).astype(np.int16)
    hsv[..., 2] = np.clip(hsv[..., 2].astype(np.int16) + damar, 0, 255).astype(np.uint8)
    cv2.imwrite(yol, cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))


def wsl_yolu(yol):
    """Gazebo WSL'de çalışıyor: C:\\... -> /mnt/c/... (Linux'ta çalıştırılırsa yol olduğu gibi kalır)."""
    yol = os.path.abspath(yol).replace("\\", "/")
    return f"/mnt/{yol[0].lower()}{yol[2:]}" if yol[1:2] == ":" else yol


def varyant(ad):
    """ad -> SDF metni. Renk varyantları rd.RENK'i geçici değiştirip dünyayı yeniden üretir."""
    eski = dict(rd.RENK)
    if ad == "soluk":                                          # pastel: doygunluk ~ 0,25-0,3 (S ~ 65-75)
        rd.RENK.update(kirmizi="0.80 0.58 0.56 1", mavi="0.56 0.62 0.80 1")
    elif ad == "yeni_renk":                                    # eğitimde hiç görülmemiş tonlar
        rd.RENK.update(kirmizi="0.15 0.70 0.20 1", mavi="0.90 0.80 0.10 1")
    sdf = rd.dunya("oda")
    rd.RENK.clear(); rd.RENK.update(eski)
    if ad == "los":                                            # güneş üçte bire, ortam ışığı düşük
        sdf = sdf.replace("<diffuse>0.9 0.9 0.9 1</diffuse>", "<diffuse>0.3 0.3 0.3 1</diffuse>", 1)
        sdf = sdf.replace(GUNES, '<scene><ambient>0.15 0.15 0.15 1</ambient></scene>\n    ' + GUNES, 1)
    elif ad == "yan_isik":                                     # alçaktan, yandan: uzun gölge, tek yüz parlak
        sdf = sdf.replace("<direction>-0.3 0.2 -1</direction>", "<direction>-0.2 1 -0.35</direction>", 1)
    elif ad == "desenli_zemin":
        doku = os.path.join(KLASOR, "p8_zemin.png")
        zemin_dokusu(doku)
        bas = sdf.index('<model name="zemin">')
        son = sdf.index("</model>", bas)
        parca = sdf[bas:son]
        yeni = parca.replace(rd.malzeme("zemin"),
                             f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>{wsl_yolu(doku)}</albedo_map>"
                             f"</metal></pbr></material>")
        sdf = sdf[:bas] + yeni + sdf[son:]
    return sdf


def hsv_renk(h, s, v):
    """HSV (h 0-180 OpenCV ölçeği, s v 0-1) -> SDF renk metni 'r g b 1'."""
    b, g, r = cv2.cvtColor(np.uint8([[[h, s * 255, v * 255]]]), cv2.COLOR_HSV2BGR)[0, 0] / 255
    return f"{r:.3f} {g:.3f} {b:.3f} 1"


def rastgele_dunya(tohum):
    """Alan rastgeleleştirme: eğitim için bir dünya. Işık şiddeti/yönü, ortam ışığı, zemin (düz renk ya da
    rastgele tonlu ahşap/karo dokusu) ve iki nesne rengi rastgele. Test varyantlarının birebir aynısı değil,
    aralıkları kapsıyor."""
    rng = np.random.default_rng(1000 + tohum)
    eski = dict(rd.RENK)
    rd.RENK.update(kirmizi=hsv_renk(rng.integers(0, 180), rng.uniform(0.2, 1.0), rng.uniform(0.4, 1.0)),
                   mavi=hsv_renk(rng.integers(0, 180), rng.uniform(0.2, 1.0), rng.uniform(0.4, 1.0)))
    sdf = rd.dunya("oda")
    rd.RENK.clear(); rd.RENK.update(eski)
    isik = rng.uniform(0.25, 1.0)
    yukseklik = rng.uniform(0.3, 2.0)                          # yön vektörünün dikey bileşeni: alçak = uzun gölge
    aci = rng.uniform(0, 2 * np.pi)
    sdf = sdf.replace("<diffuse>0.9 0.9 0.9 1</diffuse>", f"<diffuse>{isik:.2f} {isik:.2f} {isik:.2f} 1</diffuse>", 1)
    sdf = sdf.replace("<direction>-0.3 0.2 -1</direction>",
                      f"<direction>{np.cos(aci):.2f} {np.sin(aci):.2f} {-yukseklik:.2f}</direction>", 1)
    ortam = rng.uniform(0.1, 0.5)
    sdf = sdf.replace(GUNES, f'<scene><ambient>{ortam:.2f} {ortam:.2f} {ortam:.2f} 1</ambient></scene>\n    ' + GUNES, 1)
    zemin = rng.integers(3)                                    # 0 düz renk, 1 ahşap, 2 karo
    if zemin == 0:
        malzeme = f"<material><ambient>{hsv_renk(rng.integers(0, 180), rng.uniform(0, 0.4), rng.uniform(0.4, 0.9))}" \
                  f"</ambient><diffuse>{hsv_renk(rng.integers(0, 180), rng.uniform(0, 0.4), rng.uniform(0.4, 0.9))}</diffuse></material>"
    else:
        doku = os.path.join(KLASOR, f"p8_rastgele_{tohum}.png")
        rastgele_doku(doku, rng, karo=(zemin == 2))
        malzeme = (f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><pbr><metal>"
                   f"<albedo_map>{wsl_yolu(doku)}</albedo_map></metal></pbr></material>")
    bas = sdf.index('<model name="zemin">')
    son = sdf.index("</model>", bas)
    return sdf[:bas] + sdf[bas:son].replace(rd.malzeme("zemin"), malzeme) + sdf[son:]


def rastgele_doku(yol, rng, karo, piksel=1024):
    """Rastgele tonlu ahşap şeritler ya da karo deseni (ham ve doygunluk rastgele)."""
    ton = rng.integers(0, 180)
    hsv = np.zeros((piksel, piksel, 3), np.uint8)
    adet = rng.integers(8, 30)
    boy = piksel // adet
    for i in range(adet):
        for j in range(adet if karo else 1):
            h = (ton + rng.integers(-8, 9)) % 180
            parca = (slice(i * boy, (i + 1) * boy), slice(j * boy, (j + 1) * boy)) if karo else \
                    (slice(None), slice(i * boy, (i + 1) * boy))
            hsv[parca[0], parca[1]] = (h, rng.integers(20, 150), rng.integers(90, 220))
    gurultu = rng.normal(0, 8, (piksel, piksel))
    hsv[..., 2] = np.clip(hsv[..., 2] + gurultu, 0, 255).astype(np.uint8)
    cv2.imwrite(yol, cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))


RASTGELE_SAYI = 8


VARYANTLAR = ("los", "yan_isik", "desenli_zemin", "soluk", "yeni_renk")

if __name__ == "__main__":
    for ad in VARYANTLAR:
        with open(os.path.join(KLASOR, f"p8_{ad}.sdf"), "w", encoding="utf-8") as f:
            f.write(varyant(ad))
        print(f"p8_{ad}.sdf yazıldı")
    for t in range(RASTGELE_SAYI):
        with open(os.path.join(KLASOR, f"p8_rastgele_{t}.sdf"), "w", encoding="utf-8") as f:
            f.write(rastgele_dunya(t))
    print(RASTGELE_SAYI, "rastgele eğitim dünyası yazıldı")
