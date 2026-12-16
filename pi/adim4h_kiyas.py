"""Adım 4h ölçümü (B8): planlı ve açgözlü görev koşularını karşılaştır -> tablo + goruntuler/b8_kiyas.png."""
import csv
import os

import matplotlib.pyplot as plt

KLASOR = os.path.dirname(os.path.abspath(__file__))                       # .../RobotKolV3/pi
DOSYA = os.path.join(KLASOR, "..", "olcumler", "gorev_ozet.csv")
STRATEJILER = ["planli", "acgozlu"]
ADLAR = {"planli": "Planlı", "acgozlu": "Açgözlü"}
RENK = {"planli": "#257de0", "acgozlu": "#f47230"}      # mavi ve turuncu: renk körlüğünde de ayrışan ikili
OLCULER = [("plan_m", "Planlanan yol (m)"), ("surus_m", "Sürülen yol (m)"), ("toplam_s", "Toplam süre (s)")]

with open(DOSYA, encoding="utf-8") as f:
    satirlar = [s for s in csv.DictReader(f) if s["strateji"] in STRATEJILER]


def degerler(strateji, olcu):
    """Bir stratejinin bütün koşularında bir ölçünün değerleri: [11.6, 11.7, ...]"""
    return [float(s[olcu]) for s in satirlar if s["strateji"] == strateji]


def ortalama(liste):
    return sum(liste) / len(liste)


# 1) Tablo: ortalamalar ve planlının kazancı
print(f"{'':20s}{'Planlı':>10s}{'Açgözlü':>10s}{'kazanç':>9s}")
for olcu, ad in OLCULER + [("topla_s", "TOPLA süresi (s)"), ("don_s", "DÖN süresi (s)"), ("bosalt_s", "BOŞALT süresi (s)")]:
    p, a = ortalama(degerler("planli", olcu)), ortalama(degerler("acgozlu", olcu))
    print(f"{ad:20s}{p:10.2f}{a:10.2f}{100 * (a - p) / a:8.1f}%")
for s in STRATEJILER:
    alinan = sum(int(x["alinan"]) for x in satirlar if x["strateji"] == s)
    toplam = sum(int(x["toplam"]) for x in satirlar if x["strateji"] == s)
    print(f"{ADLAR[s]}: {len(degerler(s, 'toplam_s'))} koşu, başarı {alinan}/{toplam}")

# 2) Grafik: her ölçü ayrı panel (ölçekleri farklı), çubuk = ortalama, nokta = tek koşu
fig, eksenler = plt.subplots(1, 3, figsize=(10, 3.6))
for ax, (olcu, ad) in zip(eksenler, OLCULER):
    for j, s in enumerate(STRATEJILER):
        d = degerler(s, olcu)
        m = ortalama(d)
        ax.bar(j, m, width=0.6, color=RENK[s])
        ax.plot([j] * len(d), d, "o", color="#191919", markersize=4)
        ax.annotate(f"{m:.2f}" if olcu != "toplam_s" else f"{m:.0f}", (j, m), xytext=(0, 8),
                    textcoords="offset points", ha="center", color="#191919")
    ax.set_xticks([0, 1], [ADLAR[s] for s in STRATEJILER])
    ax.set_title(ad, fontsize=10)
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(axis="y", color="#e5e5e5")
    ax.set_axisbelow(True)
fig.tight_layout()
cikti = os.path.join(KLASOR, "..", "goruntuler", "b8_kiyas.png")
fig.savefig(cikti, dpi=150)
print("Kaydedildi:", cikti)