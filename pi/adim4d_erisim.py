"""Adım 4d P1: kol yerdeki bandı ve sepetin 6 yuvasını erişebiliyor mu?"""
import kinematik_mk2 as k
import rover as r
import gorev

Z_YER = 10 - r.SASI_YUKSEKLIK                 # yerdeki küpün ortası, kol tabanına göre (-20)
Z_BIRAK = r.SEPET_YUKSEKLIK + 20              # yuvaya bırakma: nesnenin altı kenarın 5 mm üstünde
Z_GUVENLI = 70.0                              # taşırken geçiş yüksekliği

for x in range(232, 296, 7):                  # yerdeki bant, düz önde
    print(f"yer x {x}: {'OK' if k.ters_3b(x, 0, Z_YER) else 'ULAŞAMAZ'}")

for sinif in ("kup", "silindir"):
    for x, y in r.yuvalar(sinif):
        a = k.ters_3b(x, y, Z_BIRAK)
        b = k.ters_3b(x, y, Z_GUVENLI)
        print(f"{sinif:8s} yuva ({x:.0f}, {y:+.0f}): bırakma {'OK' if a else 'YOK'}, "
              f"geçiş {'OK' if b else 'YOK'}, taban {a[0] if a else 0:+.0f}°")

print("\nÖrnek plan: küp (263, 0) -> küp yuvası 0 (sol)")
plan = gorev.acilara_cevir(gorev.yerden_ara_noktalar((263, 0), 20, "kup", 0))
if plan is None:
    print("  ulaşılamıyor")
else:
    for ad, (taban, ust, tahrik, kiskac) in plan:
        print(f"  {ad:8s} taban {taban:+6.1f}  üst {ust:6.1f}  tahrik {tahrik:6.1f}  kıskaç {kiskac:4.0f}")