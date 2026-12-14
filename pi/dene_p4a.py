import harita

print(harita.teker_duzelt((0, 0, 0)))       # beklenen (0, 0, 0)
print(harita.teker_duzelt((0, 0, 90)))      # beklenen (60, -60, 90)
print(harita.teker_duzelt((0, 0, 180)))     # beklenen (120, 0, 180)
print(harita.birakmada((230, 130)))         # küp alanının üstü: True
print(harita.birakmada((700, -600)))        # sil_3: False

print(harita.teker_duzelt((0, 0, 90), merkez=(60, 0)))    # eski: (60, -60, 90)
print(harita.teker_duzelt((0, 0, 0)))                     # dönmemiş: (0, 0, 0)
print(harita.teker_duzelt((0, 0, 90)))                    # yeni: (73, -47, 90)