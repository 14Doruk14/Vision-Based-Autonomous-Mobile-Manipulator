import plan

nesneler = [("kup", (1000, 0)), ("silindir", (1000, 1000)), ("kup", (0, 1000))]
print(plan.mesafe((0, 0), (300, 400)))           # 3-4-5 üçgeni: 500
print(plan.tur_uzunlugu([0, 1, 2], nesneler))   # kare: 4 kenar x 1000 = 4000
print(plan.tur_uzunlugu([1], nesneler))         # git-gel köşegen: 2 x 1414 = 2828

nesneler = [("kup", (500, 0)), ("kup", (1000, 0)), ("kup", (1500, 0)), ("kup", (2000, 0)), ("silindir", (2500, 0))]
turlar = plan.acgozlu(nesneler)
print(turlar)
print(sum(plan.tur_uzunlugu(t, nesneler) for t in turlar))

kare = [("kup", (1000, 0)), ("kup", (0, 1000)), ("kup", (1000, 1000))]
print(plan.tur_uzunlugu([0, 1, 2], kare))     # verilen sıra
print(plan.en_iyi_sira([0, 1, 2], kare))      # en iyi sıra

cizgi = [("kup", (500, 0)), ("kup", (1000, 0)), ("kup", (1500, 0)), ("kup", (2000, 0)), ("silindir", (2500, 0))]
turlar = plan.gecerli_turlar(cizgi)
print(len(turlar))
print(turlar[frozenset([1, 4])])

print(plan.planli(cizgi))                         # (6000.0, [[0], [1, 2, 3, 4]])
turlar = plan.acgozlu(cizgi)
print(sum(plan.tur_uzunlugu(t, cizgi) for t in turlar))   # açgözlü: 9000.0