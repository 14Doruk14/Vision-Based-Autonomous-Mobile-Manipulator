import harita

gorusler = [(699, -600), (599, -1098), (701, -598), (1299, -200), (1298, -201), (700, -602)]
nesneler = []
for xy in gorusler:
    harita.haritaya_ekle(nesneler, xy)
for n in nesneler:
    print(n["xy"].round(1), n["sayi"], "kez")
