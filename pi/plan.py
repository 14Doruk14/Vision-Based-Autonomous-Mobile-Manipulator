"""Robot Kol V3 adım 4g (B6): toplama planı - hangi nesne hangi turda, hangi sırayla.
Nesne listesi: [(sinif, (x, y)), ...]  sinif 'kup' ya da 'silindir', x, y oda mm.
Tur: nesne numaralarının sırası, örneğin [3, 0, 7] -> depodan 3'e, 0'a, 7'ye, sonra depoya."""
import itertools
import math

DEPO = (0.0, 0.0)                              # yanaşma noktası: ArUco'nun önü, bırakma alanları burada
KAPASITE = {"kup": 3, "silindir": 3}           # sepetteki yuva sayısı (B3)


def mesafe(a, b):
    """İki nokta arası düz çizgi uzaklığı (mm)."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def tur_uzunlugu(tur, nesneler):
    """Depodan çık, turdaki nesneleri sırayla gez, depoya dön: toplam yol (mm)."""
    noktalar = [DEPO] + [nesneler[i][1] for i in tur] + [DEPO]
    return sum(mesafe(a, b) for a, b in zip(noktalar, noktalar[1:]))

def acgozlu(nesneler, kapasite=KAPASITE):
    """Hep en yakın alınabilir nesneye git; sepet dolunca (ya da alınacak kalmayınca) depoya dön.
    Döndürür: turların listesi, örneğin [[2, 0, 5], [1, 3, 4]]"""
    kalan = set(range(len(nesneler)))                 # henüz alınmamış nesnelerin numaraları
    turlar = []
    while kalan:
        yer = DEPO
        dolu = {sinif: 0 for sinif in kapasite}       # bu turda sepete konan, sınıf sınıf
        tur = []
        while True:
            alinabilir = [i for i in kalan if dolu[nesneler[i][0]] < kapasite[nesneler[i][0]]]
            if not alinabilir:                        # sepet dolu ya da kalanların yuvası yok
                break
            i = min(alinabilir, key=lambda j: mesafe(yer, nesneler[j][1]))
            tur.append(i)
            kalan.remove(i)
            dolu[nesneler[i][0]] += 1
            yer = nesneler[i][1]
        turlar.append(tur)
    return turlar


def en_iyi_sira(tur, nesneler):
    """Turdaki nesnelerin bütün sıralarını dene, en kısasını seç.
    Döndürür: (uzunluk, sıra), örneğin (4000.0, [0, 2, 1])"""
    en_iyi = None
    for sira in itertools.permutations(tur):
        uzunluk = tur_uzunlugu(sira, nesneler)
        if en_iyi is None or uzunluk < en_iyi[0]:
            en_iyi = (uzunluk, list(sira))
    return en_iyi


def gecerli_turlar(nesneler, kapasite=KAPASITE):
    """Sepete sığan HER nesne grubu için en kısa turu bul.
    Döndürür: {frozenset(grup): (uzunluk, sıra)}"""
    turlar = {}
    for boy in range(1, sum(kapasite.values()) + 1):           # 1'li, 2'li, ..., 6'lı gruplar
        for grup in itertools.combinations(range(len(nesneler)), boy):
            sayi = {sinif: 0 for sinif in kapasite}
            for i in grup:
                sayi[nesneler[i][0]] += 1
            if all(sayi[s] <= kapasite[s] for s in kapasite):  # sepete sığıyor mu?
                turlar[frozenset(grup)] = en_iyi_sira(grup, nesneler)
    return turlar

def planli(nesneler, kapasite=KAPASITE):
    """Toplam yolu en kısa olan tur bölüşümünü bul.
    Döndürür: (toplam uzunluk, turlar), örneğin (6000.0, [[0], [1, 2, 3, 4]])"""
    turlar = gecerli_turlar(nesneler, kapasite)
    hafiza = {}                                   # kalan küme -> (en kısa yol, turlar)

    def coz(kalan):
        if not kalan:                             # alınacak bir şey kalmadı
            return (0.0, [])
        if kalan in hafiza:                       # bu kümeyi daha önce çözdük
            return hafiza[kalan]
        ilk = min(kalan)                          # en küçük numaralı nesne
        en_iyi = None
        for grup, (uzunluk, sira) in turlar.items():
            if ilk in grup and grup <= kalan:     # ilk nesneyi alan, kalandan seçilmiş tur
                geri_yol, geri_turlar = coz(kalan - grup)
                if en_iyi is None or uzunluk + geri_yol < en_iyi[0]:
                    en_iyi = (uzunluk + geri_yol, [sira] + geri_turlar)
        hafiza[kalan] = en_iyi
        return en_iyi

    return coz(frozenset(range(len(nesneler))))
