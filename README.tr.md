# Kutta 3D

![Yarı Başarılmış](https://img.shields.io/badge/Yar%C4%B1%20Ba%C5%9Far%C4%B1lm%C4%B1%C5%9F-FACC15?style=for-the-badge)

Masaüstünde gerçek zamanlı çalışan üç boyutlu bir rüzgâr tüneli. Kanadı kur, hücum açısını çevir, uç girdaplarını izle.
Cesar Gimenes'in iki boyutlu [kutta](https://github.com/crgimenes/kutta) projesinden yola çıkılarak Rust ve wgpu ile
baştan yazıldı.

[English](README.md)

![Kanadın üstünden geçerken bükülen hava ızgarası](docs/hava-izgarasi.jpg)

[![Tanıtım videosu](media/poster-v4-play.jpg)](media/kutta3d-promo-v4-small.mp4)

> **Doğrulanmış CFD değildir.** Akışın biçimini iyi gösterir, sayıları sınırlıdır. Neye ne kadar güvenebileceğin
> aşağıda ölçümlerle yazıyor. Gerçek bir uçağın hesabında kullanma.

**Projenin durumu:** 0.9 sürümüyle sonuna gelmiş bir deneme. Yeni sürüm planlanmıyor; açık kalan fikirler ve bilinen kusurlar [docs/IDEAS.md](docs/IDEAS.md) dosyasında (İngilizce). Lisansı MIT: istersen devam ettir.

## Çalıştırma

[Sürümler sayfasından](https://github.com/LegendOfOwl/kutta3d/releases) indir:

| Dosya | Kime |
|---|---|
| `...-windows-x64-setup.exe` | Windows'a kurmak isteyenlere; yönetici izni gerekmez |
| `...-windows-x64-portable.zip` | kurmadan çalıştırmak isteyenlere |
| `...-linux-x64.tar.gz` | Linux'a; aç ve `./kutta3d` ile çalıştır ya da `./install.sh` ile kur |

Windows programı imzasız olduğu için ilk açılışta uyarı gösterebilir: "Ek bilgi" ve "Yine de çalıştır".

Vulkan ya da DirectX 12 destekleyen bir ekran kartı ister. Hız karta bağlıdır; soldaki Tünel başlığından hücre sayısı düşürülürse
zayıf kartlarda da akıcı çalışır. Örnek ölçüm: RTX 4080 Laptop'ta 8 milyon hücre ve duman açıkken 63-70 fps.
Hangi kartlarda denendiği aşağıda yazıyor.

Kaynaktan çalıştırmak için [Rust](https://rustup.rs) kurup:

```powershell
cargo run --release -p kutta3d
```

## Neler yapar

- **Parametrik kanat:** NACA 4/5 haneli kesit, açıklık, sivrilme, ok açısı, burulma, dihedral, uç kanatçığı, flap ve kanatçık. "Ara kesit ekle" kanadı bölümlere ayırır (en çok yedi). Kökten uca bir tabloda her kesitin yeri, veteri, ok açısı, dihedrali, burulması ve kesiti ayrı girilir; ara kesitler görüntüde de açıklık boyunca sürüklenir. Yolcu uçağı ve planör böyle kuruldu.
- **Başlangıç ekranı:** kanat ve uçak, pervane ve helikopter, roket ya da serbest cisim. Neyi inceleyeceğini seçersin, yalnız onun ayarları gelir. Az kullanılanlar başlıkların altındadır; açtığın başlık bir sonraki sefere de açık kalır.
- **Model yükleme:** Her CAD programının yazdığı STEP (katılar, montajlar, renkler), STL, 3MF, PLY, OFF, OBJ, GLB/glTF; SVG çizimi ve `.dat` kesiti; orijinal projenin `.afoil` sahneleri. Dosyayı pencereye sürüklemek yeterli: model, değiştirilmemiş hazır sahnenin yerine geçer, yoksa öteki nesnelerin yanına konur; kanat seçiliyken bırakılan `.dat` onun kesiti olur. GLB ve OBJ modelleri malzeme renkleriyle gelir (cam, lastik, gövde); "Kendi renkleri" kapatılırsa tek renk olur. Dokular saklanmaz, yerlerine ortalama renkleri kullanılır. SolidWorks `.sldprt` gibi yalnız kendi programının okuduğu dosyalar orada STEP olarak kaydedilmelidir.
- **Hazır sahneler:** kanat, delta kanat, uç kanatçıklı kanat, yolcu uçağı, planör, otomobil, küre, silindir, rüzgârla dönen pervane, hareketli flap ve kedi.
- **Görüntü:** yüzeylerden salınıp akışla taşınan gölgeli duman (opaklığı ayarlanır), girdap buharı, yüzey boyası (bir milyon tanecik), duman çizgileri, akım çizgileri, kesit düzlemleri, yüzey basıncı, yüzey sürtünmesi ve sürtünme çizgileri (tüneldeki yağ boyası görüntüsü), kuvvet okları.
- **Hava ızgarası (H tuşu):** havaya çizilmiş kare ızgara akışla taşınır ve bükülür. Üstten geçen parça arka kenara daha erken varır: hava "iki yanda aynı anda buluşmaz". Dikey, yatay (uç girdaplarını gösterir) veya ikisi birden. Film planı örneği: [docs/film-hava-izgarasi.json](docs/film-hava-izgarasi.json).
- **Kesit düzlemleri:** hız, basınç, girdaplılık, helisellik (hava kendi yolu çevresinde ne kadar dönüyor) veya Q ölçütü (dönmenin ezilmeye baskın olduğu yer). V tuşu sırayla gezer.
- **Yağmur ve toz (P tuşu):** havaya tam uymayan yağmur, bulut damlacığı, kum veya kar. Sürüklenmeleri ve düşüşleri, girilen gerçek boyut ve hızdan hesaplanır. Yüzeyde "Birikme" nereye çarptıklarını (bulut damlacığında kanadın buzlanacağı yeri), ölçüm paneli ne kadarının çarptığını gösterir. "Bir parçacığı izle" bir parçacığın yolunu, onunla bırakılan ağırlıksız havanınkiyle birlikte çizer; hız ve basınç grafiği ölçüm panelinde çıkar.
- **Kamera ve video:** Görünüm > Kamera bölümünde sayısal konum, anahtar kareli kamera yolu ve 1080p60 video kaydı (bilgisayarda `ffmpeg` gerekir).
- **Kayıt:** akış ince ağda hesaplanır (dakikalar sürer), sonra takılmadan oynar: yavaşlatılır, ileri geri sarılır, kamera serbesttir. Kayıtta duman (kayda başlarken açıksa), duman çizgileri, yüzey basıncı ve kaldırmanın zamana göre değişimi vardır; öteki katmanlar canlı akışa aittir. Dosya olarak saklanır (`.k3rec`) ya da videoya çevrilir.
- **Renkler:** Görünüm başlığında tek seçim. Standart, kırmızı-mavi veya eşit adımlı (renk körlüğünde de ayırt edilir). Yüzeye, kesit düzlemlerine, akım çizgilerine, dumana, boyaya ve panel yüklerine birlikte uygulanır.
- **Kesit düzenleyici:** düğüm ve Bézier tutamaçları, kalemle çizim, kesiti iki parçaya ayırma. "Kesiti değiştir": flap, kalınlık, kamburluk, firar kenarı ve başka bir NACA kesitiyle karışım. Kesit `.dat` olarak kaydedilir.
- **Zaman çizelgesi:** nesnelere ve kumanda yüzeylerine anahtar kare; hareket akış sürerken hesaplanır.
- **Türbülans:** gelen havanın dalgalanması ayarlanır (varsayılan %1). 0 seçilirse akış düşük açılarda tamamen durulabilir.
- **Yüzey akışı (Tünel başlığı):** otomatik, türbülanslı veya laminer. Otomatik seçim yalnız küre, elipsoit ve silindirden oluşan sahnelerde, Re 300 000'in altında laminerdir. Sahneyle birlikte saklanır.
- **Pervane ve helikopter rotoru:** çap, pal sayısı, veter, hatve ya da burulma ve devir girilir. Pal elemanı hesabı itkiyi, gücü ve verimi verir; helikopterde kütleyi girince hıza göre güç eğrisi çıkar, pal açılarını program bulur. Akışa bu itki ve dönme bir disk olarak verilir: izin hızlandığı, daraldığı, döndüğü ve arkasındaki kanada etkisi görülür. "Rüzgârla dönen pervane" ise başka bir şeydir: palları akışın içinde dönen duvarlardır, izi ve uç girdapları simüle edilir, ama yavaş döner ve itki vermez.
- **Süpersonik, Mach 1,2-5:** kama, koni, küre, roketinin gövdesi ve kanat kesiti; hızı ya da biçimi sürüklerken şok dalgaları canlı değişir. Tünelden ayrı, sürtünmesiz bir akıştır (kesit ya da dönel cisim); kesin cevabı olan her sayının altında o cevap da yazar. Renkler şoku, Mach sayısını, basıncı, sıcaklığı ya da entropiyi gösterir; entropi, havanın şoklarda kaybettiği toplam basınç olarak yazılır.
- **Süpersonik, 3B, Mach 1,5-5:** kanatçıklarıyla bütün roket, türbülanslı akışta, rüzgâra en çok 10° açıyla. Canlı değildir: önce hesaplanır, sonra her kayıt gibi oynar; şoklar, izin dumanı ve yüzey basıncı görünür. RTX 4080 Laptop'ta taslak yaklaşık 40 saniye, ince düzeyler 2,5 ile 7 dakika sürer; süre ve dosya boyu önceden yazar, istediğin an vazgeçebilirsin. Büyük sürükleme sayısı hızlı hesabındır; kayıt buna burun ve gövdenin (yaklaşık %10 doğrulukla), taslak dışında kanatçıkların da (%10-20) basınç sürüklemesini ekler. Açılı akış yalnız görüntüdür. Şimdilik yalnız roketler; bu akışta sürtünme yok.
- **Roket, Mach 5'e kadar:** burun, gövde, kuyruk konisi ve üç ile altı arasında kanatçık; kütleyi ve ağırlık merkezini sen girersin. Kararlı mı, kaç kalibre payı var, basınç merkezi nerede, sürükleme nelerden oluşuyor: hepsi Barrowman yöntemiyle, sen sürüklerken hesaplanır. İki merkez roketin üzerinde işaretlidir. Akış, roketi motoru sönük süzülürken ve şoksuz, yavaş havada gösterir.
- **Roketin uçuşu (Analiz penceresinde):** bir motor seç ya da itki eğrisini pencereye bırak (`.eng`; [thrustcurve.org](https://www.thrustcurve.org) her motor için verir). Ne kadar yükselir, ne kadar hızlanır, rampadan kaç m/s ile çıkar, ses hızını geçerken bile kararlı kalır mı: hepsi görünür. "Şok dalgalarını göster" gövdesini en yüksek hızında süpersonik akışa koyar. Hava durgundur; rüzgâr, kademe ve paraşüt yoktur.
- **İki tasarımı karşılaştır (C tuşu):** tasarımın şimdiki hâlini B olarak dondurur, akışını düzenlemeye devam ettiğin A'nın yanında gösterir. Rüzgâr, açı, kamera ve hücre boyu ikisinde aynıdır. Farklar ölçüm panelinde durur, her satır tek bir kaynaktandır.
- **Hızlı hesap (Analiz penceresi, A tuşu):** kanat ve kesit için saniyeler içinde CL, CD, L/D, Cm, açıklık dağılımı, polarlar ve stabilite. Akış simülasyonundan ayrı, klasik yöntemlerle hesaplanır; kanatlarda sayı gerekiyorsa buna bak. "Bu eğriyi sakla" ile dört kanada kadar polar üst üste karşılaştırılır.
- **Uçuş (Analiz penceresinde):** kütleyi gir; süzülme oranını, en az çökmeyi ve en düşük hızı gör. Elektrik motoru, pil ve pervane girersen havada kalma süresi, menzil, tırmanış ve en yüksek hız da çıkar, her biri hangi hızda olduğuyla.
- **Ölçü taraması (Analiz penceresinde):** açıklık, sivrilme, burulma ya da ok açısını bir aralıkta değiştirir, gerisi aynı kalır. Süzülme oranını ve bedelini, yani aynı yükte kök momentini ve en düşük hızı gösterir; beğenilen ölçü tek tıkla kanada geçer. Büyüyen kanadın ağırlığı sayılmaz.
- **Sahne dosyası (`.k3d`):** nesnelerle birlikte açıyı, yan kaymayı, Re'yi, gerçek boyut ve hızı, kütleyi, ağırlık merkezini ve kamera yolunu saklar. Geri al hepsini kapsar.
- **Hızlı hesap kanadın üzerinde:** panel yükleri, toplam kuvvetler, açıklık boyunca kaldırma ve sürükleme, aşağı akım, türbülansa geçiş ve denge noktaları 3B görüntüde; her biri Analiz penceresinden veya Görünüm sekmesinden açılır.
- **Ölçümler:** CL, CD, moment, basınç merkezi, açıklık boyunca yük, otomatik polar taraması, CSV. Her sayının kaynağı yanında yazar: yalnız kanattan oluşan bir modelde ve tutunmuş akışta büyük CD ve L/D hızlı hesaptan, diğer her şey simülasyondan gelir.
- **Dışa aktarma:** Analiz penceresinden kanat poları, açıklık dağılımı ve kesit polarları CSV olarak; kesit polarları ayrıca XFOIL ve XFLR5'in metin biçiminde. Seçili kanat, Dosya menüsünden CSV tablosu ya da XFLR5 uçağı (XML ve `.dat` kesitleri) olarak yazılır; XFLR5'ten alınan uçak XML'i de burada açılır. Kumanda yüzeyleri bu biçime girmez. Dosyalar geri okunarak ve XFLR5'in daha önce okuduğu bir uçakla karşılaştırılarak sınandı; ara kesitli bir kanat XFLR5'in kendisinde açılıp denenmedi.

![Başlangıç ekranı: kanat, pervane, roket ya da serbest cisim; sağda kendi dosyan için yer](docs/baslangic.jpg)

![Perdövitese yaklaşan kanadın akış kaydı: altta zaman çubuğu, sağda kaldırmanın zamana göre eğrisi](docs/kayit.jpg)

![Ses hızından hızlı bir küre: önündeki şok ve kesin cevapların yanında ölçülen sayılar](docs/supersonik.jpg)

![Kürenin çevresinde bükülen hava](docs/kure.jpg)

![Kürede sürtünme çizgileri; mavi, kopmanın arkasında geri dönen akış](docs/surtunme.jpg)

![Analiz penceresinde kanat karşılaştırma](docs/analiz.jpg)

![Küçük bir elektrikli uçağın havada kalma süresi, menzili ve tırmanışı](docs/ucus.jpg)

![Kanadın açıklığı değişince ne kazanılır, ne ödenir](docs/olcu.jpg)

![Hızlı hesabın kanat üzerinde gösterimi](docs/hizli-hesap.jpg)

![Kanat önünde pervane, izin yıkadığı yer daha koyu mavi; ileri uçan helikopter](docs/rotor.jpg)

![Rüzgârla dönen pervane: akışın içinde dönen pallar ve bıraktıkları iz](docs/donen-pervane.jpg)

![Model roket: üzerinde basınç ve ağırlık merkezi, sağda kararlılık payı](docs/roket.jpg)

![Roketin uçuşu: seçilen motorla yükseklik, hız, Mach'a göre sürükleme ve kararlılık payı](docs/roket-ucus.jpg)

![Aynı roket en yüksek hızında, Mach 1,6: burunda şok, tabanın arkasında genişleme ve ikinci şok](docs/roket-sok.jpg)

![Bütün roket Mach 2'de, türbülanslı akışta: burnun ve kanatçıkların şokları, duman olarak izi, yüzeydeki basınç](docs/roket-3b.jpg)

![Üç bölümlü kanadıyla planör ve kesit tablosu](docs/planor.jpg)

![İki tasarım yan yana: aynı kanat, uç kanatçıksız ve kanatçıklı](docs/karsilastirma.jpg)

![Otomobile yağan yağmur; parlak yerler en çok damla alan yerler](docs/yagmur.jpg)

![Yüklenmiş bir uçak modeli](docs/ucak.jpg)

![40 derecede perdövites](docs/perdovites.jpg)

## Kısayollar

| Tuş | İş | Tuş | İş |
|---|---|---|---|
| Boşluk | duraklat / sürdür | W / E / R | taşı / döndür / ölçekle |
| N | tek adım (duraklatılmışken) | F | modeli çerçevele |
| . | akışı sıfırla | 1 / 3 / 7 | yan / arka / üst görünüş |
| Oklar | hücum açısı | V | kesit düzleminin alanı |
| [ ] | rüzgâr hızı | D / S / B / Q | boya / akım çizgileri / duman çizgileri / duman |
| Tab | sıradaki NACA kesiti | L | animasyonu oynat |
| A / C | analiz penceresi / iki tasarımı karşılaştır | H / P | hava ızgarası / yağmur ve toz |
| Ctrl+Z / Ctrl+Y | geri al / yinele | F1 / F11 | yardım / tam ekran |

Kayıt oynarken Boşluk duraklatır, sol ve sağ ok bir saniye atlar, . başa döner.

Fare: sol tuşla döndür, sağ tuşla kaydır, tekerlekle yaklaş.

Komut satırı: `--preset car`, `--scene dosya.k3d`, `--lang en`, `--fullscreen --hide-ui` (sergi modu), `--udp :9000`
(dışarıdan kumanda), `--shot resim.png --seconds 6` (penceresiz görüntü), `--film plan.json --out klasör` (planlı çekim). Tamamı için `kutta3d --help`.

## Sayılara ne kadar güvenilir

Programda iki ayrı hesap var: ekrandaki akışı üreten **simülasyon** ve Analiz penceresindeki **hızlı hesap**.

İkisinin Reynolds sayısı ayrıdır ve ikisi de yazılır. Simülasyondan gelen her değer **tünelin** Re'sindedir; ızgara varsayılan
kanatta yaklaşık 330 000'den fazlasını çözemez. Hızlı hesabın her değeri **gerçek uçağın** Re'sindedir: girilen ortalama veter ve
hızdan, deniz seviyesindeki havayla. Program ikisi de 100 000 olan bir model uçakla (0,15 m, 10 m/s) başlar; ayrıldıklarında
büyük sayıların yanında Re yazar ve bir tuş tüneli gerçek Re'ye, ızgara yetmezse çözebildiği en yüksek değere getirir.

### Simülasyon

Çözücü bilinen örneklerle karşılaştırıldı. Hiçbir katsayı sonucu tutturmak için ayarlanmadı.

| Durum | Beklenen | Ölçülen |
|---|---|---|
| Küre sürüklemesi, Re 100 | 1,09 | %3-5 yüksek |
| Küre sürüklemesi, Re 300 | 0,66 | %1-4 yüksek |
| Silindirin girdap frekansı (Strouhal), Re 200 | 0,197 | 0,198 |
| Dikdörtgen kanat, CL eğimi (radyan başına), veterde 24 / 32 / 44 hücre | 4,53 | 4,02 / 4,08 / 4,49 |
| Aynı kanat, indüklenen dışındaki sürükleme, 24 / 32 / 44 hücre | 0,013-0,019 | 0,043 / 0,038 / 0,035 |
| NACA 2412 sıfır kaldırma açısı | -2,07° | -1,96° |
| Küp sürüklemesi, Re 1e5 | 1,05 | 0,89 |
| Levhada yüzey sürtünmesi, 1000 Cf, Re_x 6e5, türbülanslı (Schultz-Grunow), 48 / 96 hücre | 3,98 | 3,92 / 4,12 |
| Aynısı, Re_x 600, laminer ve çözünürlük yeterli (Blasius), 48 / 96 hücre | 27,1 | 28,1 / 29,7 |
| Aynısı, Re_x 6e4, laminer seçenekle, 48 / 96 hücre | 2,71 | 0,73 / -0,07 |
| Küre sürüklemesi, Re 1e5, laminer sınır tabaka, çapta 24 / 32 hücre, ızgarada altı konumun ortalaması | 0,47 | 0,44 / 0,48 |
| Küre sürüklemesi, Re 1e6, türbülanslı sınır tabaka, 24 / 32 hücre | 0,15 | 0,10 / 0,08 |
| Pervane diskinin arkasında hız / rüzgâr, itki diskteki dinamik basıncın 0,2 / 1 / 3 katıyken (momentum kuramı) | 1,10 / 1,41 / 2,00 | 1,09 / 1,40 / 1,99 |

Yağmur ve toz: cisme doğru gelen parçacıkların çarpan payı. K, yarıçapa göre Stokes sayısı. Başvuru, aynı sürükleme yasasıyla tam potansiyel akışta
işlemcide ayrıca hesaplandı, giriş tüneldeki kadar yakın; yanında Langmuir ve Blodgett'in (1946) eğrilerine yaygın kullanılan uyarlama var. Ölçülen,
simülasyonun akışında, Re 1e5'te, silindirde çapta 26, kürede 32 hücreyle:

| K | 0,35 | 0,6 | 1 | 2 | 5 | 20 |
|---|---|---|---|---|---|---|
| Silindir, başvuru | 0,103 | 0,243 | 0,395 | 0,595 | 0,796 | 0,941 |
| Silindir, Langmuir-Blodgett | 0,093 | 0,216 | 0,380 | 0,560 | 0,761 | 0,927 |
| Silindir, ölçülen | 0,097 | 0,240 | 0,397 | 0,601 | 0,800 | 0,942 |
| Küre, başvuru | 0,144 | 0,298 | 0,458 | 0,655 | 0,834 | 0,954 |
| Küre, Langmuir-Blodgett | 0,170 | 0,298 | 0,444 | 0,640 | 0,826 | 0,952 |
| Küre, ölçülen | 0,125 | 0,280 | 0,443 | 0,644 | 0,829 | 0,953 |

- **Yağmur ve toz:** 1 mm'lik damla durgun havada 3,82 m/s ile düşer (doğada ölçülen 4,03). Neredeyse hiçbir şeyin çarpmadığı K = 0,2 civarında sonuç
  güvenilmez (silindirde 0,014 yerine 0,026). İnce burunlar daha kabadır: varsayılan kanat 4°'de, veterde 20 ile 47 hücre arasında bulut damlacıklarının
  %20-22'sini tutar; karşılaştıracak deney yok. Parçacıklar nokta sayılır, sıçramaz ve donmaz, buz kanadın biçimini değiştirmez.
- **Kaldırma:** veter boyunca 32 hücreden sonra kullanılabilir bir tahmin. Tablodaki eğimler, duvarları kaldırmayı
  yaklaşık %9 artırması gereken dar bir tünelde ölçüldü; serbest havada %9 (44 hücre) ile %19 (24 hücre) arası düşük kalır. Tek bir açıdaki değer ±0,06 oynayabilir.
- **Simülasyonun sürüklemesi ve L/D'si:** değer olarak kullanılmaz; kanatta bu yüzden hızlı hesabınki öne çıkar. Kanatta yaklaşık iki kat yüksek çıkar; fazlalık
  hücum kenarında doğar ve hücreler küçüldükçe azalır. Kanadın hücrelerin arasında nereye denk geldiği bile değeri iki
  kattan fazla değiştirebilir: aynı kanatta 3,5°'de 0,061, 4,5°'de 0,034 okundu. "Polar tara" bu yüzden modeli her açıda bir hücre içinde
  gezdirip tam dönem ortalar (aynı açılarda 0,037 ve 0,041); açı başına yaklaşık 14 saniye sürer. Program kanatlarda büyük sürükleme sayısını hızlı hesaptan gösterir. Laminer kürenin değeri tutsa da
  bunda birbirini götüren iki hatanın payı var: basınç payı düşük, sürtünme payı yüksek.
- **Perdövites:** yalnızca fikir verir. 40°'de kaldırma 20 veter geçişi boyunca düşmeyi sürdürür; "Ölçüm dengede" yazısı bunu bekler.
  Kendiliğinden dalgalanan akışta onun yerine ortalama ve oynama payı yazar.
- **Karmaşık modeller:** yolcu uçağının veterine 8 milyon hücrede yalnızca 16 hücre düşer. Veterde 32 hücrenin (kanat dışı cisimlerde boyda 24)
  altında program simülasyonun CD ve L/D'sini göstermez, nedenini yazar.
- **Roket:** kanatçıklar hücrelerden incedir, bu yüzden akışta en az 1,5 hücre kalın sayılır (görüntüde gerçek kalınlıktadır). 5 ve 8 milyon hücrede gövde
  çapına 10 ve 12 hücre düşer; hazır rokette normal kuvvet hızlı hesaptan 4°'de dörtte bire kadar, 8°'de %11'e kadar büyük, basınç merkezi 0,2-0,7 kalibre daha önde çıktı.
  Gelen havanın türbülansı kuvveti 0,2'ye kadar oynatır. Simülasyonun sürüklemesi 3-5 kat yüksektir (kanatçıksız gövdede 0,27 yerine 0,43), panel onu yazmaz.
- **Pervane ve rotor:** pallar çizilir, simüle edilmez. Akış, hesaplanan itki ve dönmeyi diske yayılmış olarak alır; tek tek pallar ve uç girdapları
  içinde yoktur (duman sarmalları çizilen pal uçlarından çıkar). Bir cismin rotora gelen havada yaptığı değişiklik pallara geri verilmez. Programda
  iz hızı, ekrandaki itkiye karşılık gelen hızın %2'si içinde çıktı. Rotorun yarıçapı en az 6, iyisi 12 hücre olmalı. Askıda tünelde indüklenen
  hızın onda biri kadar hafif bir rüzgâr kalır, çünkü çözücü bunu ister; renkler ve katsayılar o zaman rotorun ürettiği akımın hızına göredir.
  Rüzgârı neredeyse durduran bir rotorun freninin yalnız bir kısmı akışa verilir.
- **Yüzey sürtünmesi:** simülasyonunki duvar yasasından gelir ve ilk hücrenin yüzeyden yüksekliğine bağlıdır: tek konumda %30 sapabilir, dört
  konumun ortalaması %10 içinde kalır. Laminer seçenek yalnız yuvarlak cisimler içindir; düz levhada sınır tabaka yanlışlıkla ayrılır. Kanatlarda hızlı hesabın sürtünmesi daha doğrudur.
- **Yuvarlak cisimler:** tablodaki küre değerleri geniş bir tünelde ölçüldü. Programda duvarlar yakındır ve değeri büyütür. Çevre payı bu yüzden
  kanatsız sahnelerde kendiliğinden 2'dir: laminer kürede Re 1e5'te 0,62-0,68 okunur (pay 1 iken 0,74), hazır silindirde 1,07-1,14
  (pay 1 iken 1,45). Hücre sayısı ve hız aynı kalır, boya düşen hücre azalır (kürede 65 yerine 37). Türbülanslı seçenekte kürenin arkasındaki iz dar ve sakindir.

Tabloyu kendin üretmek için: `cargo run --release -p k3d-sim --example validate` (tamamı birkaç dakika sürer).
Tek bir örnek için sonuna adını ekle: `-- cylinder`, `-- wing32`, `-- sphere`. Yağmur ve toz tablosu: `cargo run --release -p k3d-render --example catch`.

### Hızlı hesap

Kesitler panel yöntemi ve sınır tabaka denklemleriyle, kanatlar kaldırma çizgisi ve girdap ağıyla çözülür. Sonuçlar aynı
işi yapan XFLR5 6.61 ile karşılaştırıldı. Bu, deneyle değil başka bir programla karşılaştırmadır.

| Karşılaştırma | Fark |
|---|---|
| Kesit, -4° ile 10° arası, Re 1e5-3e6 (962 nokta) | CL 0,004, CD %2,0 (rms) |
| Kesit, -8° ile 18° arası (1673 nokta) | CL 0,019, CD %5,0 (rms) |
| Kaldırma çizgisi, altı kanat | CL en çok 0,0035, CD en çok 0,00025 |
| Girdap ağı, dikdörtgen NACA 2412 kanat, 5° | CL 0,526 / 0,524, CD 0,0219 / 0,0214 |
| Aynı kanat, 14°'ye kadar | CL en çok 0,011, CD en çok 0,0046 |

Kesitlerin rüzgâr tüneli ölçümleriyle karşılaştırması; sürükleme aynı kaldırmada, her ölçüm eğrisinden yaklaşık on iki nokta:

| Durum | Kaldırma eğimi | Sürükleme |
|---|---|---|
| NACA 0012, Re 6e6, sınır tabaka zorla türbülanslı (Ladson, NASA TM 4074), -4° ile 14° arası | %7 yüksek | %4 (rms) |
| E387 ve SD2030, Re 2e5-5e5 (UIUC), beş eğri | %1-7 yüksek | %7-11 (rms), neredeyse hep düşük, en kötüsü %29 |
| E387, Re 1e5 (UIUC) | %9 yüksek | %25 (rms), ortalama %20 düşük, en kötüsü %40 |

Yani hesaplanan sürükleme iyimserdir; kanat küçüldükçe ve yavaşladıkça daha da iyimser olur. Kanadın tamamı ölçümle karşılaştırılmadı.

Pervane ve rotor: momentum kuramıyla pal elemanları, ileri uçuşta Glauert ve Drees. Ölçümlerle karşılaştırma:

| Durum | İtki | Güç veya tork |
|---|---|---|
| NACA Report 640 pervanesi, 10 ft, buradaki birkaç sayıyla girildi, ilerleme oranı 0,2-0,6 | %12 yüksek ile %2 düşük arası | %4 yüksek ile %9 düşük arası |
| Askı, ince uzun pal (NACA TN 626, veter/yarıçap 0,07) | %15-26 yüksek | %1-20 yüksek |
| Askı, NACA TN 2474, doluluk 0,05 | %9 içinde | |
| Askı, kısa ve geniş pal (Caradonna ve Tung, veter/yarıçap 1/6) | %30-44 yüksek | |
| H-34 rotoru, hızlı ileri uçuş (NASA TN D-4632), ölçülen itkide | pal açısı 0,5° içinde (rms) | |

Yani itkiyi ileri uçuşta yaklaşık %10 doğru, dururken %15-25, kısa ve geniş palda daha da fazla say; veter yarıçapın 1/8'ini geçince program bunu yazar. Eğrinin ucunda, itki biterken fark büyür.
Zayıf yerler: girdap halkası, geri giden palda kopma (uyarı geç gelir), Re 50 000'in altındaki pallar. Helikopterin sürükleme alanı, kuyruk rotoru payı
ve motor gücü değiştirilebilen varsayımlardır. Zemin etkisi bu sayılarda yoktur.

Roket: ince gövde ve ince kanatçık kuramı (Barrowman 1966, 1967), eğik gövdenin kaldırması Allen ve Jorgensen'den. Tünelde ölçülmüş Arcas roketiyle
karşılaştırma ([NASA TN D-4013](https://ntrs.nasa.gov/citations/19670020050)); kısa model 18,2, uzun model 23,8 çap boyunda:

| Durum | Ölçülen | Burada |
|---|---|---|
| Basınç merkezi, 2° içinde, boyun yüzdesi, Mach 0,6, kısa / uzun | 74,7 / 76,7 | 76,8 / 77,4 (0,4 / 0,2 kalibre fazla geride) |
| Aynısı, Mach 0,8 | 71,0 / 75,6 | 77,4 / 78,1 (1,2 / 0,6 kalibre fazla geride) |
| Normal kuvvet, 4°, Mach 0,6, kısa / uzun | 0,92 / 0,87 | 0,78 / 0,82 |
| Aynısı, 8° | 2,20 / 2,20 | 1,75 / 1,92 |
| Kanatçıksız gövde, 8°, kısa / uzun | 0,48 / 0,53 | 0,49 / 0,65 |
| 0°'de tabansız sürükleme, Mach 0,6, kısa / uzun | 0,298 / 0,347 | 0,250 / 0,301 |
| Aynısı, Mach 0,8 | 0,332 / 0,372 | 0,244 / 0,295 |
| Aynısı, Mach 1,0 | 0,688 / 0,725 | 0,613 / 0,661 |
| Aynısı, Mach 1,2 | 0,595 / 0,622 | 0,577 / 0,624 |
| Aynısı, Mach 1,5-4,6 ([TN D-4014](https://ntrs.nasa.gov/citations/19670020031)) | 0,491-0,181 / 0,451-0,210 | %5 az ile %8 fazla arası |
| Basınç merkezi, Mach 1,2-4,6 | | 0,3-2 kalibre fazla önde (güvenli taraf) |

Ölçülen değerler basılı eğrilerden okundu. Yani marjda pay bırak, Mach 0,8'e yaklaştıkça daha çok. Mach 0,6'da, 4° ile 8°'de gerçek merkez
hesaplanandan 0,5-1,7 kalibre daha gerideydi; bu güvenli taraftır. Mach 0,8'e yakın bu yalnız 8°'de geçerlidir. Mach 0,6'nın üstünde hüküm 0,8 kalibreye kadar
daha çok pay ister; bu tek bir roketin ölçümüne dayanan bir önlemdir. Fırlatma için ağırlık merkezini dolu motorla gir: daha geridedir. Taban sürüklemesi karşılaştırılamadı, çünkü tünelde model oradan tutuluyordu. Yüzey boyalı ve baştan sona türbülanslı
sayılır; küçük ve pürüzsüz bir roketin sürüklemesi daha azdır. Arcas'ın keskin kanatçıkları küçük ayaklara oturur, hesap bunları bilmez. Mach 5'in ve 10°'nin üstünde program sayı göstermez. "Bir kalibre yeter, ikiden çoğu
fazladır" bir kuram değil, yaygın bir kuraldır.

Koni burunlu, dört kare kanatçıklı Basic Finner bir salonda serbest uçuşta ölçüldü ([DREV TM-9703](https://archive.org/details/DTIC_ADA636861)); burada taban da sayılır:

| Mach | 1,08 | 1,29 | 1,83 | 2,38 | 2,72 | 3,15 | 3,73 | 4,30 |
|---|---|---|---|---|---|---|---|---|
| Sürükleme katsayısı, ölçülen | 0,863 | 0,731 | 0,585 | 0,484 | 0,435 | 0,373 | 0,309 | 0,271 |
| Burada | 0,847 | 0,737 | 0,549 | 0,422 | 0,374 | 0,328 | 0,272 | 0,231 |
| Basınç merkezi, uçtan çap olarak, ölçülen / burada | 8,35 / 8,26 | 8,29 / 8,19 | 7,87 / 7,66 | 7,30 / 7,25 | 7,19 / 7,03 | 6,93 / 6,80 | 6,65 / 6,53 | 6,51 / 6,32 |

Ses hızının üstünde burnun ve kuyruk konisinin sürüklemesi, canlı süpersonik akışın doldurduğu tablolardan gelir; o akış konilerin kesin sürüklemesini %2 içinde verir. Sürtünme, kanatçık
ve taban Barrowman'ın tezinden, kanatçığın kaldırması doğrusal kuramdan, burnun arkasındaki borununki ölçümlere (NACA Rapor 1328) uydurulmuş bir eğridendir. Kanatçıklara göre Mach 0,8-0,9'dan 1,05'e kadar iki
yöntem, kanatçıklı gövdelerin serbest uçuşlarının ([NASA TR R-100](https://ntrs.nasa.gov/citations/19630004995)) gösterdiği gibi birleştirilir; sürükleme en çok orada belirsizdir. O gövdelerin
36'sına göre Mach 0,8-1,2'de ortalama %10-20 fazla, tek tek bakınca Mach 0,9'da iki katına kadar fazla çıkar (28'i birleştirmenin biçimini seçmekte kullanıldı; ayrı tutulan
8'inde ortalama karesel fark Mach 0,9'da %39, 0,95'te %24, 1,0'da %18); Arcas'ta %23 az ile %26 fazla arasındadır.

Uçuşun kendisi, radarın 113 km'ye kadar izlediği Super Loki roketiyle sınandı ([rapor](https://ntrs.nasa.gov/citations/19680026183)): raporun sürüklemesiyle program 113,6 km buluyor, raporda 113,4 yazıyor;
programın kendi sürüklemesi ve resimden okunan biçimle 118,6 km. Bugünün motoruyla uçan küçük bir roketle karşılaştırılmadı. Gerçek uçuş genellikle hesaplanandan alçak kalır: rüzgâr roketi
çevirir, ray ayakları ve boya da biraz götürür.

- **Daha çok hücre ya da kayıt** görüntüyü düzeltir, her sayıyı değil: 8, 20 ve 30 milyon hücreyle hazır küre 0,61 / 0,65 / 0,69 (deney 0,47), küp
  1,02 / 0,94 / 0,98 (1,05) verdi, her biri tek koşu. Panel bunu böyle bir sürüklemenin yanında yazar.
- **En zayıf yeri:** kesitte düşük Reynolds sayısında (1e5-2e5) derin perdövites.
- **Kaldırma çizgisi karşılaştırması:** XFLR5'in kendi kesit polarları kullanılarak yapıldı, yalnızca kanat yöntemini sınar.
- **Ok açılı kanat:** Cm yaklaşık %5 farklı, nedeni bulunamadı. Girdap ağı ok açılı kanatta karşılaştırılmadı.
- **Gövde sürüklemesi:** yüzey sürtünmesi, kalınlık payı (Hoerner) ve eğik gövdeyi enine geçen akış. NACA'nın tünel ölçümlerine göre boyu çapının 5 katı olan sivri ve küt iki
  gövdede (TN 614) Re 5-26 milyonda %9 az ile %1 fazla arasında; Re 1,35 ve 2,85 milyonda %3-27 fazla, çünkü akış orada kısmen laminerdi. Yuvarlak gövdede (TR 540) 0-12°'de %7 az ile
  %2 fazla, 16°'de %13 fazla. Kanat ile gövde birbirinin bir kısmını örttüğü için ölçülen ek sürükleme %7-24 daha azdı; program tamamını ekler. Kapı aralığı, anten ve iniş takımı yok.
  Hazır planörün en iyi L/D'si gövdesiyle 42, gövdesiz 50 çıkıyor. Yüklenen model ya da kutu gibi cisimler sayılmaz, program bunu yazar.
- **Süpersonik:** kare hücrelerde sonlu hacimle Euler denklemleri (MUSCL, HLLC ve HLL akıları). Kesin cevaplarla (NACA 1135, Taylor-Maccoll) karşılaştırıldı: Mach 1,5-5'te 5-20° yarım açılı kama ve konide
  şok açısı 0,3°, yüzey basınç katsayısı %0,3 içinde; kürenin burnundaki basınç %1 içinde, şokun uzaklığı Billig'in formülüne göre %1 yakın ile %10 uzak arasında; çift kama kesitte dalga sürüklemesi %2, kaldırma %7 içinde.
  Sürtünme olmadığı için sınır tabaka, gerçek iz ve taban sürüklemesi yoktur; roketin yalnız burun ve kuyruk sürüklemesi buradan okunur, toplamı yanında hızlı hesaptan yazar.
  Entropi dört kama şokunun arkasında kesin değerin %0,8, kürenin önündeki şokun arkasında %1,6 yakınındadır. Resimdeki her soluk çizgi dalga değildir: Mach 2'de şokun üst ya da alt kenardan çıktığı
  yerden geri düşen çizgiyi, sivri uçtaki ikinci çizgiyi ve koninin ince çizgilerini hesap üretir.
- **Uçuş başarımı:** her hız için ağırlığı taşıyan açı ve o hızın Reynolds sayısı; pervane ideal disk (momentum kuramı) ve senin girdiğin verim. Durgun hava, deniz seviyesi; dengeleme sürüklemesi, iniş takımı ve
  kalkış yok, bu yüzden üst sınır say. Hesap, parabol polarının kapalı formülleriyle sınandı; gerçek bir uçuşla karşılaştırılmadı. 15 m ve 350 kg'lık hazır planör 100 km/sa hızda 42'ye 1 süzülüyor, en az 0,61 m/s
  çöküyor. En yüksek hız, pervanenin hatvesi yetiyorsa geçerlidir.
- **Gövdenin dengeye etkisi:** ince cisim kuramı (Munk), her kesitte kanadın orada bıraktığı akışla. Gövde hem yunuslamada hem sapmada kararlılığı azaltır. TR 540'ta yuvarlak gövde nötr noktayı, kanadın
  yerine göre veterin %3,0 / 4,4 / 5,7'si kadar öne çekti; burada %3,4 / 4,6 / 5,9. Kanat gövdenin burnuna yakınken ölçülen %1,5 ve 0,2, burada %3,3 ve 2,5: hesap güvenli tarafta kalır.
  Hazır planör marjından veterin %4'ünü, yolcu uçağı %12'sini gövdesine verir. Gövdenin kendi küçük kaldırması sayılır (hazır planörde bütünün %0,1'i, yolcu uçağında %0,8'i), kanadın kaldırmasına etkisi sayılmaz.
- **Karşılaştırılmayanlar:** kuyruklu uçak ve stabilite değerleri.

Kendin üretmek için `cargo run --release -p k3d-aero --example foil_compare` (kanatlar için `wing_compare`, rotorlar için `rotor_compare`). XFLR5 verisi `validation/xflr5` klasöründedir.

## Nasıl çalışır

| Klasör | İş |
|---|---|
| `crates/geom` | kesitler, kanat örme, model yükleme, işaretli mesafe alanı, sahne dosyaları |
| `crates/sim` | GPU'da D3Q19 Lattice-Boltzmann çözücü: özyinelemeli düzenlileştirme, LES, duvar modeli, ara değerli duvarlar |
| `crates/aero` | hızlı hesap: kesit çözücüsü, kaldırma çizgisi, girdap ağı, stabilite, pervane ve rotor, roket, şok kuramı |
| `crates/gas` | GPU'da ses hızının üstünde sürtünmesiz akış |
| `crates/render` | ekran dışı 3B görüntüleme |
| `crates/core` | programın penceresiz kısmı: motor, hesap raporları, dosyalar, geri alma, film |
| `crates/app` | pencere, düzenleyici, zaman çizelgesi |

Ayrıntılar [DESIGN.md](DESIGN.md) dosyasında. Testler: `cargo test --release` (bir kısmı ekran kartı ister).

## Denenmeyenler

AMD ekran kartları, Intel Arc ve macOS denenmedi. Windows 11'de NVIDIA RTX 4080 Laptop (Vulkan ve DirectX 12) ve Intel UHD
(yalnız Vulkan) denendi. Intel'de DirectX 12 yanlış sonuç verdiği için kapalıdır. Ekran kartı yoksa hesap işlemcide yapılır ve
çok yavaştır (yaklaşık 2 fps). Linux sürümü GitHub Actions'ta yazılımsal çizimle derlenip deneniyor, gerçek bir Linux
masaüstünde henüz denenmedi. Sorun bildirirken `kutta3d --list-gpus` çıktısını ekle.

Program ilk açılışta kartı ölçüp uygun çözünürlüğü seçer; soldaki Tünel başlığından değiştirilebilir.

## Lisans

[MIT](LICENSE). Orijinal kutta da MIT lisanslıdır (Copyright (c) 2026 Cesar Gimenes); metni [LICENSE-kutta](LICENSE-kutta)
dosyasındadır. Resimlerdeki uçak NASA Common Research Model'dir (dikey kuyruk eklendi), otomobil
[DrivAerML](https://huggingface.co/datasets/neashton/drivaerml) (Ashton ve ark., CC BY-SA 4.0, sadeleştirildi). İkisi de bu
depoda değildir. `validation/xflr5` içindeki sayılar XFLR5 6.61 ile üretildi; XFLR5'ten kod alınmadı.
`crates/aero/examples/rotor_data` içindeki rotor ölçümleri NACA ve NASA raporlarındandır, kaynakları orada yazar.
