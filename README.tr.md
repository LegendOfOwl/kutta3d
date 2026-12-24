# Kutta 3D

Masaüstünde gerçek zamanlı çalışan üç boyutlu bir rüzgâr tüneli. Kanadı kur, hücum açısını çevir, uç girdaplarını izle.
Cesar Gimenes'in iki boyutlu [kutta](https://github.com/crgimenes/kutta) projesinden yola çıkılarak Rust ve wgpu ile
baştan yazıldı.

[English](README.md)

![Kanadın üstünden geçerken bükülen hava ızgarası](docs/hava-izgarasi.jpg)

[![Tanıtım videosu](media/poster-v4-play.jpg)](media/kutta3d-promo-v4-small.mp4)

> **Doğrulanmış CFD değildir.** Akışın biçimini iyi gösterir, sayıları sınırlıdır. Neye ne kadar güvenebileceğin
> aşağıda ölçümlerle yazıyor. Gerçek bir uçağın hesabında kullanma.

## Çalıştırma

[Sürümler sayfasından](https://github.com/LegendOfOwl/kutta3d/releases) indir:

| Dosya | Kime |
|---|---|
| `...-windows-x64-setup.exe` | Windows'a kurmak isteyenlere; yönetici izni gerekmez |
| `...-windows-x64-portable.zip` | kurmadan çalıştırmak isteyenlere |
| `...-linux-x64.tar.gz` | Linux'a; aç ve `./kutta3d` ile çalıştır ya da `./install.sh` ile kur |

Windows programı imzasız olduğu için ilk açılışta uyarı gösterebilir: "Ek bilgi" ve "Yine de çalıştır".

Vulkan ya da DirectX 12 destekleyen bir ekran kartı ister. Hız karta bağlıdır; Tünel sekmesinden hücre sayısı düşürülürse
zayıf kartlarda da akıcı çalışır. Örnek ölçüm: RTX 4080 Laptop'ta 8 milyon hücre ve duman açıkken 63-70 fps.
Hangi kartlarda denendiği aşağıda yazıyor.

Kaynaktan çalıştırmak için [Rust](https://rustup.rs) kurup:

```powershell
cargo run --release -p kutta3d
```

## Neler yapar

- **Parametrik kanat:** NACA 4/5 haneli kesit, açıklık, sivrilme, ok açısı, burulma, dihedral, uç kanatçığı, flap ve kanatçık. Her kanat tek bir trapezdir (kök ve uç); açıklık boyunca birkaç parçadan oluşan kanat kurulamaz.
- **Model yükleme:** STL, OBJ, GLB/glTF; SVG çizimi ve `.dat` kesiti; orijinal projenin `.afoil` sahneleri. Dosyayı pencereye sürüklemek yeterli: model, değiştirilmemiş hazır sahnenin yerine geçer, yoksa öteki nesnelerin yanına konur; kanat seçiliyken bırakılan `.dat` onun kesiti olur. GLB ve OBJ modelleri malzeme renkleriyle gelir (cam, lastik, gövde); "Kendi renkleri" kapatılırsa tek renk olur. Dokular saklanmaz, yerlerine ortalama renkleri kullanılır.
- **Hazır sahneler:** kanat, delta kanat, uç kanatçıklı kanat, yolcu uçağı, otomobil, küre, silindir, rüzgârla dönen pervane, hareketli flap ve kedi.
- **Görüntü:** yüzeylerden salınıp akışla taşınan gölgeli duman (opaklığı ayarlanır), girdap buharı, yüzey boyası (bir milyon tanecik), duman çizgileri, akım çizgileri, kesit düzlemleri, yüzey basıncı, yüzey sürtünmesi ve sürtünme çizgileri (tüneldeki yağ boyası görüntüsü), kuvvet okları.
- **Hava ızgarası (H tuşu):** havaya çizilmiş kare ızgara akışla taşınır ve bükülür. Üstten geçen parça arka kenara daha erken varır: hava "iki yanda aynı anda buluşmaz". Dikey, yatay (uç girdaplarını gösterir) veya ikisi birden. Film planı örneği: [docs/film-hava-izgarasi.json](docs/film-hava-izgarasi.json).
- **Kamera ve video:** Görünüm > Kamera bölümünde sayısal konum, anahtar kareli kamera yolu ve 1080p60 video kaydı (bilgisayarda `ffmpeg` gerekir).
- **Renkler:** Görünüm sekmesinde tek seçim. Standart, kırmızı-mavi veya eşit adımlı (renk körlüğünde de ayırt edilir). Yüzeye, kesit düzlemlerine, akım çizgilerine, dumana, boyaya ve panel yüklerine birlikte uygulanır.
- **Kesit düzenleyici:** düğüm ve Bézier tutamaçları, kalemle çizim, kesiti iki parçaya ayırma. "Kesiti değiştir": flap, kalınlık, kamburluk, firar kenarı ve başka bir NACA kesitiyle karışım. Kesit `.dat` olarak kaydedilir.
- **Zaman çizelgesi:** nesnelere ve kumanda yüzeylerine anahtar kare; hareket akış sürerken hesaplanır.
- **Türbülans:** gelen havanın dalgalanması ayarlanır (varsayılan %1). 0 seçilirse akış düşük açılarda tamamen durulabilir.
- **Yüzey akışı (Tünel sekmesi):** otomatik, türbülanslı veya laminer. Otomatik seçim yalnız küre, elipsoit ve silindirden oluşan sahnelerde, Re 300 000'in altında laminerdir. Sahneyle birlikte saklanır.
- **Hızlı hesap (Analiz penceresi, A tuşu):** kanat ve kesit için saniyeler içinde CL, CD, L/D, Cm, açıklık dağılımı, polarlar ve stabilite. Akış simülasyonundan ayrı, klasik yöntemlerle hesaplanır; kanatlarda sayı gerekiyorsa buna bak. "Bu eğriyi sakla" ile dört kanada kadar polar üst üste karşılaştırılır.
- **Sahne dosyası (`.k3d`):** nesnelerle birlikte açıyı, yan kaymayı, Re'yi, gerçek boyut ve hızı, kütleyi, ağırlık merkezini ve kamera yolunu saklar. Geri al hepsini kapsar.
- **Hızlı hesap kanadın üzerinde:** panel yükleri, toplam kuvvetler, açıklık boyunca kaldırma ve sürükleme, aşağı akım, türbülansa geçiş ve denge noktaları 3B görüntüde; her biri Analiz penceresinden veya Görünüm sekmesinden açılır.
- **Ölçümler:** CL, CD, moment, basınç merkezi, açıklık boyunca yük, otomatik polar taraması, CSV. Her sayının kaynağı yanında yazar: yalnız kanattan oluşan bir modelde ve tutunmuş akışta büyük CD ve L/D hızlı hesaptan, diğer her şey simülasyondan gelir.
- **Dışa aktarma:** Analiz penceresinden kanat poları, açıklık dağılımı ve kesit polarları CSV olarak; kesit polarları ayrıca XFOIL ve XFLR5'in metin biçiminde.

![Kürenin çevresinde bükülen hava](docs/kure.jpg)

![Kürede sürtünme çizgileri; mavi, kopmanın arkasında geri dönen akış](docs/surtunme.jpg)

![Analiz penceresinde kanat karşılaştırma](docs/analiz.jpg)

![Hızlı hesabın kanat üzerinde gösterimi](docs/hizli-hesap.jpg)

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
| A | analiz penceresi | H | hava ızgarası |
| Ctrl+Z / Ctrl+Y | geri al / yinele | F1 / F11 | yardım / tam ekran |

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
| Küre sürüklemesi, Re 100 | 1,09 | %2-5 yüksek |
| Küre sürüklemesi, Re 300 | 0,66 | %2-6 yüksek |
| Silindirin girdap frekansı (Strouhal), Re 200 | 0,197 | 0,199 |
| Dikdörtgen kanat, CL eğimi (radyan başına), veterde 24 / 32 / 44 hücre | 4,53 | 4,02 / 4,09 / 4,51 |
| Aynı kanat, indüklenen dışındaki sürükleme, 24 / 32 / 44 hücre | 0,013-0,019 | 0,043 / 0,038 / 0,035 |
| NACA 2412 sıfır kaldırma açısı | -2,07° | -1,96° |
| Küp sürüklemesi, Re 1e5 | 1,05 | 0,90 |
| Levhada yüzey sürtünmesi, 1000 Cf, Re_x 6e5, türbülanslı (Schultz-Grunow), 48 / 96 hücre | 3,98 | 3,92 / 4,13 |
| Aynısı, Re_x 600, laminer ve çözünürlük yeterli (Blasius), 48 / 96 hücre | 27,1 | 28,1 / 29,8 |
| Aynısı, Re_x 6e4, laminer seçenekle, 48 / 96 hücre | 2,71 | 0,72 / -0,08 |
| Küre sürüklemesi, Re 1e5, laminer sınır tabaka, çapta 24 / 32 hücre | 0,47 | 0,46 / 0,51 |
| Küre sürüklemesi, Re 1e6, türbülanslı sınır tabaka, 24 / 32 hücre | 0,15 | 0,10 / 0,08 |

- **Kaldırma:** veter boyunca 32 hücreden sonra kullanılabilir bir tahmin. Eğim yaklaşık %10 düşük kalır, tek bir açıdaki
  değer ±0,06 oynayabilir. Tünel duvarları kaldırmayı bir miktar artırır.
- **Simülasyonun sürüklemesi ve L/D'si:** değer olarak kullanılmaz; kanatta bu yüzden hızlı hesabınki öne çıkar. Kanatta yaklaşık iki kat yüksek çıkar; fazlalık
  hücum kenarında doğar ve hücreler küçüldükçe azalır. Kanadın hücrelerin arasında nereye denk geldiği bile değeri iki
  kattan fazla değiştirebilir: aynı kanatta 3,5°'de 0,061, 4,5°'de 0,034 okundu. "Polar tara" bu yüzden modeli her açıda bir hücre içinde
  gezdirip tam dönem ortalar (aynı açılarda 0,037 ve 0,041); açı başına yaklaşık 14 saniye sürer. Program kanatlarda büyük sürükleme sayısını hızlı hesaptan gösterir. Laminer kürenin değeri tutsa da
  bunda birbirini götüren iki hatanın payı var: basınç payı düşük, sürtünme payı yüksek.
- **Perdövites:** yalnızca fikir verir. 40°'de kaldırma 20 veter geçişi boyunca düşmeyi sürdürür; "Ölçüm dengede" yazısı bunu bekler.
  Kendiliğinden dalgalanan akışta onun yerine ortalama ve oynama payı yazar.
- **Karmaşık modeller:** yolcu uçağının veterine 8 milyon hücrede yalnızca 16 hücre düşer. Veterde 32 hücrenin (kanat dışı cisimlerde boyda 24)
  altında program simülasyonun CD ve L/D'sini göstermez, nedenini yazar.
- **Pervane:** çözücü kanat ucunun rüzgârın yaklaşık 1,35 katından hızlı dönmesine izin vermez. Bu hızda 22° ile 60° arasındaki hiçbir
  hatve itki vermedi; hazır sahne bu yüzden rüzgârla dönen bir pervanedir.
- **Yüzey sürtünmesi:** simülasyonunki duvar yasasından gelir ve ilk hücrenin yüzeyden yüksekliğine bağlıdır: tek konumda %30 sapabilir, dört
  konumun ortalaması %10 içinde kalır. Laminer seçenek yalnız yuvarlak cisimler içindir; düz levhada sınır tabaka yanlışlıkla ayrılır. Kanatlarda hızlı hesabın sürtünmesi daha doğrudur.
- **Yuvarlak cisimler:** tablodaki küre değerleri geniş bir tünelde ölçüldü. Programda duvarlar yakındır ve değeri büyütür. Çevre payı bu yüzden
  kanatsız sahnelerde kendiliğinden 2'dir: laminer kürede Re 1e5'te 0,62-0,68 okunur (pay 1 iken 0,73), hazır silindirde 1,07-1,14
  (pay 1 iken 1,48). Hücre sayısı ve hız aynı kalır, boya düşen hücre azalır (kürede 65 yerine 37). Türbülanslı seçenekte kürenin arkasındaki iz dar ve sakindir.

Tabloyu kendin üretmek için: `cargo run --release -p k3d-sim --example validate` (tamamı birkaç dakika sürer).
Tek bir örnek için sonuna adını ekle: `-- cylinder`, `-- wing32`, `-- sphere`.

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

- **En zayıf yeri:** düşük Reynolds sayısında (1e5-2e5) derin perdövites.
- **Kaldırma çizgisi karşılaştırması:** XFLR5'in kendi kesit polarları kullanılarak yapıldı, yalnızca kanat yöntemini sınar.
- **Ok açılı kanat:** Cm yaklaşık %5 farklı, nedeni bulunamadı. Girdap ağı ok açılı kanatta karşılaştırılmadı.
- **Karşılaştırılmayanlar:** kuyruklu uçak, stabilite değerleri, gövdenin etkisi.

Kendin üretmek için `cargo run --release -p k3d-aero --example foil_compare` (kanatlar için `wing_compare`). XFLR5 verisi `validation/xflr5` klasöründedir.

## Nasıl çalışır

| Klasör | İş |
|---|---|
| `crates/geom` | kesitler, kanat örme, model yükleme, işaretli mesafe alanı, sahne dosyaları |
| `crates/sim` | GPU'da D3Q19 Lattice-Boltzmann çözücü: özyinelemeli düzenlileştirme, LES, duvar modeli, ara değerli duvarlar |
| `crates/aero` | hızlı hesap: kesit çözücüsü, kaldırma çizgisi, girdap ağı, stabilite |
| `crates/render` | ekran dışı 3B görüntüleme |
| `crates/app` | pencere, düzenleyici, zaman çizelgesi |

Ayrıntılar [DESIGN.md](DESIGN.md) dosyasında. Testler: `cargo test --release` (bir kısmı ekran kartı ister).

## Denenmeyenler

AMD ekran kartları, Intel Arc ve macOS denenmedi. Windows 11'de NVIDIA RTX 4080 Laptop (Vulkan ve DirectX 12) ve Intel UHD
(yalnız Vulkan) denendi. Intel'de DirectX 12 yanlış sonuç verdiği için kapalıdır. Ekran kartı yoksa hesap işlemcide yapılır ve
çok yavaştır (yaklaşık 2 fps). Linux sürümü GitHub Actions'ta yazılımsal çizimle derlenip deneniyor, gerçek bir Linux
masaüstünde henüz denenmedi. Sorun bildirirken `kutta3d --list-gpus` çıktısını ekle.

Program ilk açılışta kartı ölçüp uygun çözünürlüğü seçer; Tünel sekmesinden değiştirilebilir.

## Lisans

[MIT](LICENSE). Orijinal kutta da MIT lisanslıdır (Copyright (c) 2026 Cesar Gimenes); metni [LICENSE-kutta](LICENSE-kutta)
dosyasındadır. Resimlerdeki uçak NASA Common Research Model'dir (dikey kuyruk eklendi), otomobil
[DrivAerML](https://huggingface.co/datasets/neashton/drivaerml) (Ashton ve ark., CC BY-SA 4.0, sadeleştirildi). İkisi de bu
depoda değildir. `validation/xflr5` içindeki sayılar XFLR5 6.61 ile üretildi; XFLR5'ten kod alınmadı.
