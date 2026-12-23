# XFLR5 6.61 referans verisi

## Kesit polarları (foil_naca<ad>_re<Re>.csv)
- XFLR5 6.61 (win64), XFoil Direct Analysis, script modu (`xflr5.exe -s main.xml`, bkz. `../script/main.xml`).
- Type 1 (sabit hız), Mach 0, Ncrit 9, serbest geçiş (tetik x/c = 1.0 / 1.0), alpha -8..18 adım 0.5.
- Koordinatlar: `foil_naca<ad>.dat` = 161 nokta / 160 panel, kosinüs dağılımı, açık firar kenarı (-0.1015 katsayısı).
  Kendimiz analitik NACA formülünden ürettik; XFLR5 yeniden panellemedi (projede 161 giriş noktası aynen saklı).
  6409 = düşük-Re kesiti olarak seçildi.
- cm: c/4 etrafında. cdp: basınç sürüklemesi. xtr_*: geçiş x/c. xcp: basınç merkezi x/c.
- Yakınsamayan alpha noktaları dosyada YOK (satır atlanır, sıfır yazılmaz). XFoil iterasyon sınırı: program varsayılanı.
- XFoil ham metin çıktıları: `../script/export/`.
- `foil_naca0012_re1e6_trip5.csv` ve `..2412_re1e6_trip5.csv`: zorlanmış geçiş, üst ve alt x/c = 0.05, Ncrit 9.
- `foil_naca2412_re2e5_ncrit5.csv` ve `..0012_re2e5_ncrit5.csv`: Ncrit 5, serbest geçiş. (`../script/both.xml`)

## Cp ve sınır tabaka (Re 1e6, Mach 0, Ncrit 9, serbest geçiş)
- `cp_naca0012_a0/a4/a10.csv`, `cp_naca2412_a4.csv`: XFoil Direct Analysis'te T1_Re1.000 poları seçilip "Store Opp" ile tek alpha analiz edildi, OpPoint > Export.
  Sütunlar: x, y (.dat ile aynı sıra: üst firar kenarı -> hücum kenarı -> alt firar kenarı), viskozsuz Cp, viskoz Cp, viskozsuz ve viskoz |q|/Vinf.
  Tek nokta analizi "Init BL" ile başlar; polar süpürmesindeki aynı alpha'dan 3. hanede farklı olabilir.
- `bl_naca0012_a4.csv`: Export BL Data: taraf, x, Hk, Ue/Vinf, Cf, Cd (yutulma), A/A0 (amplifikasyon), delta*, theta, CTq (uzunluklar kiriş = 1).

## Kanatlar (wing_<ad>_<yöntem>.csv)
- Geometri (XML: `../script/plane/*.xml`): rect = dikdörtgen, veter 1 m, açıklık 6 m. taper = kök 1, uç 0.6, açıklık 4.8, c/4 ok açısı 10°.
  sweep = aynı planform, c/4 ok açısı 30°. Burulma ve dihedral 0. Referans alan/açıklık = xy izdüşümü (6 m2 / 6 m; 3.84 m2 / 4.8 m), MAC 1.0 / 0.817 m.
- Moment noktası: kök hücum kenarı (CoG = 0,0,0). Cm bu noktaya göredir.
- Type 1, rho 1.225, nu 1.5e-5, alpha -4..14 adım 1. Viskoz: kesit polarları (yukarıdaki Re 1e5..3e6) üzerinden interpolasyon.
- `*_LLT.csv` (6 kanat): LLT, viskoz, **V = 15 m/s** (kök Re 1e6).
- `wing_rect2412_VLM2.csv`: ring vortex (VLM2), viskoz, **V = 10 m/s** (Re 6.7e5; hız alanı kaydedilmedi, LLT ile birebir karşılaştırılmaz). Ağ: 13 x (kosinüs) x 20 (yarı açıklık, -sine), 520 panel.
- `wing_rect2412_VLM2_span_a5.csv`: aynı analizin alpha 5 açıklık dağılımı (ai, cl, PCd, ICd, Cm, geçiş, XCP, eğilme momenti). Ham dosya `..._oppoint_a5_raw.txt`.
- **EKSİK:** diğer 5 kanatta VLM, hiçbir kanatta VLM1 ve 3B panel, LLT/alpha 5 açıklık dağılımı. XML ile içe alınan `VLMMETHOD` analizleri boş polar verdi
  (XFLR5 bunları eski VLM sayıyor); toplu 3B panel koşusunda program bir kez çöktü (heap hatası).
- **EKSİK:** kuyruklu uçak + stabilite analizi yapılmadı (süre).

Ek notlar:
- wing CSV'lerinde yalpa momenti sütunu `Croll` olarak yeniden adlandırıldı (XFLR5'teki `Cl`, `CL` ile karışıyordu).
- LLT ok açısını kaldırma/sürüklemede hesaba katmaz: `taper*` ve `sweep*` LLT sonuçlarında CL, CDi, CDv aynıdır, yalnız Cm farklıdır. 30° ok için LLT referans olarak kullanılmamalı.
