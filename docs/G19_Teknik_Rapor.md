**BURSA ULUDAĞ ÜNİVERSİTESİ**
Bilgisayar Mühendisliği Bölümü
Robot Tasarımı ve Uygulamaları — 2026–2027 Güz Yarıyılı

**Proje 08 • Grup G19**

**Self-Balancing Robot with System Identification and Digital Twin**

Sistem Tanımlama ve Dijital İkiz ile Kendi Kendini Dengeleyen Robot

**Hazırlayanlar:** Rakhımzhan Abdrassulov (032390143) · Ahmet Said Kayabey (032290148)

25 Aralık 2026

# Özet

İki tekerlekli bir robotun farklı zemin ve yük koşullarında hedef konuma ne kadar yaklaştığını simülasyonda inceledik. PID, sabit LQR ve adaptif LQR denetleyicilerini aynı başlangıç koşullarında karşılaştırdık. Zemin direncini özyinelemeli en küçük kareler (RLS) yöntemiyle kestirdik ve bu değeri dijital ikizde kullandık.

Gecikmesiz 120 koşunun tamamında robot dengeyi korudu. Yüksüz ve dirençli zeminde adaptif LQR, sabit LQR’ye göre ortalama son konum hatasını 1,100 cm’den 0,459 cm’ye düşürürken mutlak mekanik işi %15 artırdı. Aynı zemin koşulunda güncel ikizin 100 ms ileri hız tahminindeki RMSE değeri 6,181 mm/s’den 0,367 mm/s’ye indi. Ek yük altında direnç kestirimi saptı ve sabit LQR daha küçük son konum hatası verdi. 100 ms sensör gecikmesinde 15 koşunun tamamı düşmeyle sonuçlandı.

**Anahtar kelimeler:** Ters sarkaç, PID, LQR, RLS, adaptif kontrol, dijital ikiz, sistem tanımlama.

# 1. Giriş ve proje amacı

İki tekerlekli robot, ağırlık merkezi tekerlek ekseninin üzerinde olduğu için ters sarkaç gibi davranır. Motorlar çalışmadığında küçük bir eğim bile giderek büyüyebilir. Robotun dik durması için tekerleklerin doğru yönde hareket etmesi gerekir. Aynı zamanda robotun konumunu ve hızını kontrol etmek istediğimizden yalnızca eğim açısını sıfırlamak yeterli değildir.

Projede önce robotun hareket denklemlerini kurduk. Ardından kontrol algoritmalarını ve sensör modelini ekledik. Zemin direnci değiştiğinde sabit modelin ne kadar hatalı kaldığını görmek için RLS ile güncellenen ikinci bir model oluşturduk. Bu dijital ikizi hem hız tahmininde hem de LQR kazancı seçiminde kullandık.

Dersin proje tanımı [1] temel alınmıştır. Deneyler bilgisayarda gerçekleştirilmiştir.

# 2. Sistem modelleme

## 2.1 Fiziksel model ve varsayımlar

Robotun düz bir hat üzerinde ilerlediğini, iki tekerleğin eşit tahrik edildiğini ve kaymadan yuvarlandığını kabul ettik. Gövdenin öne eğildiği yön pozitif θ olarak seçildi. Dönüş, yanal hareket, tekerlek kayması ve motorun elektriksel geçişleri modele dahil edilmedi. Arayüzde robot üç boyutlu çizilse de hareket hesabı iki boyutludur.

Durum vektörü s = [x, v, θ, ω]ᵀ olarak tanımlandı. Burada x konum (m), v hız (m/s), θ gövde eğimi (rad), ω açısal hız (rad/s) ve u iki motorun toplam torkudur (N·m).

| Parametre | Değer |
|---|---:|
| Gövde kütlesi m | 2 kg |
| Tekerlek kütlesi (her biri) | 0,15 kg |
| Tekerlek yarıçapı r | 0,06 m |
| Gövde ağırlık merkezi l | 0,16 m |
| Yerçekimi g | 9,81 m/s² |
| Eşdeğer nominal kütle M₀ | 2,45 kg |
| Nominal atalet J₀ | 0,067867 kg·m² |
| Nominal zemin direnci b | 0,30 N·s/m |
| Dirençli zemin b | 3,00 N·s/m |
| Toplam tork sınırı | ±1,20 N·m |
| Fizik zaman adımı | 0,005 s |

## 2.2 Doğrusal olmayan hareket denklemleri

Robotun üzerine mᵧ kütlesinde ve tekerlek ekseninden zᵧ kadar yüksekte yük eklendiğinde M = M₀ + mᵧ, J = J₀ + mᵧ zᵧ² ve h = ml + mᵧ zᵧ olur. M₀ içinde tekerlek ataletinin eşdeğer etkisi de bulunur. Zeminin harekete karşı gösterdiği direnç −bv kuvveti ile modellenmiştir.

Hareket denklemleri:

```math
\begin{aligned}
M\ddot{x}+h\cos\theta\,\ddot{\theta}&=u/r+h\sin\theta\,\omega^2-bv\\
h\cos\theta\,\ddot{x}+J\ddot{\theta}&=gh\sin\theta-u
\end{aligned}
```

İlk denklem robotun doğrusal hareketini, ikinci denklem gövdenin dönmesini ifade eder. İkinci denklemdeki −u motorun gövdeye uyguladığı tepki momentidir. İvmeleri iki denklemi birlikte çözerek elde ettik. Kütle matrisi determinantı D = MJ − h²cos²θ’dir. Simülasyonun zaman adımı 5 ms olup hareket hesabında RK2 orta nokta yöntemi kullanılmıştır.

## 2.3 Doğrusallaştırma ve durum uzayı

LQR için hareket denklemlerini dik denge noktası çevresinde doğrusallaştırdık. θ, v, ω ve u sıfıra yakınken sinθ ≈ θ, cosθ ≈ 1 alındı. D₀ = MJ − h² olmak üzere:

```math
\begin{aligned}
\dot x&=v\\
\dot v&=\frac{J(u/r-bv)-h(gh\theta-u)}{D_0}\\
\dot\theta&=\omega\\
\dot\omega&=\frac{M(gh\theta-u)-h(u/r-bv)}{D_0}
\end{aligned}
```

Bu denklemler ṡ = As + Bu biçiminde yazılabilir. Durum vektörünün katsayıları A, torkun katsayıları B matrisini verir. Tüm durumlar çıkış olarak alındığında C = I₄ ve Dᵧ = 0 olur. LQR kazancı için 5 ms’lik RK4 adımının sayısal türevinden ayrık model elde ettik. Kararlılık kontrolü denge noktası çevresinde ve gecikmesiz model için geçerlidir.

# 3. Durum kestirimi ve sistem tanımlama

## 3.1 Sanal sensörler ve tamamlayıcı filtre

Konum ve hızı ideal enkoder ölçümü kabul ettik. Açı ve jiroskop ölçümlerine sırasıyla 0,0015 rad ve 0,001 rad/s standart sapmalı gürültü ekledik. Jiroskop kısa süreli açı değişimini, doğrudan açı ölçümü ise uzun süreli referansı sağladığından ikisini tamamlayıcı filtreyle birleştirdik [2].

```math
\hat\theta_k=0.98\left[\hat\theta_{k-1}+\frac{\Delta t}{2}(\omega_{g,k}+\omega_{g,k-1})\right]+0.02\theta_{m,k}
```

θₘ gürültülü açı, ωg ise jiroskop ölçümüdür. Gecikme için durum verilerini tamponda tuttuk. RLS hesabında da ölçüme karşılık gelen geçmiş torku kullandık. Gecikmesiz 120 deneyde koşu başına açı RMS hatalarının ortalaması filtresiz 0,08559°, filtreli 0,01008° çıktı. Seçtiğimiz gürültü koşullarında hata yaklaşık %88,2 azaldı.

## 3.2 RLS ile çevrim içi direnç kestirimi

Zemin direncini tahmin etmek için yatay momentumdan yararlandık. Nominal momentum p = Mv + h cosθ·ω olarak yazıldığında ṗ = u/r − bv elde edilir. İki örnek arasındaki değişimden y = u/r − Δp/Δt hesaplanır. φ ortalama hız olmak üzere y ≈ φb bağıntısı RLS algoritmasına verilir [3].

```math
\begin{aligned}
L_k&=\frac{P_{k-1}\phi_k}{\lambda+\phi_k^2 P_{k-1}}\\
\hat b_k&=\operatorname{clip}_{[0,8]}[\hat b_{k-1}+L_k(y_k-\phi_k\hat b_{k-1})]\\
P_k&=(1-L_k\phi_k)P_{k-1}/\lambda
\end{aligned}
```

RLS’de λ = 0,985, P₀ = 1000 ve b̂₀ = 0,30 N·s/m kullandık. Robot dururken direnç hakkında yeterli bilgi elde edilemediğinden |φ| > 0,035 m/s olduğunda tahmini güncelledik. Algoritma yalnızca b değerini belirler. Ek yükün oluşturduğu kütle ve atalet değişimini ayrıca hesaplayamadığı için yük altında b tahmini hatalı olabilir.

# 4. Denetleyici tasarımı

PID, LQR ve adaptif LQR yöntemlerinde fizik modeli ile ±1,2 N·m tork sınırını aynı tuttuk.

## 4.1 PID

PID, hata, hatanın integrali ve değişim hızına göre kontrol komutu üretir [4]. Robotun konum ve hız hatasını eğim hatasına ekledik: e = θ̂ + clip[0,12(x − xref) + 0,19(v − vref), −0,12, 0,12]. İntegral I ±0,04 ile sınırlandı. Tork komutu u = clip[8e + 1,35ω̂ + 0,8I, −1,2, 1,2] olarak hesaplandı. Böylece integralin ve motor torkunun aşırı büyümesi önlendi.

## 4.2 LQR

LQR yönteminde durum hatalarını ve torku aynı maliyet fonksiyonunda değerlendiriyoruz [5]. eₛ = [x − xref, v − vref, θ̂, ω̂]ᵀ için kullanılan maliyet fonksiyonu ve kontrol komutu şöyledir:

```math
\mathcal{J}=\sum_{k=0}^{\infty}(e_{s,k}^{T}Qe_{s,k}+u_k^{T}Ru_k),\qquad u_k=-Ke_{s,k}
```

Q = diag(6, 2, 80, 3), R = 1 seçildi. Denge öncelikli olduğundan açı için daha büyük ağırlık verdik. Nominal modelin kazancı K ≈ [−1,442; −1,996; −8,917; −1,465] olarak hesaplandı. Tork yine ±1,2 N·m ile sınırlıdır.

## 4.3 Adaptif LQR

Adaptif LQR’da RLS’nin bulduğu dirence göre kazanç değişir. Her adımda Riccati denklemini çözmek yerine b = 0,3; 1; 2; 3; 4 N·s/m için önceden hesaplanan kazançlar arasında enterpolasyon yaptık. Model direncinin değişimi adım başına ±0,01 N·s/m ile sınırlandı. Güncelleme |θ| < 0,15 rad, |v| > 0,035 m/s ve P < 20 koşullarında yapılır.

## 4.4 MPC'nin değerlendirilmesi

MPC, modelden yararlanarak belirli bir gelecek zaman aralığı boyunca kontrol komutlarını optimize eder ve ilk komutu uygular [6]. Tork sınırı gibi kısıtları doğrudan ele alabilir. Her örnekleme adımında optimizasyon gerektirdiği için bu projede MPC’yi araştırmakla yetindik. Deneylerde üç kontrol yöntemi kullanıldı: PID, LQR ve adaptif LQR.

# 5. Dijital ikiz mimarisi

Simülasyondaki robot, doğrusal olmayan modelle hareket eder. Dijital ikiz ise ondan ayrı çalışan doğrusal bir modeldir. Sabit ikizde b = 0,30 N·s/m bırakılırken güncellenen ikizde RLS tahmini kullanılır. Yük parametreleri iki ikizde de nominaldir. Bu yüzden ikizin doğruluğunu farklı koşullarda ayrıca kontrol etmek gerekir [7].

```mermaid
flowchart TD
  R[Konum ve hız referansı] --> C[PID / LQR / Adaptif LQR]
  C -->|Motor torku| P[Doğrusal olmayan robot modeli]
  P --> S[Sanal sensörler ve gecikme]
  S --> F[Durum kestirimi]
  F --> C
  F --> I[RLS direnç kestirimi]
  C --> I
  I --> T[Güncellenen dijital ikiz]
  I --> C
  F --> N[Sabit dijital ikiz]
  N --> V[Öngörü ve tasarım karşılaştırması]
  T --> V
```

Şekil 1. Simülasyon ve dijital ikiz arasındaki veri akışı. Adaptif modda direnç tahmini LQR kazancını da değiştirir.

Arayüzdeki model hatası, kaydedilmiş son 100 ms tork verisiyle hesaplanır. Bu değer geçmiş davranışın modelle ne kadar uyuştuğunu gösterir. İleri tahmin deneyinde ise mevcut durumdan başlayıp kontrol yasasını kullanarak sonraki 100 ms’yi tahmin ettik. Gelecekteki ölçümler tahmine verilmedi. Referans değişiminin gerçekleştiği pencereler karşılaştırmaya alınmadı.

Kontrol tasarımını sınamak için 6 saniye kalibrasyon yaptık. Nominal LQR ve tanımlanan direnç için yeniden hesaplanmış LQR kazançlarını ikizde 4 saniye boyunca ayrı ayrı denedik. Daha sonra aynı koşulları doğrusal olmayan robot simülasyonunda çalıştırdık. Buradaki tanımlanan LQR sabit kazançlıdır; adaptif kontrol ile karıştırılmamalıdır.

# 6. Yazılım ve kullanıcı arayüzü

Uygulamayı Python 3.13 ve Tkinter ile geliştirdik. Ana ekranda robot, açı, konum, hız, tork ve mekanik iş değerleri görülür. Kontrol yöntemini seçmek, konum veya hız komutu vermek, robota darbe uygulamak, yük ve zemin değiştirmek mümkündür. Açı, konum, hız ve direnç grafikleri ile ikiz görünümü de ekranda gösterilir. Karşılaştırma pencerelerinden sonuçlar CSV olarak kaydedilebilir.

Gövde eğimi 45° sınırına ulaştığında simülasyon durur ve ekranda denge kaybı yazısı çıkar. Bu sınırı deneyler için belirledik; robotun yere çarpması ayrıca modellenmemiştir.

Program proje klasöründe python main.py komutu ile açılır. Deneyleri tekrar çalıştırmak için python main.py --test, python forecast.py, python design_twin.py ve python ek_deney.py kullanılabilir. Fizik ve arayüz kontrolleri python qa/final_audit.py ile python qa/ui_smoke.py komutlarıyla yapılır.

![Şekil 2. LQR ile merkeze dönüş](Arayuz.png)

# 7. Deney tasarımı ve ölçütler

## 7.1 Tekrarlanabilir koşular

Her kontrol yöntemi için dokuz senaryoyu beş farklı gürültü tohumu (19–23) ile çalıştırdık. Deneyler 10 saniyedir ve başlangıç açısı +5°’dir. Toplam 135 kontrollü deney ile bir kontrolsüz denge deneyi yaptık.

| Senaryo | Uygulanan koşul |
|---|---|
| Denge | Hedef 0 cm |
| Konum | 2. saniye +25 cm, 6. saniye −25 cm |
| Hız | 2. saniye +0,18; 5. saniye −0,18; 8. saniye 0 m/s |
| Darbe | 2. saniye +0,8 rad/s açısal hız bozucusu |
| Ek yük | 2. saniye +0,6 kg; 0,24 m yük yüksekliği ve konum komutları |
| Zemin | 2. saniye b = 3 N·s/m ve konum komutları |
| Yük + zemin | Ek yük ve dirençli zemin, konum komutları |
| Kütle dağılımı | +0,6 kg; 2. saniye 0,12 m, 6. saniye 0,32 m ve konum komutları |
| Gecikme | Başlangıçtan itibaren 100 ms sensör gecikmesi |

Bunlara ek olarak dokuz gecikme değeri için 135 koşu (90 ana ve 45 ek tarama) ve iki zemin/yük koşulunda iki LQR tasarımı için 20 ikiz sınaması yaptık. İleri tahmin hesabında 300 tahmin örneği kullanıldı; bunlar bağımsız 300 deney değildir. Gecikme taramasındaki 0 ve 100 ms değerleri ana deneylerde de vardır.

## 7.2 Performans ölçütleri

Karşılaştırmada denge kaybı, son konum hatası, RMS açı/konum/hız hatası, en büyük açı, darbe sonrası toparlanma süresi, mekanik iş, tahmini elektrik enerjisi ve adım süresine baktık. N örnek için RMS hata √(Σeᵢ²/N) formülüyle; son konum hatası ise hedefle son ölçüm arasındaki mutlak fark olarak hesaplandı.

Mekanik iş ve varsayımsal elektrik enerjisi:

```math
\begin{aligned}
W_{abs}&=\int |u(v/r-\omega)|\,dt\\
E_{est}&=\int\left[\max(0,u(v/r-\omega))+2R_m\left(\frac{u}{2K_t}\right)^2\right]dt
\end{aligned}
```

Elektrik enerjisinde her motor için Rₘ = 0,6 Ω ve Kₜ = 0,12 N·m/A varsaydık. Bu değerler ölçülmüş motor parametreleri değildir. Dolayısıyla sonuçlar batarya tüketimini değil, yöntemler arasındaki yaklaşık enerji farkını ifade eder.

Gecikmesiz deneylerde kendi başarı ölçütlerimizi son açı için 1°, son konum hatası için 4 cm ve hız platosu sonundaki hata için 0,06 m/s olarak belirledik. Darbe sonrası toparlanma için |θ| < 1°, |ω| < 0,1 rad/s ve konum hatası < 2 cm değerlerinin en az 0,25 s korunmasını aradık. Bu değerler dersin resmi değerlendirme sınırları değildir.

# 8. Deney sonuçları

## 8.1 Denge, hareket ve bozucu etkiler

Kontrol kapalıyken robotun eğimi kısa sürede büyüdü ve yaklaşık 0,290 saniyede 45° sınırına ulaştı. Kontrol açıldığında üç yöntemde de robot tekrar dik konuma dönebildi. Gecikmesiz 120 kontrollü deneyin tamamı belirlediğimiz denge ve takip ölçütlerini sağladı.

Beş tekrarın son konum hatası ortalamaları aşağıda verilmiştir. Hız deneyi ayrı değerlendirilmiştir.

| Senaryo (cm) | PID | LQR | Adaptif |
|---|---:|---:|---:|
| Denge | 0,543 | 0,025 | 0,025 |
| Konum | 0,482 | 0,626 | 0,627 |
| Darbe | 0,439 | 0,025 | 0,025 |
| Ek yük | 0,038 | 0,180 | 0,222 |
| Zemin | 2,350 | 1,100 | 0,459 |
| Yük + zemin | 1,343 | 0,543 | 0,631 |
| Kütle dağılımı | 0,157 | 0,028 | 0,063 |

Tablo 3. Gecikmesiz ana deneylerde son konum hatası (cm); beş koşunun ortalaması.

Hız platosu sonundaki en büyük hata değerlerinin ortalaması PID’de 0,0495 m/s, LQR ve adaptif LQR’da 0,0410 m/s çıktı. Gecikmesiz hız deneylerindeki en yüksek değer 0,05071 m/s idi. Darbe komutundan sonra PID ortalama 2,610 s’de, LQR ve adaptif LQR 2,382 s’de toparlandı.

## 8.2 Dirençli zeminde denetleyici karşılaştırması

Zemin direncini 0,30’dan 3,00 N·s/m’ye çıkardığımızda üç yöntem de beş deneyin tamamında dengeyi korudu.

| Ölçüt | PID | LQR | Adaptif |
|---|---:|---:|---:|
| Son konum hatası (cm) | 2,350 | 1,100 | 0,459 |
| Açı RMS (°) | 0,970 | 1,127 | 1,208 |
| Mutlak mekanik iş (J) | 0,304 | 0,383 | 0,441 |
| Tahmini elektrik enerjisi (J) | 0,499 | 0,669 | 0,750 |
| Son RLS tahmini (N·s/m) | 3,003 | 3,006 | 3,003 |

Tablo 4. Dirençli zemin ana deney sonuçları (beş tohum ortalaması).

Dirençli zeminde adaptif yöntem hedef konuma en yakın sonucu verdi. LQR’a göre son hata yaklaşık %58,3 azaldı, fakat mekanik iş %15 arttı. PID daha düşük açı RMS ve iş değerine rağmen en büyük konum hatasına sahipti. Deneyler.csv verilerine göre ortalama adım süresi PID için 8,0 µs, LQR için 8,3 µs ve adaptif LQR için 8,7 µs oldu. Ölçüm, kontrol hesabıyla birlikte algılama, kestirim ve fizik adımını da içerir. Süreler bilgisayara göre değişir.

## 8.3 Yük ve zemin etkisinin birlikte değerlendirilmesi

Yalnızca 0,6 kg yük eklediğimizde gerçek direnç 0,30 N·s/m olarak kaldı. Beş tekrarın ortalama son direnç tahmini PID’de 0,0093, LQR’da 0,0023 ve adaptif LQR’da 0,0073 N·s/m oldu. Yük ve dirençli zemin birlikte uygulandığında gerçek direnç 3,00 N·s/m olmasına rağmen RLS tahmini PID, LQR ve adaptif için sırasıyla 2,429; 2,363 ve 2,281 N·s/m çıktı. Adaptif kontrolde kullanılan değer 2,280 N·s/m civarındaydı. Kütle dağılımı değiştiğinde denge korunmuş olsa da nominal kütle kullanan kestirici, yük etkisini dirençle karıştırabiliyor.

## 8.4 Sensör gecikmesi ve başarısızlık koşulları

Her hücre, 5° başlangıç eğimiyle yapılan beş koşudan kaçında robotun 10 saniye boyunca 45° düşme sınırına ulaşmadığını gösterir. Bu ölçüt, robotun dik konuma yerleştiğini tek başına göstermez.

| Gecikme (ms) | PID | LQR | Adaptif |
|---:|---:|---:|---:|
| 0 | 5/5 | 5/5 | 5/5 |
| 20 | 5/5 | 5/5 | 5/5 |
| 40 | 5/5 | 5/5 | 5/5 |
| 45 | 5/5 | 5/5 | 5/5 |
| 50 | 0/5 | 5/5 | 5/5 |
| 55 | 0/5 | 1/5 | 2/5 |
| 60 | 0/5 | 0/5 | 0/5 |
| 80 | 0/5 | 0/5 | 0/5 |
| 100 | 0/5 | 0/5 | 0/5 |

Tablo 5. Gecikme duyarlılığı; başlangıç açısı +5°.

40 ms’ye kadar hiçbir koşuda düşme gözlemedik. 50 ms’de PID beş koşuda da düştü. LQR ve adaptif LQR tüm koşuları tamamladı. Ancak 19 numaralı tohumda LQR’nin son açısı 11,21° idi. 55 ms’de yalnız üç koşu tamamlandı. Denediğimiz 60, 80 ve 100 ms noktalarında tüm kontrolcüler düştü. Bu taramadan kesin bir kararlılık sınırı çıkarılamaz.

# 9. Dijital ikiz doğrulaması ve tasarım kararları

## 9.1 İleri hız öngörüsü

Yüksüz, dirençli zemindeki 300 adet 100 ms ileri hız tahmininden hesaplanan RMS hataları şöyledir:

| Model | 100 ms hız öngörüsü RMSE (m/s) |
|---|---:|
| Sabit ikiz | 0,006181 |
| RLS ile güncel ikiz | 0,000367 |

Tablo 6. Aynı deney koşulunda sabit ve güncel ikiz öngörü başarısı.

Bu deneyde güncellenen ikizin hatası yaklaşık %94,1 azaldı. Bunun nedeni direnç tahmininin gerçek değere yaklaşmasıdır. Yükün de değiştiği koşulda aynı sonucu bekleyemeyiz.

## 9.2 İkiz ile kontrol tasarımı sınama

Dirençli zeminde iki sabit LQR kazancının aynı başlangıç ve hedef için 4 saniye sonrasındaki konum hatalarını karşılaştırdık.

| Tasarım | Sabit ikiz (cm) | Güncel ikiz (cm) | Simülasyon (cm) |
|---|---:|---:|---:|
| Nominal LQR | 0,601 | 1,114 | 1,100 |
| Tanımlanan LQR | 1,776 | 0,438 | 0,453 |

Tablo 7. Dirençli zeminde tasarım son konum hatalarının beş tohum ortalamaları.

Güncel ikizin önerdiği tanımlanan LQR, simülasyonda da daha küçük konum hatası verdi. Sabit ikiz bunun tersini tahmin etti. Tasarım tahminlerinin ortalama mutlak hatası sabit ikizde 0,9114 cm, güncel ikizde 0,0295 cm çıktı.

| Simülasyon ölçütü | Nominal LQR | Tanımlanan LQR |
|---|---:|---:|
| Son hata (cm) | 1,100 | 0,453 |
| Tepe açı (°) | 4,045 | 4,303 |
| Mekanik iş (J) | 0,290 | 0,335 |
| Denge | 5/5 | 5/5 |

Tablo 8. İki sabit LQR tasarımının dirençli zeminde bağımsız karşılaştırması.

Tanımlanan LQR hedefe daha fazla yaklaşmasına rağmen daha fazla mekanik iş harcadı ve en büyük eğim açısı biraz yükseldi.

## 9.3 İkizin yanlış tasarım tercihi yapabildiği durum

Aynı tasarım deneyini yük ve zemin direnci birlikte değişirken de yaptık.

| Tasarım | Sabit ikiz (cm) | Güncel ikiz (cm) | Simülasyon (cm) |
|---|---:|---:|---:|
| Nominal LQR | 0,604 | 0,776 | 0,543 |
| Tanımlanan LQR | 1,616 | 0,493 | 0,548 |

Tablo 9. Ek yük ve dirençli zeminde 4 saniyelik son konum hatası; beş tohum ortalaması.

Güncel ikiz bu durumda yine tanımlanan LQR’ı daha iyi gösterdi. Ancak robot simülasyonunda nominal LQR’ın son hatası çok az daha küçüktü (fark yaklaşık 0,0044 cm). Nominal LQR 0,332 J, tanımlanan LQR 0,385 J iş harcadı. İkisi de dengede kaldı. Fark küçük olsa da ikizin sıralamayı yanlış vermesi, yük bilgisinin model için önemli olduğunu gösterdi.

# 10. Doğrulama ve sınırlamalar

Fizik modelini kontrol etmek için 81 parametre kombinasyonunda kütle matrisinin pozitifliğini ve dE/dt = u(v/r − ω) − bv² enerji bağıntısını sınadık. b = 0,3; 1; 2; 3; 4 N·s/m için yüksüz ve gecikmesiz ayrık kapalı çevrim matrislerinin kuvvet normunun 0,9 altına indiğini de kontrol ettik. Bu sonuçlar yerel doğrusal model içindir, bütün robot hareketlerinin kararlılık ispatı değildir.

Modelde dikkate alınmayan veya sınırlı kalan noktalar:

- Fiziksel prototip bulunmadığından gerçek sensör, motor ve zemin ölçümleriyle doğrulama yapılmamıştır.

- Tekerlek kayması, üç boyutlu yanal hareket, motor elektriksel geçişleri ve çarpışma dinamikleri model dışında kalmıştır.

- RLS yalnızca zemin direncini kestirir. Bilinmeyen yük ve atalet değişimleri tahmini yanıltabilir.

- Gecikme sınırı yalnızca seçilen dokuz değer, başlangıç ve gürültü tohumları için sınanmıştır.

- MPC araştırılmış, uygulanmamıştır. Elektriksel enerji modeli varsayımsal motor sabitlerine dayanır.

Gerçek robot üzerinde deney yapıldığında motor, sensör ve zemin parametrelerinin tekrar ölçülmesi gerekir.

# 11. Proje isterleri ve gerçekleştirilen çalışmalar

| Proje tanımındaki konu | Gerçekleştirilen çalışma |
|---|---|
| Dinamik model ve durum uzayı | Doğrusal olmayan denklemler, doğrusal/ayrık model |
| Durum kestirimi | Sanal sensörler, tamamlayıcı filtre, RMS değerlendirmesi |
| Kontrol yöntemleri | PID, LQR, adaptif LQR; MPC literatür incelemesi |
| Çevrim içi sistem tanımlama | RLS direnç tahmini |
| Dijital ikiz ve öngörü | Sabit/güncel ayrı model, 100 ms ileri öngörü |
| Tasarım kararı sınama | 4 s nominal ve tanımlanmış LQR karşılaştırması |
| Konum ve hız kontrolü | Hedef değişimi ve hız takip senaryoları |
| Bozucu etkiler ve parametreler | Darbe, yük, kütle dağılımı, direnç, gecikme |
| Kararlılık ve performans | Denge, RMS, son hata, iş ve enerji tahmini |
| Tekrarlanabilir deneyler | Beş tohum, karşılaştırmalar, CSV çıktıları |
| Başarısızlık durumları | Kontrolsüz düşme, gecikme, yük kaynaklı tahmin hatası |

# 12. Sonuç

Yüksüz ve dirençli zeminde sabit LQR’den adaptif LQR’ye geçiş, son konum hatasını %58,3 azalttı. Bunun karşılığında mutlak mekanik iş %15 arttı. Aynı deneyde PID en az işi yaptı ve en küçük açı RMS değerini verdi. Bu nedenle yöntem seçimi, konum doğruluğuna ve enerji kullanımına verilen önceliğe bağlıdır.

Yalnızca yük eklediğimizde sabit ve adaptif LQR’nin son hataları sırasıyla 0,180 ve 0,222 cm oldu. Yük ve dirençli zemin birlikte uygulandığında aynı hatalar 0,543 ve 0,631 cm’ye çıktı. Her iki durumda da sabit LQR daha yakın sonuç verdi. Yük değiştiğinde güvenilir bir tasarım kararı için dirençle birlikte kütlenin de kestirilmesi gerekir.

# Kaynakça

[1] Furkan Hanilci. Robot Tasarımı ve Uygulamaları, 2026–2027 Proje Tanımları, Proje 08. [Ders GitHub deposu ve proje listesi](https://github.com/furkanhanilci/Robot-Design-Applications-Term-1-/blob/main/2026-2027/Robot_Tasarimi_ve_Uygulamalari_Projeleri_2026_2027.xlsx).

[2] MathWorks. [Estimate Orientation with a Complementary Filter and IMU Data](https://www.mathworks.com/help/fusion/ug/estimate-orientation-with-a-complementary-filter-and-imu-data.html).

[3] MathWorks. [Recursive Least Squares Estimator](https://www.mathworks.com/help/ident/ref/recursivels-system-object.html).

[4] University of Michigan, Control Tutorials for MATLAB and Simulink. [Introduction: PID Controller Design](https://ctms.engin.umich.edu/CTMS/index.php?example=Introduction&section=ControlPID).

[5] R. Tedrake, MIT. Underactuated Robotics. [Linear Quadratic Regulators](https://underactuated.mit.edu/lqr.html).

[6] do-mpc. [Model Predictive Control: Theory](https://www.do-mpc.com/en/latest/theory_mpc.html).

[7] NIST. [Credibility Consideration for Digital Twins in Manufacturing](https://www.nist.gov/publications/credibility-consideration-digital-twins-manufacturing).

Erişim tarihi: 23 Aralık 2026.

# Ek A. Tekrar üretim ve teslim içeriği

Deney verileri results klasöründeki Deneyler.csv, IleriTahmin.csv, IkizTasarim.csv, GecikmeTarama.csv ile EkGecikme.csv dosyalarındadır. Aynı tohumlar, başlangıç koşulları ve zaman adımı ile deneyler yeniden çalıştırılabilir. Tablolarda yuvarlatılmış değerler kullanılmıştır. Adım süresi bilgisayara göre farklılık gösterebilir.

# Ek B. Zemin değişimi ve konum hatası

![Şekil 3. Yüksüz deneyde 2. saniyede değişen zemin direnci ve RLS tahmini.](Sekil3.png)

![Şekil 4. Yüksüz, dirençli zeminde beş tekrarın ortalama son konum hatası.](Sekil4.png)