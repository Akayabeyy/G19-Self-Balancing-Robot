# G19 • İki tekerlekli robotta denge kontrolü

Bursa Uludağ Üniversitesi · Robot Tasarımı ve Uygulamaları · 2026–2027 Güz  
- [Ahmet Said Kayabey · 032290148](cv/032290148_Ahmet_Said_Kayabey.pdf)
- [Rakhımzhan Abdrassulov · 032390143](cv/032390143_Rakhimzhan_Abdrassulov.pdf)

![Robotun konumu, eğimi ve çevrim içi direnç tahmini](assets/Arayuz.png)

[Proje 08](https://github.com/furkanhanilci/Robot-Design-Applications-Term-1-/blob/main/2026-2027/Robot_Tasarimi_ve_Uygulamalari_Projeleri_2026_2027.xlsx) · [Teknik rapor](docs/G19_Teknik_Rapor.pdf) · [Sunum](docs/G19_Sunum_Final.pptx)

## Çalıştırma

ZIP arşivini çıkarın. VS Code ile README.md dosyasının bulunduğu klasörü açın. Python 3.13 ve Tkinter yeterli. Windows’ta Baslat.bat dosyasını açabilir veya terminalden çalıştırabilirsiniz.

    python simulation/run.py

LQR ile +25 cm hedefini seçin ve darbe uygulayın. Adaptif modda zemini dirençli yapıp −25 cm hedefine giderken direnç tahminini izleyin. Yeşil çizgi hedef konumu gösterir. Dengeyi gövde açısından kontrol edin. Gecikme testinden sonra gecikmeyi 0 ms yapıp yeniden başlatın.

## Deneyleri tekrarlama

Komutları proje klasöründe çalıştırın. Deney komutları results altındaki ilgili CSV kayıtlarını yeniler.

    python src/main.py --test
    python src/forecast.py
    python src/design_twin.py
    python src/ek_deney.py
    python qa/final_audit.py

- Deneyler.csv dosyasında üç kontrolcü, dokuz senaryo ve beş gürültü tohumu ile 135 koşu ve bir kontrolsüz referans bulunur.
- IleriTahmin.csv dosyasında 100 ms ileriye ait 300 hız tahmini vardır. Arayüzdeki ikiz izi geçmiş komutları yeniden oynatır.
- IkizTasarim.csv iki sabit LQR tasarımı için 20 doğrulama koşusu içerir.
- GecikmeTarama.csv 90, EkGecikme.csv 45 koşu içerir. Ana deneyle ortak koşulları bağımsız tekrar saymayın. Tohumlar 19–23 arasındadır.
- Arayüzü grafik ekranı bulunan bir ortamda ayrıca sınamak için python qa/ui_smoke.py çalıştırın.

## Sonuçların yorumu

Düşme sınırı 45° iken gecikmesiz deneylerde son açı hedefi 1° altıdır. Ek yük, yalnızca zemin direncini tahmin eden modeli yanıltabilir. Elektrik enerjisi motor kayıplarını içeren bir tahmindir. Adım süresi simülasyon ve ölçüm işlemlerini de kapsar, bilgisayara göre değişir. Kararlılık denetimi gecikmesiz ve eşleşmiş beş yerel doğrusal modelle sınırlıdır.

## Amaç, mimari ve yöntem seçimi

İki tekerlekli robotun yük, zemin ve sensör gecikmesi değişirken dik kalmasını ve hedefi izlemesini inceliyoruz. Simülasyon düzlemsel hareketi kapsar. Fiziksel prototip kullanılmamıştır.

1. src/robot.py, gövde ve tekerleklerin hareketini 5 ms adımlarla hesaplar. Tamamlayıcı filtre açı ölçümündeki gürültüyü azaltır.
2. PID basit bir karşılaştırma sağlar. LQR konum, hız, açı ve açısal hızı birlikte değerlendirir. Adaptif LQR, RLS ile tahmin edilen dirence göre kazançları günceller. MPC alternatif olarak incelenmiştir.
3. src/main.py denetim ve görüntüleme akışını yönetir. src/forecast.py hız tahminini sınar. src/design_twin.py iki LQR tasarımını dijital ikizle karşılaştırır.

Rapordaki deney komutlarını depo kökünde çalıştırırken yukarıdaki src/ yollarını kullanın.

## Örnek sonuçlar

Yüksüz ve dirençli zeminde beş koşunun ortalaması

| Yöntem | Son hata (cm) | Mekanik iş (J) |
|---|---:|---:|
| PID | 2,350 | 0,304 |
| LQR | 1,100 | 0,383 |
| Adaptif LQR | 0,459 | 0,441 |

[Deney verileri](results/) · [Araştırma kaynakları](references/README.md)

## İş paketleri ve ilerleme günlüğü

Geliştirme kayıtlarından geriye dönük derlenmiştir.

| Tarih | Yapılan çalışma | Mevcut durum | Sonraki adım |
|---|---|---|---|
| 21.12.2026 | Denge modeli ve darbe testi | Kontrolsüz robot düştü | Yük ve zemin koşullarını sınamak |
| 23.12.2026 | Dijital ikiz ve denetleyici karşılaştırması | Yük altında kestirim saptı | Gecikme aralığını incelemek |
| 25.12.2026 | 45 ek koşu, rapor ve sunum | Düşme ve dik konuma dönüş ayrıştırıldı | Depo düzenini hazırlamak |
| 26.12.2026 | Klasör düzeni ve Windows arayüz testi | Birim etiketi testi güncellendi | Grup belgelerini ve erişimi tamamlamak |
