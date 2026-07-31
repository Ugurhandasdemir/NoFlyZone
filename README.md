# HSS-Deneme_1

Sabit kanatlı bir İHA için Probabilistic Roadmap (PRM) algoritması ve spline tabanlı yol yumuşatma (smoothing) uygulaması. Amaç, verilen harita ve engel (HSS) bilgileriyle güvenli ve optimize edilmiş bir rota planlamaktır.

## Özellikler

- **Engel (HSS) Tanımlama:** JSON dosyasından engel koordinat ve yarıçaplarını okur.
- **PRM Yol Planlama:** Rastgele örnekleme ile yol ağı (PRM) oluşturur, A* algoritması ile yol bulur.
- **Spline ile Yol Yumuşatma:** Bulunan rotayı spline ile yumuşatır.
- **Çift Yönlü Rota:** Gidiş ve dönüş rotası ayrı ayrı planlanır ve engellerden kaçınılır.
- **Görselleştirme:** Matplotlib ile harita, engeller, yol ağı ve rotalar görselleştirilir.
- **JSON'a Kayıt:** Sonuç rotası JSON dosyasına kaydedilir.

## Gereksinimler

- Python 3.7+
- numpy
- matplotlib
- shapely
- scipy

Kurulum:
```sh
pip install numpy matplotlib shapely scipy
```

## Kullanım

1. **Engel Bilgilerini Hazırlayın:**  
   `deneme.json` dosyasına engel bilgilerinizi aşağıdaki formatta girin:
   ```json
   {
     "hss_koordinat_bilgileri": [
       {
         "hssBoylam": 29.005,
         "hssEnlem": 40.240,
         "hssYaricap": 100
       },
       {
         "hssBoylam": 29.010,
         "hssEnlem": 40.235,
         "hssYaricap": 150
       }
     ]
   }
   ```
   > Not: `hssYaricap` metre cinsindendir.

2. **Ana Dosyayı Çalıştırın:**
   ```sh
   python hss_1.0.py
   ```

3. **Sonuçlar:**
   - Rota ve engeller görselleştirilir.
   - Sonuç rotası `smooth_route.json` dosyasına kaydedilir.

## Çıktı Örneği

Aşağıda algoritmanın ürettiği örnek görselleri görebilirsiniz:

![PRM ve Yumuşatılmış Rota 1](Figure_1.png)

