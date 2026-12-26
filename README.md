# Cooperative UAV Swarm with Distributed Task Allocation and Formation Control

**Ders:** Robot Tasarım ve Uygulamaları (2026–2027)  
**Konu No:** 21 — Multi-UAV Coordination  
**Grup ID:** G17

## 1. Grup Üyeleri

| Ad Soyad | Öğrenci No |
|---|---|
| Efecan Çırak | 032190079 |
| Tolga Babacan | 032190029 |
| Meryem Kiremitçi | 032290116 |
| Şevval Tutaş | 032290115 |

## 2. Amaç, Problem Tanımı ve Kapsam

Bir İHA (UAV) grubunun geniş bir araziyi taraması ve önceden belirlenmiş gözlem bölgelerinden bilgi toplaması hedeflenmektedir. Araçlar birbirine çarpmadan hareket etmeli, ortak görevi aralarında bölüşmeli ve iletişim kısıtları altında koordinasyonu sürdürmelidir. Bir aracın (lider dahil) devre dışı kalması veya bir alt grubun iletişim ağından kopması görevin tamamen durmasına yol açmamalıdır.

**Kapsam / İş paketleri:**
- İP1 — Görev dağıtımı (distributed task allocation)
- İP2 — Formasyon kontrolü ve consensus
- İP3 — Çarpışma önleme ve iletişim modeli
- İP4 — Simülasyon ortamı ve görselleştirme
- İP5 — Deneyler, metrikler ve rapor

## 3. Kullanılan Yöntemler ve Algoritmalar

- **Görev dağıtımı:** Dağıtık CBBA (tek görevli sürüm, CBAA). Her İHA kendi bilgi tablosunu tutar ve yalnızca iletişim menzilindeki komşularıyla mesajlaşır. Uzun süre haber alınamayan İHA'nın görevi zaman aşımıyla serbest bırakılır. Karşılaştırma için merkezi mimari: komutlar yalnızca merkeze ulaşabilen İHA'lara gider.
- **Formasyon kontrolü:** Consensus tabanlı formasyon kontrolü (V, çizgi, daire). İHA'lar formasyondaki yerlerine Macar algoritmasıyla, rotaları kesişmeyecek şekilde atanır.
- **Çarpışma önleme:** Yapay potansiyel alanlar (APF) / ayrılma (separation) kuralı.
- **İletişim modeli:** Menzil tabanlı iletişim grafiği (NetworkX), paket kaybı, mesaj gecikmesi ve alt grup kopması.
- **Hata toleransı:** Araç veya lider kaybında görevlerin kalan İHA'lara yeniden ihale edilmesi.

## 4. Yöntem Seçim Gerekçeleri ve Alternatifler

Merkezi yaklaşımda tüm İHA'lar tek bir koordinatöre bağımlıdır. Koordinatörün devre dışı kalması tek hata noktası (Single Point of Failure) oluşturur: deneylerimizde lider arızasında 10 koşunun hiçbirinde görevler bitmemiş, kapsama ortalama %65'te kalmıştır. Dağıtık CBBA ise aynı arızada her koşuda %100 görev tamamlama sağlamıştır. Bu dayanıklılığın bedeli de ölçülmüştür: dağıtık mimari arızasız durumda yaklaşık %43 daha fazla mesaj üretir, iletişimden kopan alt gruplar ise bazı görevleri iki kez yapabilir. Merkezi mimaride kopan grup komut alamayıp boşta bekler. Çarpışma önleme için yüksek hesaplama maliyetli optimizasyon yöntemleri (MPC, RRT*) yerine gerçek zamanlı tepki veren APF ayrılma kuralı tercih edilmiş, formasyon geçişlerindeki çarpışma riski Macar algoritmasıyla yapılan yer atamasıyla giderilmiştir. Ayrıntılı karşılaştırma, matematiksel model ve teorik tartışma `docs/report.md` dosyasındadır.

## 5. Sistem Mimarisi ve Çalışma Akışı

Detaylı sistem mimarisi diyagramı (Mermaid) ve modül açıklamaları `docs/report.md` dosyasına eklenmiştir.

```
Algılama/Durum (uav.py) → İletişim (communication.py) → Görev Dağıtımı (task_allocation.py) → Formasyon + Çarpışma Önleme (formation.py) → Hareket & Metrikler (simulator.py)
```

## 6. Geliştirme Araçları / Simülasyon Ortamı

- Python 3.10+
- NumPy, Matplotlib, NetworkX (3B noktasal model simülasyonu ve iletişim grafiği)
- (Opsiyonel) gym-pybullet-drones — fizik tabanlı 3B doğrulama

## 7. Kurulum ve Çalıştırma

```bash
git clone https://github.com/Efecancirak/cooperative-uav-swarm.git
cd cooperative-uav-swarm
pip install -r requirements.txt
python simulation/ui.py                             # Düğmeli arayüz: hazır senaryolar, uçuş sırasında İHA düşürme, iletişimi koparma
python simulation/run.py                             # Canlı 3B simülasyon (lider arızası senaryosu dahil)
python simulation/run.py --partition                 # Alt grup kopması: kopan bağlantılar kırmızı çizilir
python simulation/run.py --partition --centralized   # Aynı kopma, merkezi mimaride
python simulation/run.py --formation circle          # Formasyon modu (v, line, circle)
python simulation/experiments.py                     # 8 deneyi 10'ar tekrarla çalıştırır, results/ altına grafik ve CSV üretir
```

## 8. 3B Simülasyon Görselleri

### Hata Toleransı ve İletişim Kopması (`fast_scan`)

| Dağıtık Mimari — Lider Arızası (Kesintisiz Devam) | Merkezi Mimari — Lider Arızası (Tek Hata Noktası) |
| :---: | :---: |
| ![Dağıtık Mimari Lider Arızası](assets/sim_distributed_fault.png) | ![Merkezi Mimari Lider Arızası](assets/sim_centralized_fail.png) |
| U0 devre dışı kalınca U1 liderliği devralır; görev paylaşımı ve tarama kesintisiz sürer (`0` çarpışma). | Koordinatör U0 düşünce yeni görev atanamaz; kapsama 13.5. saniyede %75'te takılır ve bir daha artmaz (görüntü 44. saniyeden). |

| Alt Grup İletişim Kopması (`--partition`) | Çizgi Formasyonu (6 İHA) |
| :---: | :---: |
| ![Alt Grup Kopması](assets/sim_partition.png) | ![Çizgi Formasyonu](assets/sim_line_formation.png) |
| U3–U5 kopunca kesilen bağlantılar kırmızı, kopuk alt grup mor gösterilir; iki grup yerel olarak taramayı sürdürür. | 6 İHA'nın çizgi düzeninde uçuşu (görüntü anında formasyon hatası `0.0 m`, `0` çarpışma). |

### Formasyon Kontrolü (`formation`)

| V-Formasyonu (10 İHA) | Daire Formasyonu (12 İHA) |
| :---: | :---: |
| ![V-Formasyonu](assets/sim_v_formation.png) | ![Daire Formasyonu](assets/sim_circle_formation.png) |
| 10 İHA'nın Macar algoritmasıyla yer atanmış V düzeni (görüntü anında formasyon hatası `0.24 m`; Deney 8'de uçuş boyunca ortalama `1.07 m`). | 12 İHA'nın daire düzenini koruyarak ilerleyişi (görüntü anında formasyon hatası `0.0 m`, tam bağlı iletişim grafiği). |

## 9. Testler, Deneyler ve Metrikler

Her senaryo 10 farklı rastgele görev yerleşimiyle çalıştırılır; grafiklerde ortalama ± standart sapma gösterilir.

| Deney | Değişken | Metrikler | Öne çıkan sonuç |
|---|---|---|---|
| 1. Ölçeklenebilirlik | İHA sayısı (3, 5, 10, 20), mimari | Görev süresi, mesaj sayısı, boşta bekleme | 20 İHA'da dağıtık %13 daha hızlı, ama 2.3 kat fazla mesaj |
| 2. Formasyon vs. hızlı tarama | Tarama modu | Süre, görev kapsama, görülen arazi, formasyon hatası | Hızlı tarama 2.1 kat hızlı; formasyon daha çok arazi görüyor (%69'a karşı %52) |
| 3. Merkezi vs. dağıtık | Kontrol mimarisi, lider arızası | Kapsama, süre, mesaj | Lider arızasında merkezi %65, dağıtık %100 |
| 4. Araç / lider kaybı | Arıza zamanı, çoklu arıza | Görev tamamlanma oranı, süre | Tüm senaryolarda %100; çoklu arızada süre +%10 |
| 5. İletişim bozulması | Menzil, paket kaybı, gecikme | Formasyon hatası, süre, kapsama | Kayıp/menzil etkisiz; 2 s gecikme süreyi 2.5 katına çıkarır |
| 6. Alt grup kopması | Kopma süresi, mimari | Süre, boşa ziyaret, boşta bekleme | Dağıtık zamanı, merkezi işi korur |
| 7. İletişim bozulması (görev paylaşımı) | Menzil, paket kaybı, gecikme | Süre, boşa ziyaret, mesaj | Kayıp/menzil etkisiz; 2 s gecikme süreyi %55 uzatır, 20.5 boşa ziyaret |
| 8. Formasyonun İHA sayısına uyumu | İHA sayısı (4, 6, 10), İHA kaybı | Formasyon hatası, toparlanma süresi | Kayıptan sonra V ortalama 1.5 s içinde yeniden kuruluyor |

Metrikler: görev kapsama oranı (ulaşılan gözlem noktaları), görülen arazi oranı (10 m sensör yarıçapı varsayımıyla), tam başarı oranı, görev süresi, formasyon hatası, en küçük İHA arası mesafe ve çarpışma sayısı, mesaj sayısı, boşa ziyaret, boşta bekleme. 410 koşunun hiçbirinde çarpışma yaşanmamıştır.

8 deneyin sonuç grafikleri (`exp1_scalability.png` – `exp8_formation_adaptation.png`), görülen arazi haritası (`exp2_area_map.png`) ve özet veri tablosu (`experiment_summary.csv`) `results/` klasörüne, sayısal analizler ise `docs/report.md` dosyasına eklenmiştir.

## 10. Yol Haritası ve İlerleme Günlüğü

| Tarih | Yapılan Çalışma | Mevcut Durum / Sorun | Sonraki Adım |
|---|---|---|---|
| 2026-11-22 | Repository oluşturuldu, konu seçildi | — | Temel simülasyon iskeleti |
| 2026-12-19 | 3B simülasyon, Merkezi/CBBA görev dağıtımı, Consensus formasyon, APF çarpışma önleme, 5 deney grafiği ve proje raporu tamamlandı | Formasyon modunda çarpışma; CBBA ortak listeden global bilgi kullanıyor | Gerçek dağıtık CBBA ve formasyon düzeltmesi |
| 2026-12-21 | Gerçek dağıtık CBBA (yerel bilgi tablosu, komşu mesajlaşması, zaman aşımıyla arıza tespiti); Macar algoritmasıyla formasyon yer ataması (çarpışma 0); alt grup kopması senaryosu (Deney 6); merkezi mimaride menzil kısıtı; tüm deneyler 10 tekrarla; rapor güncellendi | Gecikme formasyonu belirgin şekilde yavaşlatıyor | CV'lerin eklenmesi ve sunum hazırlığı |
| 2026-12-22 | Deney 7: iletişim bozulmasının CBBA görev paylaşımına etkisi ölçüldü | Gecikme görev paylaşımında iş tekrarına yol açıyor (20.5 boşa ziyaret) | Rapor düzeltmeleri, kod temizliği, sunum hazırlığı |
| 2026-12-24 | Deney 1'e merkezi mimari eklendi; Deney 8: formasyonun İHA sayısına ve İHA kaybına uyumu ölçüldü; canlı simülasyonda iletişim kopması görselleştirildi; 3B simülasyon ekran görüntüleri `README.md` dosyasına eklendi | 10 İHA'lı V, alan sınırında bozuluyor (1.07 m hata) | Rapor düzeltmeleri, CV'lerin eklenmesi ve sunum hazırlığı |
| 2026-12-26 | Raporda gecikme yorumu ve model kısıtları düzeltildi; görsel açıklamaları düzeltildi; kullanılmayan kod temizlendi (deney sonuçları değişmedi); Deney 2'ye arazi taraması ölçümü eklendi; sunum için düğmeli arayüz (`simulation/ui.py`) yazıldı | Kod, deneyler ve rapor tamam | CV'lerin eklenmesi ve sunum hazırlığı |

## 11. Kaynaklar

1. Olfati-Saber, R., Fax, J. A., Murray, R. M. — "Consensus and Cooperation in Networked Multi-Agent Systems", Proceedings of the IEEE, 2007.
2. Olfati-Saber, R., Murray, R. M. — "Consensus Problems in Networks of Agents with Switching Topology and Time-Delays", IEEE Transactions on Automatic Control, 2004.
3. Jadbabaie, A., Lin, J., Morse, A. S. — "Coordination of Groups of Mobile Autonomous Agents Using Nearest Neighbor Rules", IEEE Transactions on Automatic Control, 2003.
4. Choi, H.-L., Brunet, L., How, J. P. — "Consensus-Based Decentralized Auctions for Robust Task Allocation", IEEE Transactions on Robotics, 2009.
5. Kuhn, H. W. — "The Hungarian Method for the Assignment Problem", Naval Research Logistics Quarterly, 1955.
6. Reynolds, C. W. — "Flocks, Herds, and Schools: A Distributed Behavioral Model", SIGGRAPH, 1987.

## Klasör Düzeni

```
README.md        Proje tanıtımı, simülasyon görselleri ve takip
src/             Kaynak kodlar (uav, communication, task_allocation, formation, simulator)
simulation/      Düğmeli arayüz (ui.py), komut satırı simülasyonu (run.py), 3B çizim (view.py) ve otomatik deneyler (experiments.py)
docs/            Proje raporu ve mimari diyagram (report.md)
results/         8 deneyin grafikleri (.png) ve özet tablo (experiment_summary.csv)
cv/              Tüm grup üyelerinin CV'leri
requirements.txt Yazılım bağımlılıkları
assets/          3B simülasyon ekran görüntüleri (.png)
references/      Araştırma kaynakları ve kaynakça özeti (references.md)
```
