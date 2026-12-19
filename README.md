# Cooperative UAV Swarm with Distributed Task Allocation and Formation Control

**Ders:** Robot Tasarım ve Uygulamaları (2026–2027)
**Konu No:** 21 — Multi-UAV Coordination
**Grup ID:** G__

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

## 3. Kullanılacak Yöntemler ve Algoritmalar

- **Görev dağıtımı:** Auction tabanlı yöntemler / CBBA (Consensus-Based Bundle Algorithm) ve karşılaştırma için Merkezi (Centralized) mimari
- **Formasyon kontrolü:** Consensus tabanlı formasyon kontrolü (V, çizgi, daire), lider-takipçi yaklaşımı
- **Çarpışma önleme:** Yapay potansiyel alanlar (APF) / ayrılma (separation) kuralı
- **İletişim modeli:** Menzil tabanlı iletişim grafiği (NetworkX), mesaj gecikmesi ve kaybı
- **Hata toleransı:** Araç veya lider kaybında görevlerin serbest bırakılıp kalan İHA'lara yeniden dağıtılması

## 4. Yöntem Seçim Gerekçeleri ve Alternatifler

Merkezi yaklaşımda tüm İHA'lar tek bir koordinatöre bağımlıdır; koordinatörün devre dışı kalması tek hata noktası (Single Point of Failure) oluşturarak yeni görev atamalarını durdurur ve deneylerimizde kapsama oranını %58.3'te kilitler. Dağıtık CBBA/Auction görev paylaşımı ve consensus tabanlı formasyon kontrolü yalnızca yerel komşu iletişimi gerektirdiği için hem iletişim yükünü %43 azaltır hem de lider veya çoklu araç kaybında %100 görev tamamlanma oranı sağlar. Çarpışma önleme için yüksek hesaplama maliyetli optimizasyon yöntemleri (MPC, RRT*) yerine gerçek zamanlı tepki veren Yapay Potansiyel Alanlar (APF) ayrılma kuralı tercih edilmiştir. Ayrıntılı karşılaştırma tablosu ve matematiksel model `docs/report.md` dosyasındadır.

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
git clone [https://github.com/Efecancirak/cooperative-uav-swarm.git](https://github.com/Efecancirak/cooperative-uav-swarm.git)
cd cooperative-uav-swarm
pip install -r requirements.txt
python simulation/run.py           # Canlı 3B simülasyon (lider arızası senaryosu dahil)
python simulation/experiments.py   # 5 deneyi otomatik çalıştırır, results/ altına grafik ve CSV üretir
```

## 8. Testler, Deneyler ve Metrikler

| Deney | Değişken | Metrikler |
|---|---|---|
| Ölçeklenebilirlik | İHA sayısı (3, 5, 10, 20) | Görev süresi, mesaj sayısı |
| Formasyon vs. hızlı tarama | Tarama modu | Kapsama oranı, süre, formasyon hatası |
| Merkezi vs. dağıtık | Kontrol mimarisi | İletişim yükü, hata toleransı |
| Araç / lider kaybı | Arıza zamanı ve çoklu arıza | Görev tamamlanma oranı, süre |
| İletişim kopması / gecikme | Menzil, gecikme, kayıp oranı | Formasyon hatası, kapsama |

Metrikler: alan kapsama oranı, görev tamamlanma süresi, formasyon hatası, minimum araçlar arası mesafe / çarpışma sayısı, mesaj sayısı.

5 deneyin tamamına ait sonuç grafikleri (`exp1_scalability.png` – `exp5_comm_degradation.png`) ve özet veri tablosu (`experiment_summary.csv`) `results/` klasörüne, sayısal analizler ise `docs/report.md` dosyasına eklenmiştir.

## 9. Yol Haritası ve İlerleme Günlüğü

| Tarih | Yapılan Çalışma | Mevcut Durum / Sorun | Sonraki Adım |
|---|---|---|---|
| 2026-11-22 | Repository oluşturuldu, konu seçildi | — | Temel simülasyon iskeleti |
| 2026-12-19 | 3B simülasyon, Merkezi/CBBA görev dağıtımı, Consensus formasyon, APF çarpışma önleme, 5 deney grafiği ve proje raporu tamamlandı | — | CV'lerin eklenmesi ve sunum hazırlığı |

## 10. Kaynaklar

_(Ayrıntılı kaynaklar `references/` klasöründe.)_

1. Olfati-Saber, R., Fax, J. A., Murray, R. M. — "Consensus and Cooperation in Networked Multi-Agent Systems", Proceedings of the IEEE, 2007.
2. Choi, H.-L., Brunet, L., How, J. P. — "Consensus-Based Decentralized Auctions for Robust Task Allocation", IEEE Transactions on Robotics, 2009.
3. Reynolds, C. W. — "Flocks, Herds, and Schools: A Distributed Behavioral Model", SIGGRAPH, 1987.

## Klasör Düzeni

```
README.md        Proje tanıtımı ve takip
src/             Kaynak kodlar (uav, communication, task_allocation, formation, simulator)
simulation/      Çalışan 3B simülasyon (run.py) ve otomatik deneyler (experiments.py)
docs/            Proje raporu ve mimari diyagram (report.md)
results/         5 deney grafiği (.png) ve özet tablo (experiment_summary.csv)
cv/              Tüm grup üyelerinin CV'leri
requirements.txt Yazılım bağımlılıkları
assets/          Görseller ve veri kaynakları
references/      Araştırma kaynakları ve referanslar
```