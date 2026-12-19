# Proje 21: Dağıtık Görev Dağıtımı ve Formasyon Kontrolü ile İşbirlikçi İHA Sürüsü

**Ders:** Robot Tasarım ve Uygulamaları (2026–2027)  
**Grup Üyeleri:** Efecan Çırak, Tolga Babacan, Meryem Kiremitçi, Şevval Tutaş

---

## 1. Problem Tanımı ve Amaç

Bu projede, geniş bir 3B arazi üzerindeki önceden tanımlanmış gözlem noktalarını tarayan çoklu İHA (UAV) sürüsünün otonom koordinasyonu ele alınmıştır. Sistemin temel gereksinimleri şunlardır:

1. **Dağıtık Görev Paylaşımı:** Gözlem noktalarının tek bir merkeze bağımlı olmadan İHA'lar arasında çatışmasız paylaşılması.
2. **Formasyon Kontrolü:** Sürünün belirli bir geometrik düzeni (V, çizgi, daire) komşu etkileşimleriyle koruyarak hareket etmesi.
3. **Çarpışma Önleme:** İHA'lar arasında güvenli minimum mesafenin korunması.
4. **İletişim Kısıtları Altında Dayanıklılık:** Sınırlı iletişim menzili, paket kaybı ve mesaj gecikmesi altında görevin sürdürülebilmesi.
5. **Hata Toleransı:** Lider dahil bir veya birden fazla İHA devre dışı kaldığında görevin kesintiye uğramadan kalan ajanlara devredilmesi.

---

## 2. Sistem Mimarisi

Sistem, her simülasyon adımında ($\Delta t = 0.25\,\text{s}$) algılama, iletişim grafiği güncelleme, görev dağıtımı, hareket kontrolü ve metrik kaydı aşamalarını sırayla yürüten modüler bir yapıya sahiptir:

```mermaid
flowchart LR
    A[Durum & Konum<br/>src/uav.py] --> B[İletişim Grafiği<br/>Menzil / Kayıp / Gecikme<br/>src/communication.py]
    B --> C[Görev Dağıtımı<br/>Merkezi / Dağıtık CBBA<br/>src/task_allocation.py]
    C --> D[Kontrol Yasası<br/>Consensus Formasyon + APF<br/>src/formation.py]
    D --> E[Kinematik Güncelleme &<br/>Metrik Kaydı<br/>src/simulator.py]
    E --> F[3B Canlı Görselleştirme &<br/>Deney Grafikleri<br/>simulation/]
    E -.-> A
```

---

## 3. Kullanılan Yöntemler ve Matematiksel Model

### 3.1. İletişim Modeli (Graf Teorisi)
Aktif İHA kümesi $V$ olmak üzere, iki İHA ($i, j \in V$) arasındaki Öklid mesafesi $d_{ij} = \Vert{}\mathbf{p}_i - \mathbf{p}_j\Vert{} \le R_{\text{comm}}$ koşulunu sağlıyorsa ve paket kaybı olasılığı $p_{\text{loss}}$ aşılmazsa iletişim grafiği $G = (V, E)$ üzerinde bir kenar $(i, j) \in E$ oluşturulur. Mesaj gecikmesi, her İHA'nın konum geçmişinin $k$ adım geriden okunmasıyla ($\mathbf{p}_j(t - k\Delta t)$) modellenir.

### 3.2. Görev Dağıtımı: Merkezi vs. Dağıtık (CBBA / Auction)
* **Merkezi Mimari:** Tüm aktif İHA'lar konum bilgisini tek bir koordinatöre (lider/yer istasyonu) iletir; koordinatör global en kısa mesafe eşleştirmesiyle görevleri atar. Her adımda $2N$ mesaj üretir ve koordinatör devre dışı kaldığında **tek hata noktası (Single Point of Failure)** nedeniyle yeni görev ataması durur.
* **Dağıtık CBBA / Auction Mimarisi:** İletişim grafiğindeki her bağlı alt bileşen (connected component) kendi içinde iki fazlı uzlaşma yürütür:
  1. *Teklif (Bid) Fazı:* Her boşta İHA, müsait görevler için mesafeye bağlı skor hesaplar: $S_{ij} = 100 \cdot e^{-0.025 \Vert{}\mathbf{p}_i - \mathbf{g}_j\Vert{}}$.
  2. *Uzlaşma (Consensus) Fazı:* Komşular arası teklif paylaşımıyla en yüksek skoru veren İHA görevi alır. Bir İHA arızalandığında üzerine atanmış tamamlanmamış görevler otomatik serbest bırakılır.

### 3.3. Consensus Formasyon Kontrolü ve Çarpışma Önleme
Her İHA'nın istenen hız vektörü üç bileşenin toplamıdır:

$$\mathbf{v}_i = \mathbf{v}_{i,\text{goal}} + \mathbf{v}_{i,\text{form}} + \mathbf{v}_{i,\text{sep}}$$

* **Hedef Çekim Kuvveti ($\mathbf{v}_{i,\text{goal}}$):** İHA'yı atanmış görev noktasına veya formasyon hedef ofsetine yönlendirir.
* **Consensus Formasyon Terimi ($\mathbf{v}_{i,\text{form}}$):** Komşu kümesi $\mathcal{N}_i$ ve formasyon ofsetleri $\boldsymbol{\delta}_i$ kullanılarak (gecikmeli komşu konumuyla):
  $$\mathbf{v}_{i,\text{form}} = \frac{k_{\text{form}}}{\vert{}\mathcal{N}_i\vert{}} \sum_{j \in \mathcal{N}_i} \big( (\mathbf{p}_j(t - k\Delta t) - \mathbf{p}_i(t)) - (\boldsymbol{\delta}_j - \boldsymbol{\delta}_i) \big)$$
* **Yapay Potansiyel Alan Çarpışma Önleme ($\mathbf{v}_{i,\text{sep}}$):** Güvenli mesafe $d_{\text{safe}} = 6.0\,\text{m}$ altına inildiğinde itme kuvveti uygulanır:
  $$\mathbf{v}_{i,\text{sep}} = \sum_{j \neq i,\, d_{ij} < d_{\text{safe}}} k_{\text{sep}} \frac{d_{\text{safe}} - d_{ij}}{\max(d_{ij}, 0.5)} \frac{\mathbf{p}_i - \mathbf{p}_j}{d_{ij}}$$

---

## 4. Yöntem Seçim Gerekçeleri ve Alternatiflerin Karşılaştırılması

| Kriter | Merkezi Kontrol | Dağıtık Kontrol (CBBA + Consensus) | Seçim Gerekçesi |
|---|---|---|---|
| **Hata Toleransı** | Düşük (Tek hata noktası) | Yüksek (Lider kaybında kesintisiz devam) | Görev sürekliliği için dağıtık yapı seçildi |
| **İletişim Altyapısı** | Tüm ajanlar merkeze ulaşmalı | Yalnızca yerel komşu haberleşmesi yeterli | Sınırlı menzilli sahalarda dağıtık yapı üstün |
| **Optimumluk** | Global optimuma çok yakın | Yerel/alt-optimum ama yüksek hızda yakınsama | Gerçek zamanlı ölçeklenebilirlik öncelikli |
| **Ölçeklenebilirlik** | Merkezde darboğaz oluşur | Alt-graf bazlı paralel işlem | İHA sayısı arttıkça sistem kilitlenmez |

**Çarpışma Önleme Alternatifleri:** Tam optimizasyon tabanlı (MPC / RRT*) yöntemler yüksek hesaplama maliyeti getirdiği için, çoklu İHA'larda gerçek zamanlı $O(N)$ tepki verebilen **Yapay Potansiyel Alanlar (APF) / Ayrılma Kuralı** tercih edilmiştir.

---

## 5. Deneysel Sonuçlar ve Analiz

Tüm deneyler 100×100×40 m boyutlarında 3B ortamda, $\Delta t = 0.25\,\text{s}$, $v_{\max} = 8.0\,\text{m/s}$, $d_{\text{safe}} = 6.0\,\text{m}$ parametreleriyle koşturulmuştur. **Tüm deney senaryolarında çarpışma sayısı 0 olarak gerçekleşmiştir.**

### 5.1. Deney 1 — Ölçeklenebilirlik (3, 5, 10, 20 İHA — 15 Görev)

| İHA Sayısı | Görev Süresi (s) | Kapsama (%) | Ort. Formasyon Hatası (m) | Toplam Mesaj |
|---:|---:|---:|---:|---:|
| 3 | 18.8 | 100.0 | 28.15 | 220 |
| 5 | 18.0 | 100.0 | 23.57 | 784 |
| 10 | 13.5 | 100.0 | 30.90 | 2421 |
| 20 | 13.2 | 100.0 | 77.05 | 8157 |

![Ölçeklenebilirlik](../results/exp1_scalability.png)

**Yorum:** İHA sayısı 3'ten 10'a çıkarıldığında görev süresi %28.2 azalmıştır. 10'dan 20'ye çıkıldığında alan sabit olduğu için süre kazancı doyuma ulaşmış (13.5s → 13.2s), ancak komşu çiftlerinin artmasıyla iletişim yükü $O(N^2)$ eğilimiyle 8157 mesaja yükselmiştir.

### 5.2. Deney 2 — Formasyon vs. Hızlı Tarama (6 İHA, 12 Görev)

| Mod | Görev Süresi (s) | Kapsama (%) | Ort. Formasyon Hatası (m) | Toplam Mesaj |
|---|---:|---:|---:|---:|
| Hızlı Tarama (`fast_scan`) | 19.8 | 100.0 | 29.71 | 1171 |
| V-Formasyonu (`formation`) | 37.8 | 100.0 | 0.81 | 2280 |

![Formasyon vs Hızlı Tarama](../results/exp2_formation_vs_fast_scan.png)

**Yorum:** Hızlı tarama modu görevleri paralel dağıttığı için yaklaşık 2 kat daha hızlıdır (19.8s vs 37.8s). Buna karşılık consensus formasyon modu, tüm sürüyü **0.81 m** ortalama formasyon hatasıyla sıkı bir V-düzeninde tutarak haberleşme kopmasını önler.

### 5.3. Deney 3 — Merkezi vs. Dağıtık Mimari (6 İHA, 12 Görev)

| Senaryo | Görev Süresi (s) | Kapsama (%) | Toplam Mesaj |
|---|---:|---:|---:|
| Merkezi (Arızasız) | 19.8 | 100.0 | 2060 |
| Dağıtık (Arızasız) | 19.8 | 100.0 | 1171 |
| Merkezi (Lider Arızası — Adım 25) | 87.5 (Zaman aşımı) | 58.3 | 3616 |
| Dağıtık (Lider Arızası — Adım 25) | 19.5 | 100.0 | 918 |

![Merkezi vs Dağıtık](../results/exp3_centralized_vs_distributed.png)

**Yorum:** Arızasız durumda her iki mimari de aynı sürede %100 kapsama sağlamış, ancak dağıtık yapı yerel haberleşme sayesinde %43 daha az mesaj üretmiştir. 25. adımda lider arızalandığında merkezi sistem yeni görev atayamadığı için %58.3 kapsamada kilitlenmiş; dağıtık sistem ise görevleri kalan İHA'lara devrederek 19.5 saniyede %100 kapsamaya ulaşmıştır.

### 5.4. Deney 4 — Araç ve Lider Kaybı Hata Toleransı (6 İHA, 12 Görev)

| Arıza Senaryosu | Görev Süresi (s) | Kapsama (%) | Toplam Mesaj |
|---|---:|---:|---:|
| Arıza Yok | 19.8 | 100.0 | 1171 |
| Lider Arızası (Adım 25) | 19.5 | 100.0 | 918 |
| Lider Arızası (Adım 70) | 19.8 | 100.0 | 1151 |
| Çoklu Arıza (U0 Adım 25 + U1 Adım 50) | 16.5 | 100.0 | 747 |

![Hata Toleransı](../results/exp4_fault_tolerance.png)

**Yorum:** Erken/geç lider kaybında ve iki İHA'nın art arda devre dışı kalmasında dahi dağıtık görev serbest bırakma ve yeniden ihale mekanizması %100 görev tamamlanma oranı sağlamıştır. Çoklu arızada sürenin 16.5s'ye düşmesi, serbest kalan görevlerin kalan aktif İHA'ların o anki konumlarına göre daha kısa yerel rotalarla eşleşmesinden kaynaklanmaktadır.

### 5.5. Deney 5 — İletişim Bozulması (Menzil, Paket Kaybı, Gecikme — Formasyon Modu)

| İletişim Koşulu | Görev Süresi (s) | Kapsama (%) | Ort. Formasyon Hatası (m) | Toplam Mesaj |
|---|---:|---:|---:|---:|
| İdeal (R=60m, Kayıp=%0, Gecikme=0) | 37.8 | 100.0 | 0.81 | 2280 |
| Kısa Menzil (R=20m) | 37.5 | 100.0 | 0.92 | 1403 |
| Paket Kaybı (%40) | 37.8 | 100.0 | 0.86 | 2280 |
| Gecikme (8 Adım = 2.0s) | 87.5 | 83.3 | 0.41 | 5265 |
| Ağır Bozulma (R=25m, %40, 8 Adım) | 87.5 | 83.3 | 0.78 | 3939 |

![İletişim Bozulması](../results/exp5_comm_degradation.png)

**Yorum:** Kısa menzil ve %40 paket kaybı altında consensus terimi formasyon hatasını 1 metrenin altında (0.86–0.92 m) tutmayı başarmıştır. Ancak 8 adımlık (2.0 s) yüksek iletişim gecikmesi ve ağır bozulma koşullarında komşuların eski konumlarının kullanılması hedefler etrafında salınım ve yavaşlama yaratmış; bu nedenle her iki senaryoda da kapsama oranı %83.3'te kalmıştır.

---

## 6. Sonuç ve Gelecek Çalışmalar

Geliştirilen 3B çoklu İHA simülasyonu, dağıtık görev paylaşımı ve consensus tabanlı formasyon kontrolünün merkezi mimarilere kıyasla özellikle arıza durumlarında belirgin üstünlük sağladığını sayısal olarak doğrulamıştır. Gelecek çalışmalarda rüzgâr bozucu etkileri, batarya kısıtı ve `gym-pybullet-drones` tabanlı 6-DOF dinamik doğrulama eklenebilir.

## 7. Kaynaklar

1. Olfati-Saber, R., Fax, J. A., & Murray, R. M. (2007). *Consensus and Cooperation in Networked Multi-Agent Systems*. Proceedings of the IEEE, 95(1), 215–233.
2. Choi, H.-L., Brunet, L., & How, J. P. (2009). *Consensus-Based Decentralized Auctions for Robust Task Allocation*. IEEE Transactions on Robotics, 25(4), 912–926.
3. Reynolds, C. W. (1987). *Flocks, Herds, and Schools: A Distributed Behavioral Model*. ACM SIGGRAPH, 21(4), 25–34.