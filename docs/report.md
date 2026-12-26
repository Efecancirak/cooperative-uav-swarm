# Proje 21: Dağıtık Görev Dağıtımı ve Formasyon Kontrolü ile İşbirlikçi İHA Sürüsü

**Ders:** Robot Tasarım ve Uygulamaları (2026–2027)  
**Grup Üyeleri:** Efecan Çırak, Tolga Babacan, Meryem Kiremitçi, Şevval Tutaş

---

## 1. Problem Tanımı ve Amaç

Bu projede, geniş bir 3B arazi üzerindeki önceden tanımlanmış gözlem noktalarını tarayan çoklu İHA (UAV) sürüsünün otonom koordinasyonu ele alınmıştır. Sistemin temel gereksinimleri şunlardır:

1. **Dağıtık Görev Paylaşımı:** Gözlem noktalarının tek bir merkeze bağımlı olmadan, yalnızca komşular arası mesajlaşmayla İHA'lar arasında paylaşılması.
2. **Formasyon Kontrolü:** Sürünün belirli bir geometrik düzeni (V, çizgi, daire) komşu etkileşimleriyle koruyarak hareket etmesi.
3. **Çarpışma Önleme:** İHA'lar arasında güvenli minimum mesafenin korunması.
4. **İletişim Kısıtları Altında Dayanıklılık:** Sınırlı iletişim menzili, paket kaybı, mesaj gecikmesi ve alt grupların ağdan kopması altında görevin sürdürülebilmesi.
5. **Hata Toleransı:** Lider dahil bir veya birden fazla İHA devre dışı kaldığında görevin kesintiye uğramadan kalan ajanlara devredilmesi.

---

## 2. Sistem Mimarisi

Sistem, her simülasyon adımında ($\Delta t = 0.25\,\text{s}$) olay işleme, iletişim grafiği güncelleme, görev dağıtımı, hareket kontrolü ve metrik kaydı aşamalarını sırayla yürüten modüler bir yapıya sahiptir:

```mermaid
flowchart LR
    A[Durum & Konum<br/>src/uav.py] --> B[İletişim Grafiği<br/>Menzil / Kayıp / Gecikme / Kopma<br/>src/communication.py]
    B --> C[Görev Dağıtımı<br/>Merkezi / Dağıtık CBBA<br/>src/task_allocation.py]
    C --> D[Kontrol Yasası<br/>Formasyon Yer Ataması + Consensus + APF<br/>src/formation.py]
    D --> E[Kinematik Güncelleme &<br/>Metrik Kaydı<br/>src/simulator.py]
    E --> F[3B Canlı Görselleştirme &<br/>Deney Grafikleri<br/>simulation/]
    E -.-> A
```

| Modül | Sorumluluk |
|---|---|
| `src/uav.py` | İHA durumu (konum, hız, aktiflik), hız sınırlaması ve kinematik güncelleme |
| `src/communication.py` | Menzil tabanlı iletişim grafiği, paket kaybı, gecikme geçmişi, alt grup kopması |
| `src/task_allocation.py` | Merkezi atama ve dağıtık CBBA; her İHA için yerel bilgi tablosu |
| `src/formation.py` | Formasyon ofsetleri, Macar algoritmasıyla yer ataması, consensus + APF kontrol yasası |
| `src/simulator.py` | Simülasyon döngüsü, arıza/kopma olayları, metrikler |
| `simulation/ui.py` | Düğmeli arayüz: hazır senaryolar, uçuş sırasında İHA düşürme ve iletişimi koparma |
| `simulation/run.py` | Komut satırından canlı 3B animasyon |
| `simulation/view.py` | Arayüz ile `run.py`'nin ortak 3B çizimi ve uyarı yazıları |
| `simulation/experiments.py` | 8 deneyin her birini 10 tekrarla otomatik koşturma, grafik ve CSV üretimi |

---

## 3. Kullanılan Yöntemler ve Matematiksel Model

### 3.1. İletişim Modeli (Graf Teorisi)

Aktif İHA kümesi $V$ olmak üzere, iki İHA ($i, j \in V$) arasındaki Öklid mesafesi $d_{ij} = \Vert\mathbf{p}_i - \mathbf{p}_j\Vert \le R_{\text{comm}}$ koşulunu sağlıyorsa ve o adımda paket kaybı (olasılık $p_{\text{loss}}$) yaşanmazsa iletişim grafiği $G(t) = (V, E(t))$ üzerinde bir kenar $(i, j) \in E(t)$ oluşur. Böylece grafik her adımda değişen (anahtarlamalı, *switching*) bir topolojiye sahiptir.

- **Gecikme:** Komşudan alınan bilgi (konum ve görev tablosu) $k$ adım öncesine aittir: $\mathbf{p}_j(t - k\Delta t)$.
- **Alt grup kopması:** Belirli bir zaman aralığında seçilen İHA kümesi $S \subset V$ ile $V \setminus S$ arasındaki tüm kenarlar kaldırılır (dağ/bina arkasında kalma veya bölgesel sinyal karıştırma modeli). Aralık bitince bağlantılar menzile göre yeniden kurulur.

### 3.2. Görev Dağıtımı

#### Merkezi Mimari
Koordinatör (başlangıç lideri UAV-0), kendisine iletişim grafiği üzerinden (çok atlamalı olarak) ulaşabilen İHA'lardan durum bilgisi alır ve boştaki İHA'lara en yakın görevleri atar. Model şu kısıtları içerir:

- Merkezle bağlantısı olmayan İHA yeni komut alamaz.
- Merkez bir görevin tamamlandığını, ancak görevi yapan İHA kendisine ulaşabildiğinde öğrenir.
- Merkez uzun süre ($T_{\text{stale}}$) haber alamadığı İHA'nın görevini boşa çıkarır; arızalı ile yalnızca kopmuş İHA'yı ayırt edemez.
- Koordinatör devre dışı kalırsa yeni atama yapılamaz (**tek hata noktası**).

#### Dağıtık CBBA (Tek Görevli Sürüm, CBAA)
Choi, Brunet ve How (2009) tarafından önerilen konsensüs tabanlı açık artırma yöntemi uygulanmıştır. Her İHA $i$ yalnızca **kendi yerel bilgi tablosunu** tutar:

| Alan | Anlamı |
|---|---|
| $y_i[j]$ | Görev $j$ için bildiği en yüksek teklif |
| $z_i[j]$ | Görev $j$'nin bildiği kazananı |
| $C_i$ | Tamamlandığını bildiği görevler |
| $s_i[k]$ | İHA $k$'dan en son haber aldığı adım (zaman damgası) |

Her adımda şu fazlar yürütülür:

1. **Konsensüs fazı:** İHA, iletişim grafiğindeki komşularının tablolarını (gecikme uygulanmış haliyle) alır. Zaman damgaları en yeni değerle, tamamlanan görevler birleşimle, teklifler "en yüksek teklif kazanır (eşitlikte küçük ID)" kuralıyla birleştirilir.
2. **Temizlik:** Tamamlandığı bilinen görevler ile $T_{\text{stale}}$ süresince haber alınamayan İHA'ların teklifleri silinir. Bu mekanizma arızalı İHA'nın görevinin serbest kalmasını sağlar. $T_{\text{stale}} = 20 + 3k$ adımdır; gecikme arttıkça bilgiler geç ulaştığı için süre uzatılır.
3. **Görev kontrolü:** Başka bir İHA daha yüksek teklifle görevi aldıysa İHA görevi bırakır. Görevini koruyorsa, hedefe yaklaştıkça artan güncel skoru teklifine yansıtır. Teklif yalnızca arttığı için konsensüs bozulmaz.
4. **Teklif (auction) fazı:** Boştaki İHA, teklifi bilinen en yüksek teklifi geçen görevler arasından en iyisine teklif verir. Skor fonksiyonu:
   $$S_{ij} = 100 \cdot e^{-0.025\,\Vert\mathbf{p}_i - \mathbf{g}_j\Vert}$$
   Neredeyse eşit iki İHA'nın görevi sürekli el değiştirmesini önlemek için başka bir İHA'nın görevini almak $S_{ij} > y_i[j] + \epsilon$ ($\epsilon = 2$) koşuluna bağlanmış, ayrıca az önce kaybedilen göreve aynı adımda tekrar teklif verilmesi engellenmiştir.

Bu yapıda hiçbir İHA global duruma bakmaz. Bağlantısı kopan bir alt grup diğer grubun kararlarını göremez; bu yüzden kopma sırasında aynı göreve iki İHA gidebilir. Bağlantı geri geldiğinde konsensüs fazı çatışmayı çözer ve düşük teklifli İHA görevi bırakır.

### 3.3. Formasyon Kontrolü ve Çarpışma Önleme

#### Formasyon Yer Ataması (Macar Algoritması)
Formasyondaki $N$ yere ($\boldsymbol{\delta}_1 \dots \boldsymbol{\delta}_N$) İHA'ların atanması, toplam kareli mesafeyi en küçükleyen atama problemi olarak çözülür:

$$\pi^* = \arg\min_{\pi} \sum_{i} \Vert \mathbf{p}_i - (\mathbf{a} + \boldsymbol{\delta}_{\pi(i)}) \Vert^2$$

Bu problem Macar algoritmasıyla (Kuhn, 1955) $O(N^3)$ sürede çözülür. Kareli maliyetle yapılan optimal atamada İHA'ların düz çizgi rotaları birbirini kesmez; bu da formasyona geçişte oluşan çarpışmaları önler. Atama, aktif İHA kümesi değiştiğinde (ör. arıza) yeniden hesaplanır. Önceki sürümde İHA'lar yerlere ID sırasıyla yerleştiriliyordu ve bu, formasyon modunda çarpışmalara yol açıyordu (bkz. Bölüm 5.9).

#### Kontrol Yasası
Her İHA'nın istenen hız vektörü üç bileşenin toplamıdır:

$$\mathbf{v}_i = \mathbf{v}_{i,\text{goal}} + \mathbf{v}_{i,\text{form}} + \mathbf{v}_{i,\text{sep}}$$

- **Hedef çekim kuvveti ($\mathbf{v}_{i,\text{goal}}$):** İHA'yı atanmış görev noktasına veya formasyondaki yerine yönlendirir ($k_{\text{goal}} = 0.85$, en fazla $6.5\,\text{m/s}$).
- **Konsensüs formasyon terimi ($\mathbf{v}_{i,\text{form}}$):** Komşu kümesi $\mathcal{N}_i$ ve atanmış ofsetler kullanılarak (gecikmeli komşu konumuyla):
  $$\mathbf{v}_{i,\text{form}} = \frac{k_{\text{form}}}{\vert\mathcal{N}_i\vert} \sum_{j \in \mathcal{N}_i} \big( (\mathbf{p}_j(t - k\Delta t) - \mathbf{p}_i(t)) - (\boldsymbol{\delta}_j - \boldsymbol{\delta}_i) \big)$$
- **Yapay potansiyel alan ile çarpışma önleme ($\mathbf{v}_{i,\text{sep}}$):** Güvenli mesafe $d_{\text{safe}} = 6.0\,\text{m}$ altına inildiğinde itme kuvveti uygulanır:
  $$\mathbf{v}_{i,\text{sep}} = \sum_{j \neq i,\, d_{ij} < d_{\text{safe}}} k_{\text{sep}} \frac{d_{\text{safe}} - d_{ij}}{\max(d_{ij}, 0.5)} \frac{\mathbf{p}_i - \mathbf{p}_j}{d_{ij}}$$

Toplam hız $v_{\max} = 8.0\,\text{m/s}$ ile sınırlanır.

### 3.4. Değerlendirme Metrikleri ve Gerekçeleri

| Metrik | Tanım | Neden seçildi |
|---|---|---|
| **Görev kapsama (%)** | Tamamlanan gözlem noktası / toplam gözlem noktası (tablolarda "Kapsama") | Gözlem bölgelerinden bilgi toplama hedefini doğrudan ölçer |
| **Görülen arazi (%)** | Uçuş boyunca en az bir İHA'nın yatayda 10 m'den yakın geçtiği alan / toplam alan | Geniş araziyi tarama başarısını ölçer; bütün gözlem noktalarına ulaşmak, arazinin tamamının görüldüğü anlamına gelmez |
| **Tam başarı oranı (%)** | 10 tekrardan kaçında görevlerin tamamının bittiği | Ortalamanın gizleyebileceği başarısız koşuları görünür kılar |
| **Görev süresi (s)** | Son görev tamamlanana kadar geçen süre (üst sınır 87.5 s) | Verimliliği ölçer |
| **Çarpışma sayısı** | Herhangi iki İHA arası mesafenin $2\,\text{m}$ altına indiği durum sayısı | Güvenlik için mutlak gereksinim |
| **En küçük İHA arası mesafe (m)** | Tüm koşulardaki en kötü durum | Çarpışma *riskini* ölçer: çarpışma olmasa bile güvenlik payının ne kadar daraldığını gösterir |
| **Formasyon hatası (m)** | Her İHA'nın formasyon başına göre gerçek ve istenen bağıl konumu arasındaki farkın ortalaması | Formasyonun ne kadar korunduğunu ölçer; yalnızca formasyon modunda anlamlıdır |
| **Toplam mesaj** | Komşu durum paylaşımı + CBBA tabloları (dağıtık) veya merkez telemetri/komutları (merkezi) | İletişim yükünü ölçer |
| **Boşa ziyaret** | İHA'nın, başkasının zaten tamamladığı göreve gitmesi | Bilgi eksikliğinden doğan iş tekrarını ölçer |
| **Boşta bekleme (İHA·s)** | Görev varken atamasız kalan İHA süresi | Kullanılamayan kapasiteyi ölçer |

Her senaryo 10 farklı rastgele görev yerleşimiyle (seed 0–9) koşturulmuş, tablolarda **ortalama ± standart sapma** verilmiştir.

---

## 4. Yöntem Seçim Gerekçeleri ve Alternatiflerin Karşılaştırılması

| Kriter | Merkezi Kontrol | Dağıtık Kontrol (CBBA + Konsensüs) | Değerlendirme |
|---|---|---|---|
| **Hata toleransı** | Düşük (tek hata noktası) | Yüksek (lider kaybında kesintisiz devam) | Lider arızasında merkezi %65, dağıtık %100 kapsama (Deney 3) |
| **İletişim yükü** | Düşük: yalnızca merkezle telemetri/komut | Yüksek: her komşuya her adımda tablo | Arızasız durumda dağıtık yaklaşık %43 daha fazla mesaj üretti (Deney 3) |
| **İletişim altyapısı** | Tüm İHA'lar merkeze (çok atlamalı) ulaşmalı | Yalnızca yerel komşu haberleşmesi yeterli | Kopmada merkezi tarafta kopan grup boşta kaldı (Deney 6) |
| **Bilgi tutarlılığı** | Tek karar noktası, iş tekrarı az | Kopma sırasında iş tekrarı olabilir | Kalıcı kopmada dağıtık 8.7, merkezi 2.8 boşa ziyaret (Deney 6) |
| **Ölçeklenebilirlik** | Mesaj yükü daha yavaş artar; büyük sürüde görev süresi biraz daha uzun | Büyük sürüde daha hızlı; mesaj sayısı yoğun ağda hızla artar | 20 İHA'da dağıtık 10.7 s ve 19.983 mesaj, merkezi 12.3 s ve 8.845 mesaj (Deney 1) |

**Seçim:** Görev sürekliliği ve kopmalara dayanıklılık öncelikli olduğu için dağıtık mimari ana yöntem olarak seçilmiştir. Bunun bedeli daha yüksek iletişim yükü ve kopma sırasında iş tekrarıdır.

**Çarpışma önleme alternatifleri:** Optimizasyon tabanlı yöntemler (MPC, RRT*) yüksek hesaplama maliyeti getirdiği için, her İHA'da yalnızca yakın komşulara bakarak gerçek zamanlı çalışabilen **yapay potansiyel alan (APF) / ayrılma kuralı** tercih edilmiştir. APF'nin bilinen zayıflığı (karşılıklı yaklaşan araçların geç fark edilmesi) formasyon geçişlerinde Macar algoritmasıyla yapılan yer atamasıyla telafi edilmiştir.

**Görev dağıtımı alternatifleri:** Tam CBBA, her İHA'ya birden fazla görevden oluşan bir paket (bundle) atar. Bu projede görev sayısı İHA sayısının yalnızca iki katı olduğu ve görevler dinamik olarak yeniden dağıtıldığı için tek görevli sürüm (CBAA) yeterli ve daha anlaşılır bulunmuştur.

---

## 5. Deneysel Sonuçlar ve Analiz

**Ortak parametreler:** 100×100×40 m 3B alan, $\Delta t = 0.25\,\text{s}$, $v_{\max} = 8.0\,\text{m/s}$, $d_{\text{safe}} = 6.0\,\text{m}$, çarpışma eşiği $2\,\text{m}$, varsayılan iletişim menzili $R_{\text{comm}} = 45\,\text{m}$, en fazla 350 adım (87.5 s). Aksi belirtilmedikçe 6 İHA ve 12 gözlem noktası kullanılmıştır. Her satır 10 tekrarın ortalaması ± standart sapmasıdır.

**Genel güvenlik sonucu:** 8 deneydeki toplam 410 koşunun hiçbirinde çarpışma yaşanmamıştır. En kötü durumda iki İHA arasındaki mesafe 2.28 m'ye inmiştir (Deney 7, ağır bozulma). Bu değer 2 m'lik çarpışma eşiğinin üzerinde ama ona çok yakındır; 6 m'lik güvenli mesafenin ise oldukça altındadır. APF güvenlik bölgesine girişlere izin verip araçları ayırabilmektedir, ancak iletişim gecikmesi altında güvenlik payının belirgin şekilde daraldığı görülmektedir.

### 5.1. Deney 1: Ölçeklenebilirlik, Merkezi vs. Dağıtık (3, 5, 10, 20 İHA, 15 Görev)

| İHA Sayısı | Mimari | Görev Süresi (s) | Kapsama (%) | Toplam Mesaj | Boşta Bekleme (İHA·s) |
|---:|---|---:|---:|---:|---:|
| 3 | Dağıtık | 20.3 ± 2.4 | 100.0 | 661 ± 111 | 3.9 |
| 3 | Merkezi | 21.8 ± 3.3 | 100.0 | 739 ± 132 | 6.8 |
| 5 | Dağıtık | 17.0 ± 1.9 | 100.0 | 1879 ± 250 | 11.6 |
| 5 | Merkezi | 17.2 ± 2.2 | 100.0 | 1305 ± 176 | 12.7 |
| 10 | Dağıtık | 13.2 ± 1.0 | 100.0 | 6389 ± 455 | 31.8 |
| 10 | Merkezi | 14.6 ± 1.8 | 100.0 | 3468 ± 363 | 45.2 |
| 20 | Dağıtık | 10.7 ± 0.7 | 100.0 | 19983 ± 1081 | 111.9 |
| 20 | Merkezi | 12.3 ± 0.8 | 100.0 | 8845 ± 642 | 151.6 |

![Ölçeklenebilirlik](../results/exp1_scalability.png)

**Yorum:**

- **Görev süresi:** İki mimari de İHA sayısı arttıkça hızlanır, ancak kazanç giderek azalır. Dağıtık mimaride 3'ten 10 İHA'ya çıkmak süreyi %35, 10'dan 20'ye çıkmak yalnızca %19 kısaltır; çünkü 15 görevlik sabit iş yükünde İHA'ların bir kısmı görevsiz kalır. 3 ve 5 İHA'da iki mimari arasındaki fark standart sapmanın içindedir. 20 İHA'da ise dağıtık mimari yaklaşık %13 daha hızlıdır ve 10 senaryonun 10'unda da önde bitirmiştir.
- **Mesaj yükü:** Dağıtık mimaride mesaj sayısı yaklaşık $N^{1.8}$, merkezi mimaride yaklaşık $N^{1.3}$ ile artar. 20 İHA'da dağıtık mimari 2.3 kat daha fazla mesaj üretir. Dağıtık yapıda her İHA tablosunu bütün komşularına gönderir; sabit alanda sürü yoğunlaştıkça komşu sayısı da artar. Merkezi yapıda ise İHA başına bir telemetri ve bir komut mesajı eklenir.
- **Sonuç:** Dağıtık mimari süre açısından, merkezi mimari iletişim yükü açısından daha iyi ölçeklenir. Daha büyük sürülerde dağıtık mimarinin komşu sayısını sınırlayan (ör. en yakın $k$ komşu) bir iletişim politikasına ihtiyacı olacaktır.

**Sayım notu:** Konum paylaşımı mesajları her iki mimaride de sayılmıştır. Merkezi mimaride çok atlamalı bir komut, geçtiği ara İHA sayısından bağımsız olarak tek mesaj sayılır; bu nedenle merkezi mimarinin gerçek yükü burada verilenden yüksek olabilir. Merkezdeki hesaplama yükü ölçülmemiştir.

### 5.2. Deney 2: Formasyon vs. Hızlı Tarama (6 İHA, 12 Görev, Dağıtık)

| Mod | Görev Süresi (s) | Kapsama (%) | Görülen Arazi (%) | Ort. Formasyon Hatası (m) | En Küçük Mesafe (m) |
|---|---:|---:|---:|---:|---:|
| Hızlı Tarama | 15.1 ± 1.8 | 100.0 | 51.8 ± 6.2 | — | 4.63 |
| V-Formasyonu | 32.1 ± 5.0 | 100.0 | 69.1 ± 6.0 | 0.27 ± 0.04 | 5.89 |

![Formasyon vs Hızlı Tarama](../results/exp2_formation_vs_fast_scan.png)

![Görülen Arazi Haritası](../results/exp2_area_map.png)

**Yorum:** Hızlı tarama, görevleri paralel dağıttığı için formasyondan yaklaşık 2.1 kat daha hızlıdır. Formasyon modu ise sürüyü 0.27 m ortalama hatayla sıkı bir V düzeninde tutar ve İHA'lar arası mesafeyi daha düzenli korur (en kötü 5.89 m). Hızlı taramada sürü bilinçli olarak dağıldığı için formasyon hatası anlamlı değildir.

**Arazi taraması:** İki mod da bütün gözlem noktalarına ulaşır, ancak arazinin farklı oranlarını görür. Hızlı taramada İHA'lar noktalara doğrudan uçar ve arazinin yaklaşık %52'si görülür. V-formasyonunda bütün grup, yaklaşık 35 m genişliğinde bir şerit hâlinde noktaları sırayla gezdiği için bu oran %69'a çıkar. Buna karşılık hızlı tarama birim zamanda daha çok alan görür (saniyede arazinin yaklaşık %3.4'ü, formasyonda %2.2'si). Sonuç, varsayılan sensör yarıçapına duyarlıdır, ancak sıralama değişmez: 5 m için %33 ve %54, 15 m için %67 ve %80.

**Seçim** görev önceliğine bağlıdır: gözlem noktalarına en kısa sürede ulaşmak için hızlı tarama, tek geçişte daha geniş alan görmek ve grubu bir arada tutmak için formasyon.

### 5.3. Deney 3: Merkezi vs. Dağıtık Mimari (6 İHA, 12 Görev)

| Senaryo | Görev Süresi (s) | Kapsama (%) | Tam Başarı | Toplam Mesaj | Boşta Bekleme (İHA·s) |
|---|---:|---:|---:|---:|---:|
| Merkezi (Arızasız) | 16.9 ± 2.8 | 100.0 | 10/10 | 1742 ± 273 | 25.9 |
| Dağıtık (Arızasız) | 15.1 ± 1.8 | 100.0 | 10/10 | 2487 ± 226 | 16.5 |
| Merkezi (Lider Arızası, Adım 25) | 87.5 (zaman aşımı) | 65.0 ± 13.3 | 0/10 | 3400 ± 468 | 392.4 |
| Dağıtık (Lider Arızası, Adım 25) | 15.3 ± 2.0 | 100.0 | 10/10 | 2038 ± 159 | 11.8 |

![Merkezi vs Dağıtık](../results/exp3_centralized_vs_distributed.png)

**Yorum:** Arızasız durumda iki mimari de görevlerin tamamını bitirmiştir. Merkezi mimari yaklaşık %30 daha az mesaj kullanmış ama biraz daha yavaş kalmıştır, çünkü merkeze ulaşamayan İHA'lar yeni komut alamayıp boşta beklemektedir. Lider 25. adımda arızalandığında merkezi sistem yeni görev atayamamış: 10 koşunun hiçbirinde görevler bitmemiş ve kapsama ortalama %65'te kalmıştır. Dağıtık sistem ise arızalı İHA'nın görevini zaman aşımıyla serbest bırakıp yeniden ihale ederek her koşuda görevleri neredeyse aynı sürede tamamlamıştır.

### 5.4. Deney 4: Araç ve Lider Kaybı (6 İHA, 12 Görev, Dağıtık)

| Arıza Senaryosu | Görev Süresi (s) | Kapsama (%) | Toplam Mesaj |
|---|---:|---:|---:|
| Arıza Yok | 15.1 ± 1.8 | 100.0 | 2487 ± 226 |
| Lider Arızası (Adım 25) | 15.3 ± 2.0 | 100.0 | 2038 ± 159 |
| Lider Arızası (Adım 40) | 15.2 ± 1.8 | 100.0 | 2241 ± 155 |
| Çoklu Arıza (U0 Adım 25 + U1 Adım 50) | 16.6 ± 2.5 | 100.0 | 1989 ± 131 |

![Hata Toleransı](../results/exp4_fault_tolerance.png)

**Yorum:** Tekli lider kaybı görev süresini neredeyse hiç değiştirmemiştir. İki İHA'nın art arda kaybında süre yaklaşık %10 uzamıştır, çünkü kalan 4 İHA hem kendi görevlerini hem de serbest kalan görevleri üstlenmektedir. Arızalı İHA'nın görevi, ondan $T_{\text{stale}} = 5\,\text{s}$ boyunca haber alınamayınca diğerleri tarafından yeniden ihale edilir; bu bekleme süresi kayıpta ödenen başlıca bedeldir. Mesaj sayısı, aktif İHA ve dolayısıyla iletişim kenarı sayısı azaldığı için düşmüştür.

### 5.5. Deney 5: İletişim Bozulması (Formasyon Modu, Dağıtık)

| İletişim Koşulu | Görev Süresi (s) | Kapsama (%) | Tam Başarı | Ort. Formasyon Hatası (m) | En Küçük Mesafe (m) |
|---|---:|---:|---:|---:|---:|
| İdeal (R=60 m) | 32.1 ± 5.0 | 100.0 | 10/10 | 0.27 ± 0.04 | 5.89 |
| Kısa Menzil (R=20 m) | 32.3 ± 4.9 | 100.0 | 10/10 | 0.32 ± 0.07 | 6.02 |
| Paket Kaybı (%40) | 32.1 ± 5.1 | 100.0 | 10/10 | 0.30 ± 0.06 | 5.90 |
| Gecikme (8 adım = 2 s) | 81.6 ± 6.8 | 93.3 ± 9.0 | 6/10 | 0.11 ± 0.03 | 5.82 |
| Ağır Bozulma (R=25 m, %40, 2 s) | 81.1 ± 7.3 | 94.2 ± 8.4 | 6/10 | 0.47 ± 0.04 | 3.43 |

![İletişim Bozulması](../results/exp5_comm_degradation.png)

**Yorum:** Kısa menzil ve %40 paket kaybı, formasyonu ve görev süresini neredeyse hiç etkilememiştir. Bunun başlıca nedeni, formasyon modunda her İHA'nın kendi hedef ofset konumunu zaten bilmesi ve $\mathbf{v}_{i,\text{goal}}$ teriminin iletişim tamamen kesilse bile formasyonu kurabilmesidir; konsensüs terimi ise bağlantının sürdüğü adımlarda bağıl düzeni destekler. Asıl etkili bozulma **gecikmedir**: 2 saniyelik gecikmede görev süresi 2.5 katına çıkmış ve koşuların %40'ında görevler süre sınırı içinde bitmemiştir. Nedeni şudur: gecikmeli konum, komşuyu olduğundan *geride* gösterir; konsensüs terimi her İHA'yı bu eski konuma doğru, yani geriye çeker. Ölçümlere göre sürünün ortalama hızı 6.2 m/s'den 2.3 m/s'ye düşmüştür. Gecikme senaryosundaki düşük formasyon hatası (0.11 m) bir iyileşme değil, sürünün yavaşlamasının yan etkisidir. Ağır bozulmada en küçük mesafe 3.43 m'ye inmiş, yani güvenlik payı daralmıştır.

### 5.6. Deney 6: Alt Grup Kopması (6 İHA, 12 Görev, Hızlı Tarama)

U3–U5, 10. adımdan itibaren U0–U2'den koparılmıştır. Kısa kopma 5 s, orta kopma 12.5 s sürmüş, kalıcı kopmada bağlantı hiç geri gelmemiştir.

| Mimari | Senaryo | Görev Süresi (s) | Kapsama (%) | Boşa Ziyaret | Boşta Bekleme (İHA·s) |
|---|---|---:|---:|---:|---:|
| Dağıtık | Kopma Yok | 15.1 ± 1.8 | 100.0 | 0.0 | 16.5 |
| Dağıtık | Kısa Kopma (5 s) | 15.5 ± 1.7 | 100.0 | 1.0 | 16.5 |
| Dağıtık | Orta Kopma (12.5 s) | 17.3 ± 2.5 | 100.0 | 7.2 | 11.8 |
| Dağıtık | Kalıcı Kopma | 17.5 ± 2.7 | 100.0 | 8.7 | 5.3 |
| Merkezi | Kopma Yok | 16.9 ± 2.8 | 100.0 | 0.0 | 25.9 |
| Merkezi | Kısa Kopma (5 s) | 17.5 ± 2.0 | 100.0 | 0.0 | 31.0 |
| Merkezi | Orta Kopma (12.5 s) | 21.0 ± 2.9 | 100.0 | 2.4 | 52.5 |
| Merkezi | Kalıcı Kopma | 20.5 ± 2.5 | 100.0 | 2.8 | 51.7 |

![Alt Grup Kopması](../results/exp6_partition.png)

**Yorum:** İki mimari de görevlerin tamamını bitirmiştir, ancak kopmaya farklı tepki verir:

- **Dağıtık:** Kopan grup kendi içinde CBBA'yı sürdürür ve kimse boş beklemez (kalıcı kopmada boşta bekleme 5.3 İHA·s). Buna karşılık iki grup birbirinin kararlarını göremediği için bazı görevleri iki kez yapar (kalıcı kopmada 8.7 boşa ziyaret). Görev süresi yalnızca %16 uzar.
- **Merkezi:** Merkezle bağlantısı kopan grup mevcut görevini bitirdikten sonra komut alamayıp bekler (boşta bekleme 25.9'dan 51.7 İHA·s'ye çıkar). İş tekrarı daha azdır, ama görev süresi %21–24 uzar.
- **Kısa kopmalar** (5 s) her iki mimaride de küçük etki yaratmıştır. Dağıtık mimaride bağlantı geri gelince konsensüs fazı çakışan atamaları birkaç adımda çözmektedir.

Bu sonuç, gerçek bir saha görevi için temel bir ödünleşimi gösterir: dağıtık mimari **zamanı**, merkezi mimari **işi** korur. Pratikte zaman kritik olduğu için dağıtık yaklaşım tercih edilmiş, iş tekrarı ise kabul edilebilir bir bedel olarak değerlendirilmiştir.

### 5.7. Deney 7: İletişim Bozulmasının Görev Paylaşımına Etkisi (6 İHA, 12 Görev, Hızlı Tarama, Dağıtık)

Deney 5 ile aynı iletişim koşulları kullanılmıştır; orada formasyon, burada CBBA görev paylaşımı ölçülmüştür. CBBA tabloları da aynı paket kaybına ve gecikmeye maruz kalır.

| İletişim Koşulu | Görev Süresi (s) | Kapsama (%) | Boşa Ziyaret | Toplam Mesaj | En Küçük Mesafe (m) |
|---|---:|---:|---:|---:|---:|
| İdeal (R=60 m) | 15.1 ± 1.8 | 100.0 | 0.0 | 2702 ± 282 | 4.63 |
| Kısa Menzil (R=20 m) | 15.1 ± 1.8 | 100.0 | 0.0 | 1598 ± 269 | 4.63 |
| Paket Kaybı (%40) | 15.3 ± 1.8 | 100.0 | 0.0 | 1851 ± 174 | 4.58 |
| Gecikme (8 adım = 2 s) | 23.4 ± 4.8 | 100.0 | 20.5 ± 3.8 | 4079 ± 929 | 2.74 |
| Ağır Bozulma (R=25 m, %40, 2 s) | 24.1 ± 4.2 | 100.0 | 22.5 ± 4.0 | 2873 ± 708 | 2.28 |

![İletişim Bozulması - CBBA](../results/exp7_comm_degradation_cbba.png)

**Yorum:** Görevlerin tamamı her koşulda bitmiştir; ancak koşullar görev paylaşımını çok farklı etkiler:

- **Paket kaybı ve kısa menzil** neredeyse hiç etki yaratmamıştır. Kısa menzilde ağ ortalama 1.6 parçaya bölünmüş ve aynı göreve aynı anda talip olan İHA durumu ideal koşula göre yaklaşık 1.8 kat artmıştır; buna rağmen hiç boşa ziyaret olmamıştır. Bunun nedeni CBBA çatışmalarının yerel olmasıdır: aynı göreve giden iki İHA hedefe yaklaştıkça birbirinin menziline girer ve çatışma göreve varmadan çözülür. Paket kaybında ise her adımda yeni tablo gönderildiği için kaybolan bilgi bir sonraki adımda telafi edilir.
- **Gecikme** asıl etkili bozulmadır: görev süresi %55 uzamış ve koşu başına ortalama 20.5 boşa ziyaret oluşmuştur. Simülasyon kayıtlarına göre gecikmede aynı göreve aynı anda talip olan İHA durumu ideal koşulun yaklaşık 9 katına çıkmakta ve İHA'lar, bitmiş olduğunu henüz öğrenmedikleri görevlere doğru uçmaya devam etmektedir. Yani hem teklif çatışmalarının çözümü hem de "görev tamamlandı" bilgisinin yayılması gecikmektedir.
- Gecikmede birden fazla İHA aynı noktaya yöneldiği için en küçük İHA arası mesafe 2.28 m'ye kadar düşmüştür. Bu, tüm deneylerdeki en dar güvenlik payıdır.

Deney 5 ile birlikte okunduğunda sonuç tutarlıdır: hem formasyon hem görev paylaşımı için sistemin en zayıf noktası **iletişim gecikmesidir**; menzil ve paket kaybına karşı ise sistem dayanıklıdır.

### 5.8. Deney 8: Formasyonun İHA Sayısına Uyumu (12 Görev, V-Formasyonu, Dağıtık)

Önce formasyon 4, 6 ve 10 İHA ile ölçülmüş, sonra 6 İHA'lı sürü görev sırasında İHA kaybetmiştir: U0 (lider) 10. saniyede, ikinci senaryoda ayrıca U1 15. saniyede. Kayıptan sonra kalan İHA'lar daha küçük bir V'ye geçer ve yerler Macar algoritmasıyla yeniden dağıtılır.

| Senaryo | Görev Süresi (s) | Kapsama (%) | Ort. Formasyon Hatası (m) | Toplam Mesaj | En Küçük Mesafe (m) |
|---|---:|---:|---:|---:|---:|
| 4 İHA | 32.9 ± 4.9 | 100.0 | 0.13 ± 0.02 | 796 ± 117 | 6.67 |
| 6 İHA | 32.1 ± 5.0 | 100.0 | 0.27 ± 0.04 | 1940 ± 302 | 5.89 |
| 10 İHA | 32.2 ± 5.3 | 100.0 | 1.07 ± 0.33 | 5085 ± 819 | 4.87 |
| 6 → 5 İHA (lider kaybı) | 32.7 ± 5.3 | 100.0 | 0.33 ± 0.05 | 1517 ± 212 | 5.88 |
| 6 → 4 İHA (iki kayıp) | 34.2 ± 3.8 | 100.0 | 0.42 ± 0.04 | 1267 ± 91 | 5.88 |

![Formasyonun İHA Sayısına Uyumu](../results/exp8_formation_adaptation.png)

**Yorum:**

- **İHA eklemek formasyonu hızlandırmaz.** Görev süresi 4, 6 ve 10 İHA'da yaklaşık 32–33 s'dir; çünkü bütün grup görevleri sırayla birlikte ziyaret eder. Deney 1'deki hızlı taramada ise İHA sayısı arttıkça süre kısalır. Formasyon ile hızlı tarama arasındaki temel fark budur. Buna karşılık büyük formasyon aynı sürede daha geniş bir şerit tarar: görülen arazi 4, 6 ve 10 İHA'da sırasıyla %62, %69 ve %77'dir.
- **Büyük formasyonda hata artar (0.13 → 1.07 m).** 10 İHA'lı V yaklaşık 63 m genişliğindedir ve 100 m'lik alanın kenarına yakın görevlerde sınıra dayanır. Kayıtlara göre formasyon kurulduktan sonra hata, bir İHA sınırdayken ortalama 1.37 m, diğer anlarda 0.03 m'dir. Yani hatanın kaynağı kontrol yasası değil, formasyonun alana sığmamasıdır.
- **İHA kaybında formasyon toparlanır.** Lider kaybında hata anlık olarak 4.1 m'ye çıkar ve ortalama 1.4 s'de (en uzun 2.25 s) 0.5 m'nin altına iner. İkinci kayıpta bu süre ortalama 1.5 s'dir. Bütün koşularda görevler tamamlanmış ve çarpışma yaşanmamıştır.

**Kısıt:** Formasyon modunda kayıp anında bilinir ve yeni yerler bütün aktif İHA'ların konumu kullanılarak dağıtılır. Bu nedenle ölçülen süre yalnızca yeniden dizilme süresidir, arızanın fark edilme süresini içermez. Görev paylaşımında ise arıza, $T_{\text{stale}}$ zaman aşımıyla fark edilir (Deney 4).

### 5.9. Geliştirme Sürecinde Düzeltilen Sorunlar

| Sorun | Belirti | Çözüm |
|---|---|---|
| Formasyon geçişinde çarpışma | İlk sürümde formasyon modundaki 6 deneyin hepsinde 1 çarpışma (en küçük mesafe 0.53 m); 90 koşuluk testte toplam 142 çarpışma | İHA'ların formasyon yerlerine Macar algoritmasıyla atanması (çarpışma 0) |
| Dağıtık görev dağıtımının global bilgi kullanması | Kopuk alt grup, diğer grubun görev atamalarını ortak bir listeden anında görebiliyordu | Her İHA için yerel bilgi tablosu ve yalnızca komşular arası mesajlaşma |
| Teklif salınımı (ping-pong) | İki İHA aynı göreve 30 adıma kadar birlikte gidebiliyordu | Teklif eşiği ($\epsilon$) ve kaybedilen göreve aynı adımda tekrar teklif verme yasağı; ideal iletişimde çakışmalar en fazla 1 adım sürer |
| Merkezi mimarinin menzil kısıtını yok sayması | Merkez komutları menzile bakılmaksızın tüm İHA'lara ulaşıyordu | Komutların yalnızca merkeze ulaşabilen İHA'lara gitmesi |
| Tek koşuya dayalı sonuçlar | Sonuçlar tek bir rastgele senaryoya bağlıydı | Her deney 10 tekrar, ortalama ± sapma |

---

## 6. Kararsız İletişim ve Gecikmenin Teorik Etkileri

**Bağlantılılık:** Saf konsensüs tabanlı formasyon kontrolünün yakınsaması iletişim grafiğinin bağlı olmasına bağlıdır. Sabit bir grafikte bu, Laplasyen matrisin ikinci en küçük özdeğerinin (cebirsel bağlantılılık, $\lambda_2$) pozitif olmasıyla ifade edilir; $\lambda_2$ büyüdükçe yakınsama hızlanır (Olfati-Saber vd., 2007). Paket kaybı ve hareket nedeniyle grafik her adımda değişse de, belirli zaman aralıklarında grafiklerin birleşimi bağlı kaldığı sürece konsensüs yine sağlanır (Jadbabaie vd., 2003). Ancak Deney 5'te %40 paket kaybının formasyonu neredeyse hiç bozmamasının asıl nedeni bu teori değil, kontrol yasasındaki $\mathbf{v}_{i,\text{goal}}$ terimi sayesinde her İHA'nın kendi hedef konumunu zaten bilmesidir; bu modelde iletişim tamamen kapalıyken bile formasyon kurulabilmektedir. Konsensüs terimi ve grafik bağlantılılığı ise bağlantının mevcut olduğu adımlarda İHA'ların birbirine göre eşzamanlı hizalanmasına katkı sağlar.

**Gecikme:** Yönsüz bir grafikte tüm bağlantılarda eşit $\tau$ gecikmesi olduğunda, temel konsensüs protokolünün kararlı kalması için $\tau < \pi / (2\lambda_{\max})$ koşulu gerekir; burada $\lambda_{\max}$ Laplasyenin en büyük özdeğeridir (Olfati-Saber ve Murray, 2004). Komşu sayısı ve kontrol kazancı arttıkça izin verilen gecikme küçülür. Bu sınır, her ajanın kendi konumunu da gecikmeli kullandığı protokol için geçerlidir. Bu projede ise İHA kendi konumunu anlık bilir, yalnızca komşu konumları gecikmelidir; ayrıca hedef çekim ve itme terimleri de vardır. Bu nedenle sınır doğrudan uygulanamaz. Nitekim Deney 5'te 2 s gecikmede belirgin bir salınım gözlenmemiş, gecikmenin etkisi sürünün yavaşlaması olarak ortaya çıkmıştır (ortalama hız 6.2 m/s'den 2.3 m/s'ye). Pratik çıkarım, gecikme arttıkça $k_{\text{form}}$ kazancının düşürülmesi veya komşu konumlarının hız bilgisiyle ileri tahmin edilmesidir.

**Görev dağıtımı:** CBBA'nın çatışmasız bir atamaya yakınsaması için de bilginin tüm ağa yayılması gerekir. Bu süre ağ çapıyla (bir İHA'dan diğerine en fazla kaç atlamada ulaşıldığı) orantılı olarak uzar; Choi vd. (2009) bunun için görev sayısına ve ağ çapına bağlı bir üst sınır verir. Gecikme her atlamanın süresini uzattığı için yakınsama da yavaşlar; bu nedenle zaman aşımı süresi $T_{\text{stale}}$ gecikmeyle birlikte büyütülmüştür. Deney 7 bu etkiyi doğrudan göstermektedir: 2 s gecikmede çatışmalar ve tamamlanma bilgisi geç yayıldığı için koşu başına ortalama 20.5 boşa ziyaret oluşmuştur. Ağ alt gruplara bölündüğünde yakınsama ancak grup içinde mümkündür; gruplar arası çatışmalar bağlantı geri gelene kadar çözülemez (Deney 6).

---

## 7. Modelin Kısıtları

- İHA'lar noktasal olarak ve birinci derece kinematikle modellenmiştir: hız anında değişebilir; ivme sınırı, aerodinamik, rüzgâr ve batarya etkileri yoktur.
- Çarpışma önleme, diğer İHA'ların anlık ve hatasız konumunu kullanır; iletişim kaybından ve gecikmesinden etkilenmez. Bu, her İHA'da ideal bir yakınlık sensörü (ör. LiDAR veya radar) bulunduğu varsayımına karşılık gelir. Sensör gürültüsü ve görüş açısı modellenmemiştir.
- Formasyonun yönü sabittir: V, uçuş yönüne göre dönmez, yönünü koruyarak ilerler.
- Ortamda bina veya dağ gibi 3B engeller yoktur. Alt grup kopması fiziksel bir engelle değil, iki grup arasındaki bağlantıların kaldırılmasıyla modellenir.
- Formasyon modu tam dağıtık değildir. Grubun sonraki hedefi, lidere en yakın tamamlanmamış görev olarak ortak listeden seçilir; formasyon yerleri de bütün aktif İHA'ların konumu kullanılarak dağıtılır. Bu modda CBBA çalışmaz.
- Görülen arazi, her İHA'nın yerdeki 10 m yarıçaplı daireyi gördüğü varsayılarak hesaplanır; uçuş yüksekliği ve kamera açısı dikkate alınmaz. Sürü araziyi baştan sona taramak için rota planlamaz, gözlem noktaları arasında uçarken geçtiği yerleri görür.
- Mesaj sayısı üç bileşenden oluşur: menzildeki her İHA çifti için adım başına bir konum mesajı (paket kaybolsa da sayılır), dağıtık mimaride alınan her CBBA tablosu ve merkezi mimaride merkeze bağlı her İHA için bir telemetri ile bir komut. Mesaj boyutu ve bant genişliği modellenmemiştir.
- Merkezi mimaride koordinatör bir İHA'dır; sabit bir yer istasyonu senaryosu ayrıca incelenmemiştir.

---

## 8. Sonuç ve Gelecek Çalışmalar

Geliştirilen 3B çoklu İHA simülasyonunda dağıtık CBBA görev paylaşımı, Macar algoritmasıyla formasyon yer ataması ve konsensüs + APF tabanlı hareket kontrolü bir arada çalışmaktadır. 410 koşuluk deney setinde:

- Hiç çarpışma yaşanmamıştır.
- Lider arızasında dağıtık mimari görevlerin tamamını bitirirken merkezi mimari %65'te kalmıştır.
- Dağıtık mimari bu dayanıklılığı daha yüksek iletişim yükü ve kopma durumunda iş tekrarı karşılığında sağlamaktadır. 20 İHA'da görevi yaklaşık %13 daha hızlı bitirmiş, ancak 2.3 kat daha fazla mesaj üretmiştir.
- V-formasyonu 4–10 İHA'ya uyum sağlamış, İHA kaybından sonra ortalama 1.5 s içinde yeniden kurulmuştur.
- Hızlı tarama gözlem noktalarına 2.1 kat daha çabuk ulaşmış, V-formasyonu ise arazinin daha büyük bölümünü görmüştür (%52'ye karşı %69).
- Paket kaybı ve kısa menzil hem formasyonu hem görev paylaşımını az etkilerken, gecikme sistemin en zayıf noktası olarak öne çıkmıştır: formasyonda görev süresini 2.5 katına çıkarmış, görev paylaşımında ise iş tekrarına ve güvenlik payının daralmasına yol açmıştır.

Gelecek çalışmalar:
- Gecikmeye karşı komşu konumlarının hız bilgisiyle ileri tahmini
- Büyük sürüler için komşu sayısını sınırlayan iletişim politikası
- Arazinin tamamını görmeyi hedefleyen bir tarama rotası planlayıcısı (ör. şeritler hâlinde tarama)
- Birden fazla görevli tam CBBA
- `gym-pybullet-drones` ile 6 serbestlik dereceli dinamik doğrulama

---

## 9. Kaynaklar

1. Olfati-Saber, R., Fax, J. A., & Murray, R. M. (2007). *Consensus and Cooperation in Networked Multi-Agent Systems*. Proceedings of the IEEE, 95(1), 215–233.
2. Olfati-Saber, R., & Murray, R. M. (2004). *Consensus Problems in Networks of Agents with Switching Topology and Time-Delays*. IEEE Transactions on Automatic Control, 49(9), 1520–1533.
3. Jadbabaie, A., Lin, J., & Morse, A. S. (2003). *Coordination of Groups of Mobile Autonomous Agents Using Nearest Neighbor Rules*. IEEE Transactions on Automatic Control, 48(6), 988–1001.
4. Choi, H.-L., Brunet, L., & How, J. P. (2009). *Consensus-Based Decentralized Auctions for Robust Task Allocation*. IEEE Transactions on Robotics, 25(4), 912–926.
5. Kuhn, H. W. (1955). *The Hungarian Method for the Assignment Problem*. Naval Research Logistics Quarterly, 2(1–2), 83–97.
6. Reynolds, C. W. (1987). *Flocks, Herds, and Schools: A Distributed Behavioral Model*. ACM SIGGRAPH Computer Graphics, 21(4), 25–34.
