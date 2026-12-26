# Kaynakça ve Literatür Özeti

Bu dosya, **Proje 21: Dağıtık Görev Dağıtımı ve Formasyon Kontrolü ile İşbirlikçi İHA Sürüsü** kapsamında kullanılan temel akademik kaynakları, her çalışmanın özetini ve proje mimarisinde doğrudan karşılık geldiği modülleri içerir.

## Hızlı Eşleştirme Tablosu

| # | Kaynak | Temel Konu | Projede Kullanıldığı Yer |
|---|---|---|---|
| 1 | Olfati-Saber, Fax & Murray (2007) | Graf tabanlı konsensüs ve bağlantılılık ($\lambda_2$) | `src/formation.py`, `src/communication.py`, Rapor Böl. 3.3 & 6 |
| 2 | Olfati-Saber & Murray (2004) | Anahtarlamalı topoloji ve zaman gecikmesi kararlılığı | `src/communication.py`, Deney 5, Rapor Böl. 6 |
| 3 | Jadbabaie, Lin & Morse (2003) | Dinamik/kopmalı ağlarda en yakın komşu yakınsaması | `src/communication.py`, `src/formation.py`, Rapor Böl. 6 |
| 4 | Choi, Brunet & How (2009) | Dağıtık görev paylaşımı (CBAA / CBBA) | `src/task_allocation.py`, Deney 3, 4, 6 ve 7 |
| 5 | Kuhn (1955) | Macar (Hungarian) atama algoritması | `src/formation.py` (`_hungarian`, `assign_formation_slots`) |
| 6 | Reynolds (1987) | Boids sürü modeli ve yerel ayrılma kuralı | `src/formation.py` (APF çarpışma önleme, $\mathbf{v}_{i,\text{sep}}$) |

---

## Detaylı Kaynak Listesi

### 1. Olfati-Saber, R., Fax, J. A., & Murray, R. M. (2007)
**Başlık:** *Consensus and Cooperation in Networked Multi-Agent Systems*  
**Yayın:** Proceedings of the IEEE, 95(1), 215–233.

- **Özet:** Ağ bağlantılı çoklu ajan sistemlerinde graf teorisi, Laplasyen matris ve konsensüs protokollerinin temel matematiksel çerçevesini sunar. Sabit iletişim grafiklerinde yakınsamanın cebirsel bağlantılılık ($\lambda_2 > 0$) ile ilişkisini ve çoklu araç formasyon kontrolü uygulamalarını ele alır.
- **Projeye Katkısı:** `src/formation.py` içerisindeki komşu konum farkına dayalı konsensüs formasyon kontrol teriminin ($\mathbf{v}_{i,\text{form}}$) ve rapordaki graf bağlantılılık analizinin temelini oluşturur.

---

### 2. Olfati-Saber, R., & Murray, R. M. (2004)
**Başlık:** *Consensus Problems in Networks of Agents with Switching Topology and Time-Delays*  
**Yayın:** IEEE Transactions on Automatic Control, 49(9), 1520–1533.

- **Özet:** Zamanla değişen (anahtarlamalı) topolojiler ve iletişim gecikmesi ($\tau$) altındaki konsensüs algoritmalarının kararlılığını inceler. Yönsüz grafiklerde tüm bağlantılarda eşit gecikme varsayımıyla kararlılık için $\tau < \pi / (2\lambda_{\max})$ üst sınırını türetir.
- **Projeye Katkısı:** `src/communication.py` içindeki gecikmeli durum geçmişi (`delay_steps`) mekanizmasına ve gecikmenin teorik tartışmasına (Rapor Böl. 6) kaynaklık eder. Projede İHA kendi konumunu anlık bildiği için bu sınır doğrudan uygulanamaz; Deney 5'te 2 saniyelik gecikme salınıma değil, sürünün yavaşlamasına yol açmıştır.

---

### 3. Jadbabaie, A., Lin, J., & Morse, A. S. (2003)
**Başlık:** *Coordination of Groups of Mobile Autonomous Agents Using Nearest Neighbor Rules*  
**Yayın:** IEEE Transactions on Automatic Control, 48(6), 988–1001.

- **Özet:** Hareketli ajanların yalnızca yerel komşularının durumunu kullanarak ortak hizaya yakınsayabileceğini kanıtlar. İletişim grafiği her tekil adımda bağlı olmasa bile, ardışık zaman aralıklarındaki grafiklerin birleşimi bağlı kaldığı sürece konsensüsün korunduğunu gösterir.
- **Projeye Katkısı:** Menzil kısıtı ve paket kaybı nedeniyle her adımda kenarları değişen iletişim grafiği (`src/communication.py`) için anahtarlamalı topolojilerde konsensüsün teorik çerçevesini sunar (Rapor Böl. 6). Ancak Deney 5'te %40 paket kaybı altında formasyonun korunmasının asıl nedeni bu teori değil, kontrol yasasındaki $\mathbf{v}_{i,\text{goal}}$ terimi sayesinde her İHA'nın kendi hedef konumunu zaten bilmesidir; konsensüs terimi ve grafik bağlantılılığı ise bağlantının mevcut olduğu adımlarda bağıl hizalanmaya katkı sağlar.

---

### 4. Choi, H.-L., Brunet, L., & How, J. P. (2009)
**Başlık:** *Consensus-Based Decentralized Auctions for Robust Task Allocation*  
**Yayın:** IEEE Transactions on Robotics, 25(4), 912–926.

- **Özet:** Merkezi koordinatöre ihtiyaç duymadan çoklu otonom araçlar arasında çatışmasız görev paylaşımı sağlayan tek görevli **CBAA** (*Consensus-Based Auction Algorithm*) ve paket tabanlı **CBBA** (*Consensus-Based Bundle Algorithm*) yöntemlerini tanıtır. Her ajanın kendi yerel bilgi tablosunu komşu mesajlaşmasıyla güncelleyerek ağ çapına bağlı sonlu adımda uzlaşmaya vardığını gösterir.
- **Projeye Katkısı:** `src/task_allocation.py` içindeki `AgentKnowledge` tablosu ve `allocate_distributed_cbba` metodunun (teklif + konsensüs fazları, zaman damgalı arıza tespiti) doğrudan teorik temelidir. Deney 3, 4, 6 ve 7'de merkezi mimariye karşı performansı değerlendirilmiştir.

---

### 5. Kuhn, H. W. (1955)
**Başlık:** *The Hungarian Method for the Assignment Problem*  
**Yayın:** Naval Research Logistics Quarterly, 2(1–2), 83–97.

- **Özet:** $N \times N$ maliyet matrisinde toplam maliyeti en küçükleyen birebir atamayı bulan Macar (*Hungarian*) algoritmasını ortaya koyar. Projede algoritmanın sonradan geliştirilen $O(N^3)$ sürümü kullanılmıştır.
- **Projeye Katkısı:** `src/formation.py` içinde harici kütüphane gerektirmeden saf Python/NumPy ile uygulanan `_hungarian` ve `assign_formation_slots` fonksiyonlarının temelidir. Toplam kareli mesafeyi minimize ederek İHA'ların formasyona geçişte çapraz rota çakışması yaşamasını ve çarpışmaları sıfırlamıştır.

---

### 6. Reynolds, C. W. (1987)
**Başlık:** *Flocks, Herds, and Schools: A Distributed Behavioral Model*  
**Yayın:** ACM SIGGRAPH Computer Graphics, 21(4), 25–34.

- **Özet:** Merkezi planlama olmadan yalnızca üç yerel kurala (ayrılma/*separation*, hizalanma/*alignment*, bütünlük/*cohesion*) dayanan dağıtık sürü davranışını (*Boids* modeli) tanımlar.
- **Projeye Katkısı:** `src/formation.py` içindeki yapay potansiyel alan (APF) tabanlı yerel ayrılma ve çarpışma önleme kuvvetinin ($\mathbf{v}_{i,\text{sep}}$, $d_{\text{safe}} = 6.0\,\text{m}$) kavramsal temelini oluşturur.
