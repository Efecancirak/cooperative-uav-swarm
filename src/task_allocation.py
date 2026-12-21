from __future__ import annotations
from dataclasses import dataclass, field
import numpy as np
from src.uav import UAV
from src.communication import CommunicationNetwork


@dataclass
class Task:
    task_id: int
    position: np.ndarray
    completed: bool = False
    assigned_to: int | None = None


@dataclass
class AgentKnowledge:
    """
    Dağıtık CBBA'da HER İHA'nın kendi yerel bilgi tablosu.
    Hiçbir İHA global duruma bakmaz; bu tabloyu yalnızca kendi gözlemi ve
    iletişim menzilindeki komşularından gelen mesajlarla günceller.
    """
    winning_bids: dict[int, float] = field(default_factory=dict)  # y_i[j]: görev j için bilinen en yüksek teklif
    winners: dict[int, int] = field(default_factory=dict)         # z_i[j]: görev j'nin bilinen kazananı
    known_completed: set[int] = field(default_factory=set)        # tamamlandığı bilinen görevler
    last_heard: dict[int, int] = field(default_factory=dict)      # İHA k'dan en son haber alınan adım

    def copy(self) -> "AgentKnowledge":
        return AgentKnowledge(
            winning_bids=dict(self.winning_bids),
            winners=dict(self.winners),
            known_completed=set(self.known_completed),
            last_heard=dict(self.last_heard),
        )


class TaskAllocator:
    def __init__(
        self,
        tasks: list[Task],
        capture_radius: float = 4.5,
        stale_timeout: int = 20,
        outbid_margin: float = 2.0,
    ) -> None:
        self.tasks = tasks
        self.task_map = {t.task_id: t for t in tasks}
        self.capture_radius = capture_radius
        # Bir İHA'dan bu kadar adım haber alınamazsa arızalı/kopmuş kabul edilir
        self.stale_timeout = stale_timeout
        # Başka bir İHA'nın görevini almak için teklifin bu kadar yüksek olmalı.
        # Böylece neredeyse eşit iki İHA'nın görevi sürekli el değiştirmesi önlenir.
        self.outbid_margin = outbid_margin
        self.knowledge: dict[int, AgentKnowledge] = {}
        self._center_last_heard: dict[int, int] = {}
        # Merkezi mimari: merkezin bildiği tamamlanmış görevler ve her İHA'nın
        # bitirdiği (merkeze henüz bildirmemiş olabileceği) görevler
        self._center_known_completed: set[int] = set()
        self._done_by: dict[int, set[int]] = {}
        self._history: list[dict[int, AgentKnowledge]] = []

    @staticmethod
    def bid_score(uav: UAV, task: Task) -> float:
        dist = float(np.linalg.norm(task.position - uav.position))
        return 100.0 * float(np.exp(-0.025 * dist))

    def _kb(self, uav_id: int) -> AgentKnowledge:
        return self.knowledge.setdefault(uav_id, AgentKnowledge())

    def release_failed_tasks(self, uavs: list[UAV]) -> list[int]:
        active_ids = {u.uav_id for u in uavs if u.active}
        released: list[int] = []
        for t in self.tasks:
            if not t.completed and t.assigned_to is not None and t.assigned_to not in active_ids:
                t.assigned_to = None
                released.append(t.task_id)
        return released

    def update_completions(
        self,
        uavs: list[UAV],
        broadcast: bool = True,
        reachable: set[int] | None = None,
    ) -> int:
        """
        Görev tamamlanmalarını işler.
        broadcast=True  -> Merkezi mimari: merkez tamamlanmayı anında bildirir; ama
                           yalnızca merkeze mesajla ulaşılabilen (reachable) İHA'lara.
        broadcast=False -> Dağıtık mimari: tamamlanmayı yalnızca görevi yapan İHA
                           (ve o noktanın yakınından geçenler) öğrenir; diğerleri
                           bunu komşu mesajlarıyla sonradan öğrenir.
        """
        active_uavs = [u for u in uavs if u.active]
        newly_done = 0

        for t in self.tasks:
            if t.completed:
                continue
            for u in active_uavs:
                if float(np.linalg.norm(u.position - t.position)) <= self.capture_radius:
                    t.completed = True
                    t.assigned_to = u.uav_id
                    newly_done += 1
                    self._done_by.setdefault(u.uav_id, set()).add(t.task_id)
                    if u.assigned_task_id == t.task_id:
                        u.assigned_task_id = None  # görevi yapan İHA bunu kendisi görür
                    break

        if broadcast:
            # Bağlı İHA'lar bitirdikleri görevleri merkeze bildirir (kopukken bitirilenler
            # de bağlantı geri geldiğinde bildirilir); merkez de bağlı herkese iletir.
            for u in active_uavs:
                if reachable is None or u.uav_id in reachable:
                    self._center_known_completed |= self._done_by.get(u.uav_id, set())
            for other in active_uavs:
                if reachable is None or other.uav_id in reachable:
                    if other.assigned_task_id in self._center_known_completed:
                        other.assigned_task_id = None

        if not broadcast:
            # Yerel gözlem: tamamlanmış bir görev noktasının yakınındaki İHA bunu görür
            for u in active_uavs:
                kb = self._kb(u.uav_id)
                for t in self.tasks:
                    if t.completed and t.task_id not in kb.known_completed:
                        if float(np.linalg.norm(u.position - t.position)) <= self.capture_radius:
                            kb.known_completed.add(t.task_id)

        return newly_done

    def allocate_centralized(
        self,
        uavs: list[UAV],
        comm: CommunicationNetwork,
        center_alive: bool = True,
        reachable: set[int] | None = None,
        step: int = 0,
    ) -> None:
        """
        Merkezi kontrol mimarisi:
        Merkeze (lider İHA) mesajla ulaşabilen İHA'lar durumunu merkeze bildirir,
        merkez en yakın görevleri atar.
        - Merkez devre dışı kalırsa (Single Point of Failure) yeni atama yapılamaz.
        - Merkezle bağlantısı kopan İHA'lar yeni komut alamaz.
        - Merkez, uzun süre haber alamadığı İHA'nın görevini boşa çıkarır
          (arızalı mı yoksa sadece kopmuş mu, merkez bunu ayırt edemez).
        """
        if not center_alive:
            return

        active_uavs = [u for u in uavs if u.active]
        if reachable is not None:
            active_uavs = [u for u in active_uavs if u.uav_id in reachable]
        if not active_uavs:
            return

        # Merkezi mimaride her adımda bağlı ajanlardan merkeze telemetri + komut gider
        comm.message_count += 2 * len(active_uavs)

        for u in active_uavs:
            self._center_last_heard[u.uav_id] = step
        for t in self.tasks:
            if t.task_id in self._center_known_completed or t.assigned_to is None:
                continue
            last = self._center_last_heard.get(t.assigned_to)
            if last is None or step - last > self.stale_timeout:
                t.assigned_to = None  # bu İHA'dan haber yok: görevi başkasına ver

        # Merkez yalnızca kendisine bildirilen tamamlanmaları bilir
        active_tasks = {
            t.task_id: t for t in self.tasks if t.task_id not in self._center_known_completed
        }

        idle_uavs = [
            u for u in active_uavs
            if u.assigned_task_id is None
            or u.assigned_task_id not in active_tasks
            or active_tasks[u.assigned_task_id].assigned_to != u.uav_id
        ]
        for u in idle_uavs:
            u.assigned_task_id = None

        available_tasks = [t for t in active_tasks.values() if t.assigned_to is None]
        if not idle_uavs or not available_tasks:
            return

        pairs: list[tuple[float, UAV, Task]] = []
        for u in idle_uavs:
            for t in available_tasks:
                dist = float(np.linalg.norm(t.position - u.position))
                pairs.append((dist, u, t))

        pairs.sort(key=lambda item: item[0])
        assigned_u: set[int] = set()
        assigned_t: set[int] = set()

        for _, u, t in pairs:
            if u.uav_id in assigned_u or t.task_id in assigned_t:
                continue
            u.assigned_task_id = t.task_id
            t.assigned_to = u.uav_id
            assigned_u.add(u.uav_id)
            assigned_t.add(t.task_id)

    # ------------------------------------------------------------------
    # DAĞITIK CBBA (tek görevli sürüm: CBAA — Choi, Brunet & How, 2009)
    # ------------------------------------------------------------------
    def _is_stale(self, kb: AgentKnowledge, owner_id: int, winner_id: int, step: int) -> bool:
        if winner_id == owner_id:
            return False
        last = kb.last_heard.get(winner_id)
        return last is None or (step - last) > self.stale_timeout

    def _merge(self, mine: AgentKnowledge, owner_id: int, other: AgentKnowledge, step: int) -> None:
        """Consensus fazı: komşudan gelen tabloyu kendi tablomla birleştir."""
        # Kimden en son ne zaman haber alındığı bilgisi (zaman damgası) yayılır
        for uid, t in other.last_heard.items():
            if t > mine.last_heard.get(uid, -1):
                mine.last_heard[uid] = t
        # Tamamlanan görev bilgisi yayılır
        mine.known_completed |= other.known_completed
        # Her görev için daha yüksek teklif kazanır (eşitlikte küçük ID)
        for tid, z_k in other.winners.items():
            if tid in mine.known_completed:
                continue
            if self._is_stale(mine, owner_id, z_k, step):
                continue  # haber alınamayan (arızalı/kopmuş) İHA'nın teklifi geçersiz
            y_k = other.winning_bids[tid]
            z_i = mine.winners.get(tid)
            y_i = mine.winning_bids.get(tid, 0.0)
            if z_i is None or y_k > y_i or (y_k == y_i and z_k < z_i):
                mine.winners[tid] = z_k
                mine.winning_bids[tid] = y_k

    def allocate_distributed_cbba(
        self,
        uavs: list[UAV],
        comm: CommunicationNetwork,
        step: int = 0,
    ) -> None:
        """
        Gerçek dağıtık CBBA / Auction görev paylaşımı.

        Her İHA yalnızca KENDİ bilgi tablosunu (AgentKnowledge) kullanır:
          1. Consensus fazı: iletişim grafındaki komşularından (paket kaybı ve
             gecikme uygulanmış olarak) tabloları alır ve birleştirir.
          2. Temizlik: tamamlandığını öğrendiği görevleri ve uzun süredir haber
             alınamayan İHA'ların tekliflerini siler.
          3. Görevini başka bir İHA daha yüksek teklifle almışsa görevi bırakır.
          4. Auction (teklif) fazı: boştaysa, kendi teklifinin bilinen en yüksek
             tekliften büyük olduğu görevler arasından en iyisine teklif verir.

        Bağlantısı kopan bir alt grup diğer grubun kararlarını göremez; bu yüzden
        kopma sırasında aynı göreve iki İHA gidebilir. Bağlantı geri geldiğinde
        consensus çatışmayı çözer ve kaybeden İHA görevi bırakır.
        """
        active = [u for u in uavs if u.active]
        if not active:
            return

        # Kendinden haber: her aktif İHA kendi zaman damgasını yeniler
        for u in active:
            self._kb(u.uav_id).last_heard[u.uav_id] = step

        # Gecikmeli iletişim: komşular tablonun 'delay_steps' adım önceki halini görür
        self._history.append({u.uav_id: self._kb(u.uav_id).copy() for u in active})
        max_hist = comm.delay_steps + 1
        if len(self._history) > max_hist:
            self._history.pop(0)
        received = self._history[max(0, len(self._history) - 1 - comm.delay_steps)]

        # 1. Consensus fazı (iletişim grafı paket kaybını zaten içerir)
        merged: dict[int, AgentKnowledge] = {}
        for u in active:
            mine = self._kb(u.uav_id).copy()
            for nid in comm.get_neighbors(u.uav_id):
                other = received.get(nid)
                if other is None:
                    continue
                comm.message_count += 1  # komşudan gelen bir CBBA tablosu = 1 mesaj
                self._merge(mine, u.uav_id, other, step)
            merged[u.uav_id] = mine
        self.knowledge.update(merged)

        for u in active:
            kb = self._kb(u.uav_id)

            # 2. Temizlik: tamamlanan görevler ve haber alınamayan kazananlar
            for tid in list(kb.winners):
                if tid in kb.known_completed or self._is_stale(kb, u.uav_id, kb.winners[tid], step):
                    kb.winners.pop(tid, None)
                    kb.winning_bids.pop(tid, None)

            # 3. Kendi görevimi koruyor muyum?
            my_tid = u.assigned_task_id
            lost_tid = None
            if my_tid is not None:
                if my_tid in kb.known_completed or kb.winners.get(my_tid) != u.uav_id:
                    u.assigned_task_id = None  # görev bitti ya da daha iyi teklif geldi
                    lost_tid = my_tid
                else:
                    # Hedefe yaklaştıkça teklifim artar (monoton -> consensus bozulmaz)
                    score = self.bid_score(u, self.task_map[my_tid])
                    if score > kb.winning_bids.get(my_tid, 0.0):
                        kb.winning_bids[my_tid] = score

            # 4. Auction fazı: boştaysam en iyi görevime teklif ver
            if u.assigned_task_id is None:
                best_tid, best_score = None, -1.0
                for t in self.tasks:
                    if t.task_id in kb.known_completed or t.task_id == lost_tid:
                        continue  # az önce kaybettiğim göreve hemen geri teklif vermem
                    score = self.bid_score(u, t)
                    y = kb.winning_bids.get(t.task_id, 0.0)
                    z = kb.winners.get(t.task_id)
                    beats = z is None or score > y + self.outbid_margin
                    if beats and score > best_score:
                        best_tid, best_score = t.task_id, score
                if best_tid is not None:
                    kb.winners[best_tid] = u.uav_id
                    kb.winning_bids[best_tid] = best_score
                    u.assigned_task_id = best_tid

    def allocate(
        self,
        uavs: list[UAV],
        comm: CommunicationNetwork,
        architecture: str = "distributed",
        center_alive: bool = True,
        step: int = 0,
        reachable: set[int] | None = None,
    ) -> None:
        if architecture == "centralized":
            self.allocate_centralized(
                uavs, comm, center_alive=center_alive, reachable=reachable, step=step
            )
        else:
            self.allocate_distributed_cbba(uavs, comm, step=step)
