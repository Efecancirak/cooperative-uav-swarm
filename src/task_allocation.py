from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from src.uav import UAV
from src.communication import CommunicationNetwork


@dataclass
class Task:
    task_id: int
    position: np.ndarray
    completed: bool = False
    assigned_to: int | None = None


class TaskAllocator:
    def __init__(self, tasks: list[Task], capture_radius: float = 4.5) -> None:
        self.tasks = tasks
        self.capture_radius = capture_radius

    def release_failed_tasks(self, uavs: list[UAV]) -> list[int]:
        active_ids = {u.uav_id for u in uavs if u.active}
        released: list[int] = []
        for t in self.tasks:
            if not t.completed and t.assigned_to is not None and t.assigned_to not in active_ids:
                t.assigned_to = None
                released.append(t.task_id)
        return released

    def update_completions(self, uavs: list[UAV]) -> int:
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
                    for other in active_uavs:
                        if other.assigned_task_id == t.task_id:
                            other.assigned_task_id = None
                    break

        return newly_done

    def allocate_centralized(
        self,
        uavs: list[UAV],
        comm: CommunicationNetwork,
        center_alive: bool = True,
    ) -> None:
        """
        Merkezi kontrol mimarisi:
        Tüm aktif İHA'lar durumunu merkeze (lider/yer istasyonu) bildirir,
        merkez global olarak en yakın görevleri atar.
        Merkez devre dışı kalırsa (Single Point of Failure) yeni atama yapılamaz.
        """
        if not center_alive:
            return

        active_uavs = [u for u in uavs if u.active]
        if not active_uavs:
            return

        # Merkezi mimaride her adımda tüm ajanlardan merkeze telemetri + komut gider
        comm.message_count += 2 * len(active_uavs)

        self.release_failed_tasks(uavs)
        active_tasks = {t.task_id: t for t in self.tasks if not t.completed}

        idle_uavs = [
            u for u in active_uavs
            if u.assigned_task_id is None or u.assigned_task_id not in active_tasks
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

    def allocate_distributed_cbba(
        self,
        uavs: list[UAV],
        comm: CommunicationNetwork,
    ) -> None:
        """
        Dağıtık CBBA / Auction tabanlı görev paylaşımı:
        Her bağlı iletişim alt-grafı (connected component) kendi içinde
        komşularla teklif (bid) paylaşarak çatışmasız uzlaşmaya varır.
        Lider düşse veya sürü bölünse bile görev paylaşımı kesintisiz devam eder.
        """
        self.release_failed_tasks(uavs)
        uav_map = {u.uav_id: u for u in uavs if u.active}
        active_tasks = {t.task_id: t for t in self.tasks if not t.completed}

        for component in comm.get_connected_components():
            comp_uavs = [uav_map[uid] for uid in component if uid in uav_map]
            idle_uavs = [
                u for u in comp_uavs
                if u.assigned_task_id is None or u.assigned_task_id not in active_tasks
            ]
            for u in idle_uavs:
                u.assigned_task_id = None

            available_tasks = [t for t in active_tasks.values() if t.assigned_to is None]
            if not idle_uavs or not available_tasks:
                continue

            # 1. Faz (Bundle / Teklif Oluşturma): Her İHA yerel mesafeye göre skor hesaplar
            bids: list[tuple[float, int, int]] = []
            for u in idle_uavs:
                neighbors = comm.get_neighbors(u.uav_id)
                comm.message_count += len(neighbors)
                for t in available_tasks:
                    dist = float(np.linalg.norm(t.position - u.position))
                    score = 100.0 * float(np.exp(-0.025 * dist))
                    bids.append((score, u.uav_id, t.task_id))

            # 2. Faz (Consensus / Çatışma Çözümü): En yüksek teklif görevi kazanır
            bids.sort(key=lambda item: item[0], reverse=True)
            assigned_u: set[int] = set()
            assigned_t: set[int] = set()

            for _, uid, tid in bids:
                if uid in assigned_u or tid in assigned_t:
                    continue
                uav_map[uid].assigned_task_id = tid
                active_tasks[tid].assigned_to = uid
                assigned_u.add(uid)
                assigned_t.add(tid)

    def allocate(
        self,
        uavs: list[UAV],
        comm: CommunicationNetwork,
        architecture: str = "distributed",
        center_alive: bool = True,
    ) -> None:
        if architecture == "centralized":
            self.allocate_centralized(uavs, comm, center_alive=center_alive)
        else:
            self.allocate_distributed_cbba(uavs, comm)