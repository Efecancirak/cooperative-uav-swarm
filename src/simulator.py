from __future__ import annotations
from dataclasses import dataclass
import numpy as np

from src.uav import UAV
from src.communication import CommunicationNetwork
from src.task_allocation import Task, TaskAllocator
from src.formation import (
    generate_formation_offsets,
    compute_control_velocity,
    compute_formation_error,
    assign_formation_slots,
)


@dataclass
class SimConfig:
    num_uavs: int = 6
    num_tasks: int = 12
    architecture: str = "distributed"  # "distributed" veya "centralized"
    mode: str = "fast_scan"            # "fast_scan" veya "formation"
    formation_shape: str = "v"         # "v", "line", "circle"
    comm_range: float = 45.0
    packet_loss: float = 0.0
    delay_steps: int = 0
    failure_events: tuple[tuple[int, int], ...] = ((35, 0),)  # (adim, uav_id)
    # Alt grup kopması: (başlangıç adımı, bitiş adımı, kopan İHA'ların ID'leri)
    # Örn. ((10, 50, (3, 4, 5)),) -> 10. ile 50. adım arasında U3-U5 diğerlerinden kopuk
    partition_events: tuple[tuple[int, int, tuple[int, ...]], ...] = ()
    safe_distance: float = 6.0
    collision_dist: float = 2.0
    arena_bounds: tuple[float, float, float] = (100.0, 100.0, 40.0)
    dt: float = 0.25
    max_steps: int = 350
    seed: int = 42


class SwarmSimulator:
    def __init__(self, config: SimConfig) -> None:
        self.cfg = config
        self.uavs, self.tasks = self._create_scenario()
        self.task_map = {t.task_id: t for t in self.tasks}
        self.comm = CommunicationNetwork(
            comm_range=config.comm_range,
            packet_loss_prob=config.packet_loss,
            delay_steps=config.delay_steps,
            seed=config.seed,
        )
        self.allocator = TaskAllocator(
            self.tasks,
            capture_radius=4.5,
            # Gecikme arttıkça haberler daha geç ulaşır; zaman aşımı buna göre uzar
            stale_timeout=20 + 3 * config.delay_steps,
        )

        self.step_count = 0
        self.done = False
        self.center_alive = True
        self.center_id = 0  # merkezi mimaride koordinatör: başlangıç lideri UAV-0
        self.redundant_visits = 0  # başkasının bitirdiği göreve boşuna gitme sayısı
        self.idle_uav_time = 0.0   # görev varken boşta bekleyen İHA süresi (İHA·saniye)
        self._redundant_pairs: set[tuple[int, int]] = set()
        self.min_dist = float("inf")
        self.collisions = 0
        self.form_errors: list[float] = []
        self.coverage_history: list[float] = []
        self.triggered_failures: set[tuple[int, int]] = set()
        self.event_log: list[str] = []
        # Formasyon yer ataması: yalnızca aktif İHA kümesi değişince yeniden hesaplanır
        self._slot_map: dict[int, np.ndarray] = {}
        self._slot_members: tuple[int, ...] = ()

    def _create_scenario(self) -> tuple[list[UAV], list[Task]]:
        rng = np.random.default_rng(self.cfg.seed)

        # 20 İHA'da bile başlangıçta çarpışma olmaması için düzenli ızgara dizilimi
        uavs: list[UAV] = []
        cols = max(1, int(np.ceil(np.sqrt(self.cfg.num_uavs))))
        spacing = 8.0
        for i in range(self.cfg.num_uavs):
            r = i // cols
            c = i % cols
            x = 8.0 + r * spacing
            y = 12.0 + c * spacing
            z = 20.0
            uavs.append(UAV(uav_id=i, position=[x, y, z], is_leader=(i == 0)))

        tasks: list[Task] = []
        for t_id in range(self.cfg.num_tasks):
            pos = np.array(
                [
                    rng.uniform(25.0, self.cfg.arena_bounds[0] - 10.0),
                    rng.uniform(12.0, self.cfg.arena_bounds[1] - 12.0),
                    rng.uniform(10.0, self.cfg.arena_bounds[2] - 8.0),
                ],
                dtype=float,
            )
            tasks.append(Task(task_id=t_id, position=pos))

        return uavs, tasks

    def step(self) -> dict[str, float | int | bool]:
        if self.done:
            return self.get_summary()

        # 1. Planlı arıza olaylarını uygula
        for fail_step, target_id in self.cfg.failure_events:
            key = (fail_step, target_id)
            if self.step_count == fail_step and key not in self.triggered_failures:
                self.triggered_failures.add(key)
                for u in self.uavs:
                    if u.uav_id == target_id and u.active:
                        was_leader = u.is_leader
                        u.fail()
                        if was_leader:
                            if self.cfg.architecture == "centralized":
                                self.center_alive = False
                                msg = (
                                    f"[ADIM {self.step_count:3d}] MERKEZİ LİDER (UAV-{u.uav_id}) "
                                    "devre dışı kaldı! Merkezi atama durdu."
                                )
                            else:
                                remaining = [a for a in self.uavs if a.active]
                                if remaining:
                                    remaining[0].is_leader = True
                                msg = (
                                    f"[ADIM {self.step_count:3d}] LİDER (UAV-{u.uav_id}) "
                                    "devre dışı kaldı! Dağıtık sürü yeni liderle devam ediyor."
                                )
                        else:
                            msg = f"[ADIM {self.step_count:3d}] UAV-{u.uav_id} devre dışı kaldı."
                        self.event_log.append(msg)

        # 1b. Alt grup kopması olayları
        isolated: set[int] = set()
        for start, end, group in self.cfg.partition_events:
            if start <= self.step_count < end:
                isolated |= set(group)
            if self.step_count == start:
                self.event_log.append(
                    f"[ADIM {self.step_count:3d}] İLETİŞİM KOPTU: "
                    f"{', '.join(f'U{g}' for g in group)} diğerlerinden ayrıldı."
                )
            if self.step_count == end:
                self.event_log.append(
                    f"[ADIM {self.step_count:3d}] İLETİŞİM GERİ GELDİ: alt gruplar yeniden birleşti."
                )
        self.comm.isolated_group = isolated

        # 2. İletişim grafiğini ve gecikme geçmişini güncelle
        self.comm.record_states(self.uavs)
        self.comm.build_graph(self.uavs)
        reachable: set[int] | None = None
        if self.cfg.architecture == "centralized":
            reachable = self.comm.component_of(self.center_id) if self.center_alive else set()

        # Boşa ziyaret: İHA, zaten tamamlanmış görevine vardığında fark eder
        for u in self.uavs:
            tid = u.assigned_task_id
            if u.active and tid in self.task_map and self.task_map[tid].completed:
                if float(np.linalg.norm(u.position - self.task_map[tid].position)) <= self.allocator.capture_radius:
                    if (u.uav_id, tid) not in self._redundant_pairs:
                        self._redundant_pairs.add((u.uav_id, tid))
                        self.redundant_visits += 1
                    u.assigned_task_id = None

        # 3. Tamamlanan görevleri kontrol et
        # Dağıtık mimaride tamamlanma bilgisi herkese anında yayılmaz
        self.allocator.update_completions(
            self.uavs,
            broadcast=(self.cfg.architecture == "centralized"),
            reachable=reachable,
        )
        uncompleted = [t for t in self.tasks if not t.completed]
        completed_count = len(self.tasks) - len(uncompleted)
        active_uavs = [u for u in self.uavs if u.active]

        # 4. Formasyon ofsetleri ve hareket kontrolü
        offsets = generate_formation_offsets(
            len(active_uavs), spacing=7.0, shape=self.cfg.formation_shape
        )
        members = tuple(u.uav_id for u in active_uavs)
        if self.cfg.mode == "formation" and active_uavs:
            # Arıza vb. ile sürü değiştiyse yerleri en yakınlık ilkesine göre yeniden dağıt
            if members != self._slot_members:
                anchor = np.mean([u.position for u in active_uavs], axis=0)
                anchor = anchor - np.mean(offsets, axis=0)
                self._slot_map = assign_formation_slots(active_uavs, offsets, anchor)
                self._slot_members = members
            offset_map = self._slot_map
        else:
            offset_map = {u.uav_id: offsets[i] for i, u in enumerate(active_uavs)}

        if uncompleted and active_uavs:
            if self.cfg.mode == "fast_scan":
                self.allocator.allocate(
                    self.uavs,
                    self.comm,
                    architecture=self.cfg.architecture,
                    center_alive=self.center_alive,
                    step=self.step_count,
                    reachable=reachable,
                )
                desired_vels: dict[int, np.ndarray] = {}
                for u in active_uavs:
                    target = (
                        self.task_map[u.assigned_task_id].position
                        if u.assigned_task_id in self.task_map
                        else None
                    )
                    desired_vels[u.uav_id] = compute_control_velocity(
                        u,
                        active_uavs,
                        offset_map,
                        self.comm,
                        target,
                        mode="fast_scan",
                        safe_distance=self.cfg.safe_distance,
                    )
            else:  # formation modu
                leader = active_uavs[0]
                if self.cfg.architecture == "centralized" and not self.center_alive:
                    desired_vels = {u.uav_id: np.zeros(3, dtype=float) for u in active_uavs}
                else:
                    if self.cfg.architecture == "centralized":
                        self.comm.message_count += 2 * len(active_uavs)
                    group_task = min(
                        uncompleted,
                        key=lambda t: float(np.linalg.norm(t.position - leader.position)),
                    )
                    desired_vels = {}
                    for u in active_uavs:
                        target = group_task.position + offset_map[u.uav_id]
                        desired_vels[u.uav_id] = compute_control_velocity(
                            u,
                            active_uavs,
                            offset_map,
                            self.comm,
                            target,
                            mode="formation",
                            safe_distance=self.cfg.safe_distance,
                        )

            if self.cfg.mode == "fast_scan":
                idle = sum(1 for u in active_uavs if u.assigned_task_id is None)
                self.idle_uav_time += idle * self.cfg.dt

            for u in active_uavs:
                u.apply_velocity(desired_vels[u.uav_id], self.cfg.dt, self.cfg.arena_bounds)

        # 5. Metrikleri kaydet
        for i in range(len(active_uavs)):
            for j in range(i + 1, len(active_uavs)):
                d = float(np.linalg.norm(active_uavs[i].position - active_uavs[j].position))
                self.min_dist = min(self.min_dist, d)
                if d < self.cfg.collision_dist:
                    self.collisions += 1

        form_err = compute_formation_error(active_uavs, offset_map)
        self.form_errors.append(form_err)
        coverage = (completed_count / len(self.tasks)) * 100.0
        self.coverage_history.append(coverage)

        if completed_count == len(self.tasks) or self.step_count >= self.cfg.max_steps or not active_uavs:
            self.done = True
        else:
            self.step_count += 1

        return self.get_summary()

    def run_headless(self) -> dict[str, float | int | bool]:
        while not self.done:
            self.step()
        return self.get_summary()

    def get_summary(self) -> dict[str, float | int | bool]:
        completed = sum(1 for t in self.tasks if t.completed)
        active_count = sum(1 for u in self.uavs if u.active)
        avg_form_err = float(np.mean(self.form_errors)) if self.form_errors else 0.0
        return {
            "steps": self.step_count,
            "time_s": round(self.step_count * self.cfg.dt, 2),
            "completed_tasks": completed,
            "total_tasks": len(self.tasks),
            "coverage_pct": round((completed / len(self.tasks)) * 100.0, 1),
            "active_uavs": active_count,
            "total_uavs": len(self.uavs),
            "min_dist_m": round(self.min_dist, 2) if self.min_dist < float("inf") else -1.0,
            "collisions": self.collisions,
            "avg_formation_error_m": round(avg_form_err, 2),
            "last_formation_error_m": round(self.form_errors[-1], 2) if self.form_errors else 0.0,
            "messages": self.comm.message_count,
            "redundant_visits": self.redundant_visits,
            "idle_uav_s": round(self.idle_uav_time, 2),
            "done": self.done,
        }
