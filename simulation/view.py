"""
Sürünün 3B çizimi. Hem komut satırı simülasyonu (run.py) hem de
düğmeli arayüz (ui.py) aynı çizimi kullanır.
"""
from __future__ import annotations

from matplotlib.lines import Line2D
from mpl_toolkits.mplot3d.art3d import Line3DCollection
import numpy as np

from src.simulator import SwarmSimulator

COLOR_LINK = "gray"            # çalışan bağlantı
COLOR_BLOCKED = "red"          # menzil içinde olduğu halde kopuk bağlantı
COLOR_ISOLATED = "purple"      # kopan alt gruptaki İHA
COLOR_LEADER = "darkorange"
COLOR_UAV = "dodgerblue"

NOTICE_STEPS = 20              # kısa uyarıların ekranda kalma süresi (adım)
VIEW_DEFAULT = (28, -55)       # (yükseklik, yön) açısı
VIEW_TOP = (75, -90)           # formasyonun şekli en iyi üstten görülür


def blocked_links(sim: SwarmSimulator) -> list[tuple[int, int]]:
    """Menzil içinde olduğu halde alt grup kopması yüzünden haberleşemeyen İHA çiftleri."""
    group = sim.comm.isolated_group
    if not group:
        return []
    active = [u for u in sim.uavs if u.active]
    return [
        (a.uav_id, b.uav_id)
        for i, a in enumerate(active)
        for b in active[i + 1:]
        if (a.uav_id in group) != (b.uav_id in group)
        and float(np.linalg.norm(a.position - b.position)) <= sim.comm.comm_range
    ]


class SwarmView:
    def __init__(self, fig, ax, banner_y: float = 0.865) -> None:
        self.ax = ax
        # Uyarı yazısı: 3B alan her karede silindiği için figürün üzerinde durur
        self.banner = fig.text(0.5, banner_y, "", ha="center", va="top",
                               fontsize=13, fontweight="bold", color="white", zorder=10)
        self.reset()

    def reset(self, view: tuple[float, float] = VIEW_DEFAULT) -> None:
        self.active_ids: set[int] | None = None
        self.leader_id: int | None = None
        self.last_group: set[int] = set()
        self.loss_notice: tuple[int, str] | None = None  # (bitiş adımı, yazı)
        self.reconnect_until = -1
        self.set_view(view)

    def set_view(self, view: tuple[float, float]) -> None:
        self.ax.view_init(elev=view[0], azim=view[1])

    @staticmethod
    def add_legend(fig) -> None:
        fig.legend(
            handles=[
                Line2D([], [], color=COLOR_LEADER, marker="*", markersize=10, linestyle="", label="Lider"),
                Line2D([], [], color="green", marker="^", linestyle="", label="Gözlem noktası"),
                Line2D([], [], color=COLOR_LINK, linestyle="--", label="Bağlantı var"),
                Line2D([], [], color=COLOR_BLOCKED, linestyle="--", label="Bağlantı kopuk"),
                Line2D([], [], color=COLOR_ISOLATED, marker="o", linestyle="", label="Kopan alt grup"),
            ],
            loc="lower left", fontsize=9,
        )

    def draw(self, sim: SwarmSimulator) -> None:
        self._draw_scene(sim)
        self._update_banner(sim)

    # ------------------------------------------------------------------
    def _draw_scene(self, sim: SwarmSimulator) -> None:
        ax, bounds = self.ax, sim.cfg.arena_bounds
        elev, azim = ax.elev, ax.azim  # kullanıcının fareyle verdiği açı korunur
        ax.cla()
        ax.set_xlim(0, bounds[0])
        ax.set_ylim(0, bounds[1])
        ax.set_zlim(0, bounds[2])
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_zlabel("Z (m)")
        ax.view_init(elev=elev, azim=azim)

        # İletişim bağlantıları: çalışanlar gri, kopanlar kırmızı
        position = {u.uav_id: u.position for u in sim.uavs}
        for pairs, color, alpha, width in (
            (sim.comm.get_edges(), COLOR_LINK, 0.4, 0.8),
            (blocked_links(sim), COLOR_BLOCKED, 0.75, 1.3),
        ):
            segments = [(position[a], position[b]) for a, b in pairs]
            if segments:
                ax.add_collection3d(Line3DCollection(
                    segments, colors=color, alpha=alpha, linewidths=width, linestyles="--"))

        # Görev noktaları
        for done, style in (
            (True, {"color": "lightgray", "marker": "o", "s": 35, "alpha": 0.7}),
            (False, {"color": "green", "marker": "^", "s": 70}),
        ):
            points = np.array([t.position for t in sim.tasks if t.completed == done])
            if len(points):
                ax.scatter(points[:, 0], points[:, 1], points[:, 2], depthshade=False, **style)

        # İHA'lar ve uçuş izleri
        isolated = sim.comm.isolated_group
        for u in sim.uavs:
            x, y, z = u.position
            if not u.active:
                ax.scatter(x, y, z, color="red", marker="x", s=100, linewidths=2)
                ax.text(x, y, z + 1.5, f"U{u.uav_id} (ARIZA)", fontsize=8, color="red")
                continue
            if u.uav_id in isolated:
                color = COLOR_ISOLATED
            else:
                color = COLOR_LEADER if u.is_leader else COLOR_UAV
            trail = np.array(u.trajectory)
            ax.plot(trail[:, 0], trail[:, 1], trail[:, 2], color=color, alpha=0.45, linewidth=1.2)
            ax.scatter(x, y, z, color=color, marker="*" if u.is_leader else "o",
                       s=130 if u.is_leader else 60, depthshade=False)
            ax.text(x, y, z + 1.5, f"U{u.uav_id}", fontsize=8)

    def _update_banner(self, sim: SwarmSimulator) -> None:
        step = sim.step_count
        group = set(sim.comm.isolated_group)
        active = {u.uav_id for u in sim.uavs if u.active}
        leader = next((u.uav_id for u in sim.uavs if u.active and u.is_leader), None)

        # Yeni bir olay olduysa kısa süreli uyarı hazırla
        if self.active_ids is not None and self.active_ids - active:
            lost = ", ".join(f"U{i}" for i in sorted(self.active_ids - active))
            if leader is not None and leader != self.leader_id:
                text = f"LİDER DÜŞTÜ ({lost}): yeni lider U{leader}"
            else:
                text = f"{lost} DÜŞTÜ: kalan {len(active)} İHA devam ediyor"
            self.loss_notice = (step + NOTICE_STEPS, text)
        if self.last_group and not group:
            self.reconnect_until = step + NOTICE_STEPS
        self.active_ids, self.leader_id, self.last_group = active, leader, group

        completed = sum(t.completed for t in sim.tasks)
        if sim.done and completed == len(sim.tasks):
            message = (f"GÖREV TAMAMLANDI: {completed}/{len(sim.tasks)}, {step * sim.cfg.dt:.1f} s", "seagreen")
        elif sim.done:
            message = (f"GÖREV BİTMEDİ: {completed}/{len(sim.tasks)}", "firebrick")
        elif sim.cfg.architecture == "centralized" and not sim.center_alive:
            message = ("MERKEZ DÜŞTÜ: yeni görev atanamıyor", "firebrick")
        elif self.loss_notice and step < self.loss_notice[0]:
            message = (self.loss_notice[1], "darkorange")
        elif group:
            names = ", ".join(f"U{i}" for i in sorted(group & active))
            message = (f"İLETİŞİM KOPTU: {names}", "firebrick")
        elif step < self.reconnect_until:
            message = ("BAĞLANTI GERİ GELDİ", "seagreen")
        else:
            message = None

        if message:
            self.banner.set_text(message[0])
            self.banner.set_bbox({"facecolor": message[1], "edgecolor": "none", "boxstyle": "round,pad=0.4"})
        else:
            self.banner.set_text("")
            self.banner.set_bbox(None)
