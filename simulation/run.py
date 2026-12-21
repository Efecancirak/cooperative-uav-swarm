from __future__ import annotations
import os
import sys

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np

from src.simulator import SimConfig, SwarmSimulator


def main() -> None:
    # Sunumda hızlıca değiştirebileceğin senaryo ayarları:
    cfg = SimConfig(
        num_uavs=6,
        num_tasks=12,
        architecture="distributed",   # "distributed" veya "centralized"
        mode="fast_scan",             # "fast_scan" veya "formation"
        formation_shape="v",          # "v", "line", "circle"
        comm_range=45.0,
        packet_loss=0.0,
        delay_steps=0,
        failure_events=((35, 0),),    # 35. adımda UAV-0 (Lider) arızalanır; () yaparsan arıza yok
        partition_events=(),          # Alt grup kopması örneği: ((10, 60, (3, 4, 5)),)
        max_steps=350,
        seed=42,
    )

    sim = SwarmSimulator(cfg)

    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")
    view_state = {"init": False, "printed_logs": 0}

    def update(_frame: int) -> None:
        summary = sim.step()

        while view_state["printed_logs"] < len(sim.event_log):
            print(sim.event_log[view_state["printed_logs"]])
            view_state["printed_logs"] += 1

        if view_state["init"]:
            elev, azim = ax.elev, ax.azim
        else:
            elev, azim = 28, -55
            view_state["init"] = True

        ax.cla()
        ax.set_xlim(0, cfg.arena_bounds[0])
        ax.set_ylim(0, cfg.arena_bounds[1])
        ax.set_zlim(0, cfg.arena_bounds[2])
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_zlabel("Z (m)")
        ax.view_init(elev=elev, azim=azim)

        # İletişim grafiği kenarları
        uav_by_id = {u.uav_id: u for u in sim.uavs}
        for id1, id2 in sim.comm.get_edges():
            p1, p2 = uav_by_id[id1].position, uav_by_id[id2].position
            ax.plot(
                [p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]],
                linestyle="--", color="gray", alpha=0.4, linewidth=0.8,
            )

        # Görev noktaları
        for t in sim.tasks:
            if t.completed:
                ax.scatter(
                    t.position[0], t.position[1], t.position[2],
                    color="lightgray", marker="o", s=35, alpha=0.7,
                )
            else:
                ax.scatter(
                    t.position[0], t.position[1], t.position[2],
                    color="green", marker="^", s=70,
                )

        # İHA'lar ve uçuş izleri
        for u in sim.uavs:
            if u.active:
                trail = np.array(u.trajectory)
                color = "darkorange" if u.is_leader else "dodgerblue"
                marker = "*" if u.is_leader else "o"
                size = 130 if u.is_leader else 60
                ax.plot(trail[:, 0], trail[:, 1], trail[:, 2], color=color, alpha=0.45, linewidth=1.2)
                ax.scatter(u.position[0], u.position[1], u.position[2], color=color, marker=marker, s=size)
                ax.text(u.position[0], u.position[1], u.position[2] + 1.5, f"U{u.uav_id}", fontsize=8)
            else:
                ax.scatter(u.position[0], u.position[1], u.position[2], color="red", marker="x", s=100, linewidths=2)
                ax.text(u.position[0], u.position[1], u.position[2] + 1.5, f"U{u.uav_id} (ARIZA)", fontsize=8, color="red")

        min_d_str = f"{summary['min_dist_m']} m" if summary["min_dist_m"] >= 0 else "-"
        fig.suptitle(
            f"Mimari: {cfg.architecture} | Mod: {cfg.mode} | Süre: {summary['time_s']}s | "
            f"Kapsama: {summary['completed_tasks']}/{summary['total_tasks']} (%{summary['coverage_pct']})\n"
            f"Aktif İHA: {summary['active_uavs']}/{summary['total_uavs']} | Min. Mesafe: {min_d_str} | "
            f"Çarpışma: {summary['collisions']} | Form. Hatası: {summary['last_formation_error_m']} m | Mesaj: {summary['messages']}",
            fontsize=10,
            y=0.96,
        )

        if summary["done"]:
            print("\n=== SİMÜLASYON TAMAMLANDI ===")
            for k, v in summary.items():
                if k != "done":
                    print(f"{k:24s}: {v}")
            ani.event_source.stop()

    ani = FuncAnimation(
        fig,
        update,
        frames=range(0, cfg.max_steps + 2),
        interval=55,
        repeat=False,
        cache_frame_data=False,
    )
    fig.subplots_adjust(top=0.86, bottom=0.04, left=0.02, right=0.98)
    plt.show()


if __name__ == "__main__":
    main()
