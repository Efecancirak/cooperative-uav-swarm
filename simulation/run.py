"""
Canlı 3B simülasyon.

Örnek kullanım:
  python simulation/run.py                          lider arızası (varsayılan)
  python simulation/run.py --partition              alt grup kopması (U3, U4, U5)
  python simulation/run.py --partition --centralized   aynı kopma, merkezi mimaride
  python simulation/run.py --formation circle       daire formasyonu (v, line, circle)
  python simulation/run.py --no-fault               arızasız uçuş
"""
from __future__ import annotations
import argparse
import os
import sys

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.lines import Line2D
import numpy as np

from src.simulator import SimConfig, SwarmSimulator


# Alt grup kopması senaryosu: (başlangıç adımı, bitiş adımı, kopan İHA'lar)
PARTITION_EVENT = (10, 60, (3, 4, 5))
LEADER_FAILURE = (35, 0)       # 35. adımda UAV-0 (lider) arızalanır
RECONNECT_NOTICE_STEPS = 20    # "bağlantı geri geldi" yazısının ekranda kalma süresi (adım)

COLOR_LINK = "gray"            # çalışan bağlantı
COLOR_BLOCKED = "red"          # menzil içinde olduğu halde kopuk bağlantı
COLOR_ISOLATED = "purple"      # kopan alt gruptaki İHA


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="İHA sürüsü canlı 3B simülasyonu")
    parser.add_argument("--partition", action="store_true",
                        help="alt grup kopması: U3-U5 bir süre diğerleriyle haberleşemez")
    parser.add_argument("--centralized", action="store_true",
                        help="merkezi mimari (varsayılan: dağıtık)")
    parser.add_argument("--formation", choices=["v", "line", "circle"],
                        help="formasyon modunda uç (varsayılan: hızlı tarama)")
    parser.add_argument("--fault", action=argparse.BooleanOptionalAction, default=None,
                        help="lider arızası (varsayılan: açık, --partition ile kapalı)")
    parser.add_argument("--seed", type=int, default=42, help="görev yerleşimi (varsayılan: 42)")
    return parser.parse_args()


def build_config(args: argparse.Namespace) -> SimConfig:
    # --partition tek başına kullanılınca yalnızca kopma görünsün diye arıza kapatılır
    fault = args.fault if args.fault is not None else not args.partition
    return SimConfig(
        num_uavs=6,
        num_tasks=12,
        architecture="centralized" if args.centralized else "distributed",
        mode="formation" if args.formation else "fast_scan",
        formation_shape=args.formation or "v",
        comm_range=45.0,
        packet_loss=0.0,
        delay_steps=0,
        failure_events=(LEADER_FAILURE,) if fault else (),
        partition_events=(PARTITION_EVENT,) if args.partition else (),
        max_steps=350,
        seed=args.seed,
    )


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


def main() -> None:
    cfg = build_config(parse_args())

    sim = SwarmSimulator(cfg)

    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")
    view_state = {"init": False, "printed_logs": 0, "last_group": set(), "reconnect_step": None}

    # Kopma uyarısı: 3B alan her karede silindiği için figürün üzerinde durur
    banner = fig.text(0.5, 0.865, "", ha="center", va="top", fontsize=13, fontweight="bold", color="white")
    if cfg.partition_events:
        fig.legend(
            handles=[
                Line2D([], [], color=COLOR_LINK, linestyle="--", label="Bağlantı var"),
                Line2D([], [], color=COLOR_BLOCKED, linestyle="--", label="Bağlantı kopuk"),
                Line2D([], [], color=COLOR_ISOLATED, marker="o", linestyle="", label="Kopan alt grup"),
            ],
            loc="lower left", fontsize=9,
        )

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
                linestyle="--", color=COLOR_LINK, alpha=0.4, linewidth=0.8,
            )

        # Kopan bağlantılar (kırmızı) ve ekran uyarısı
        isolated = set(sim.comm.isolated_group)
        for id1, id2 in blocked_links(sim):
            p1, p2 = uav_by_id[id1].position, uav_by_id[id2].position
            ax.plot(
                [p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]],
                linestyle="--", color=COLOR_BLOCKED, alpha=0.75, linewidth=1.3,
            )
        if view_state["last_group"] and not isolated:
            view_state["reconnect_step"] = sim.step_count
        view_state["last_group"] = isolated
        reconnect = view_state["reconnect_step"]
        if isolated:
            names = ", ".join(f"U{i}" for i in sorted(isolated))
            banner.set_text(f"İLETİŞİM KOPTU: {names}")
            banner.set_bbox({"facecolor": "firebrick", "edgecolor": "none", "boxstyle": "round,pad=0.4"})
        elif reconnect is not None and sim.step_count - reconnect < RECONNECT_NOTICE_STEPS:
            banner.set_text("BAĞLANTI GERİ GELDİ")
            banner.set_bbox({"facecolor": "seagreen", "edgecolor": "none", "boxstyle": "round,pad=0.4"})
        else:
            banner.set_text("")
            banner.set_bbox(None)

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
                if u.uav_id in isolated:
                    color = COLOR_ISOLATED
                else:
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
