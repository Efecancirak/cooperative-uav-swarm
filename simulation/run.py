"""
Canlı 3B simülasyon (komut satırından). Düğmeli arayüz için: python simulation/ui.py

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

from simulation.view import SwarmView
from src.simulator import SimConfig, SwarmSimulator


# Alt grup kopması senaryosu: (başlangıç adımı, bitiş adımı, kopan İHA'lar)
PARTITION_EVENT = (10, 60, (3, 4, 5))
LEADER_FAILURE = (35, 0)       # 35. adımda UAV-0 (lider) arızalanır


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


def main() -> None:
    cfg = build_config(parse_args())

    sim = SwarmSimulator(cfg)

    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")
    view = SwarmView(fig, ax)
    view.add_legend(fig)
    printed_logs = 0

    def update(_frame: int) -> None:
        nonlocal printed_logs
        summary = sim.step()

        for line in sim.event_log[printed_logs:]:
            print(line)
        printed_logs = len(sim.event_log)

        view.draw(sim)

        min_d_str = f"{summary['min_dist_m']} m" if summary["min_dist_m"] >= 0 else "-"
        # Formasyon hatası yalnızca formasyon modunda anlamlıdır
        form_str = f"Form. Hatası: {summary['last_formation_error_m']} m | " if cfg.mode == "formation" else ""
        fig.suptitle(
            f"Mimari: {cfg.architecture} | Mod: {cfg.mode} | Süre: {summary['time_s']}s | "
            f"Kapsama: {summary['completed_tasks']}/{summary['total_tasks']} (%{summary['coverage_pct']})\n"
            f"Aktif İHA: {summary['active_uavs']}/{summary['total_uavs']} | Min. Mesafe: {min_d_str} | "
            f"Çarpışma: {summary['collisions']} | {form_str}Mesaj: {summary['messages']}",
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
