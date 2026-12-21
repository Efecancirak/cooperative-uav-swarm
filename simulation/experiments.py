from __future__ import annotations
import csv
import os
import sys

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from src.simulator import SimConfig, SwarmSimulator

RESULTS_DIR = os.path.join(ROOT_DIR, "results")
os.makedirs(RESULTS_DIR, exist_ok=True)


def run_case(label: str, cfg: SimConfig, rows: list[dict]) -> dict:
    sim = SwarmSimulator(cfg)
    res = sim.run_headless()
    row = {"experiment": label, **res}
    rows.append(row)
    print(
        f"[OK] {label:42s} | Süre: {res['time_s']:5.1f}s | "
        f"Kapsama: %{res['coverage_pct']:5.1f} | Form.Hata: {res['avg_formation_error_m']:5.2f}m | "
        f"Mesaj: {res['messages']}"
    )
    return res


def exp1_scalability(rows: list[dict]) -> None:
    uav_counts = [3, 5, 10, 20]
    times, msgs = [], []
    for n in uav_counts:
        res = run_case(
            f"Exp1_Scalability_N={n}",
            SimConfig(num_uavs=n, num_tasks=15, architecture="distributed", mode="fast_scan", failure_events=()),
            rows,
        )
        times.append(res["time_s"])
        msgs.append(res["messages"])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5))
    ax1.plot(uav_counts, times, marker="o", linewidth=2, color="dodgerblue")
    ax1.set_title("Ölçeklenebilirlik: Görev Tamamlanma Süresi")
    ax1.set_xlabel("İHA Sayısı")
    ax1.set_ylabel("Süre (s)")
    ax1.grid(True, alpha=0.3)

    ax2.plot(uav_counts, msgs, marker="s", linewidth=2, color="darkorange")
    ax2.set_title("Ölçeklenebilirlik: Toplam Mesaj Sayısı")
    ax2.set_xlabel("İHA Sayısı")
    ax2.set_ylabel("Mesaj Sayısı")
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(os.path.join(RESULTS_DIR, "exp1_scalability.png"), dpi=150)
    plt.close()


def exp2_formation_vs_fast_scan(rows: list[dict]) -> None:
    modes = [("fast_scan", "Hızlı Tarama"), ("formation", "V-Formasyonu")]
    times, coverages, form_errs = [], [], []
    for mode_key, _ in modes:
        res = run_case(
            f"Exp2_Mode_{mode_key}",
            SimConfig(num_uavs=6, num_tasks=12, architecture="distributed", mode=mode_key, failure_events=()),
            rows,
        )
        times.append(res["time_s"])
        coverages.append(res["coverage_pct"])
        form_errs.append(res["avg_formation_error_m"])

    labels = [m[1] for m in modes]
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.2))
    axes[0].bar(labels, times, color=["steelblue", "seagreen"])
    axes[0].set_title("Görev Süresi (s)")
    axes[1].bar(labels, coverages, color=["steelblue", "seagreen"])
    axes[1].set_title("Alan Kapsama Oranı (%)")
    axes[1].set_ylim(0, 110)
    axes[2].bar(labels, form_errs, color=["steelblue", "seagreen"])
    axes[2].set_title("Ort. Formasyon Hatası (m)")

    plt.tight_layout()
    plt.savefig(os.path.join(RESULTS_DIR, "exp2_formation_vs_fast_scan.png"), dpi=150)
    plt.close()


def exp3_centralized_vs_distributed(rows: list[dict]) -> None:
    cases = [
        ("Merkezi\n(Arızasız)", "centralized", ()),
        ("Dağıtık\n(Arızasız)", "distributed", ()),
        ("Merkezi\n(Lider Arızası)", "centralized", ((25, 0),)),
        ("Dağıtık\n(Lider Arızası)", "distributed", ((25, 0),)),
    ]
    coverages, msgs = [], []
    for label, arch, fail in cases:
        res = run_case(
            f"Exp3_{arch}_{'fail' if fail else 'ok'}",
            SimConfig(num_uavs=6, num_tasks=12, architecture=arch, mode="fast_scan", failure_events=fail),
            rows,
        )
        coverages.append(res["coverage_pct"])
        msgs.append(res["messages"])

    x_labels = [c[0] for c in cases]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.5))
    ax1.bar(x_labels, coverages, color=["#4c72b0", "#55a868", "#c44e52", "#55a868"])
    ax1.set_title("Merkezi vs. Dağıtık: Hata Toleransı (Kapsama %)")
    ax1.set_ylim(0, 110)
    ax1.set_ylabel("Kapsama (%)")

    ax2.bar(x_labels, msgs, color=["#4c72b0", "#55a868", "#c44e52", "#55a868"])
    ax2.set_title("Merkezi vs. Dağıtık: İletişim Yükü")
    ax2.set_ylabel("Toplam Mesaj Sayısı")

    plt.tight_layout()
    plt.savefig(os.path.join(RESULTS_DIR, "exp3_centralized_vs_distributed.png"), dpi=150)
    plt.close()


def exp4_fault_tolerance(rows: list[dict]) -> None:
    scenarios = [
        ("Arıza Yok", ()),
        ("Lider Arızası\n(Adım 25)", ((25, 0),)),
        ("Lider Arızası\n(Adım 70)", ((70, 0),)),
        ("Çoklu Arıza\n(U0+U1)", ((25, 0), (50, 1))),
    ]
    times, coverages = [], []
    for label, fail in scenarios:
        clean = label.replace("\n", "_")
        res = run_case(
            f"Exp4_Fault_{clean}",
            SimConfig(num_uavs=6, num_tasks=12, architecture="distributed", mode="fast_scan", failure_events=fail),
            rows,
        )
        times.append(res["time_s"])
        coverages.append(res["coverage_pct"])

    x_labels = [s[0] for s in scenarios]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.5))
    ax1.bar(x_labels, coverages, color="teal")
    ax1.set_title("Araç/Lider Kaybı: Görev Tamamlanma Oranı (%)")
    ax1.set_ylim(0, 110)

    ax2.bar(x_labels, times, color="coral")
    ax2.set_title("Araç/Lider Kaybı: Görev Süresi (s)")

    plt.tight_layout()
    plt.savefig(os.path.join(RESULTS_DIR, "exp4_fault_tolerance.png"), dpi=150)
    plt.close()


def exp5_comm_degradation(rows: list[dict]) -> None:
    scenarios = [
        ("İdeal\nR=60m\nL=0, D=0", 60.0, 0.0, 0),
        ("Kısa Menzil\nR=20m\nL=0, D=0", 20.0, 0.0, 0),
        ("Paket Kaybı\nR=45m\nL=%40, D=0", 45.0, 0.4, 0),
        ("Gecikme\nR=45m\nL=0, D=8", 45.0, 0.0, 8),
        ("Ağır Bozulma\nR=25m\nL=%40, D=8", 25.0, 0.4, 8),
    ]
    form_errs, coverages = [], []
    for label, comm_r, loss, delay in scenarios:
        clean = label.split("\n")[0]
        res = run_case(
            f"Exp5_Comm_{clean}",
            SimConfig(
                num_uavs=6,
                num_tasks=12,
                architecture="distributed",
                mode="formation",
                comm_range=comm_r,
                packet_loss=loss,
                delay_steps=delay,
                failure_events=(),
            ),
            rows,
        )
        form_errs.append(res["avg_formation_error_m"])
        coverages.append(res["coverage_pct"])

    x_labels = [s[0] for s in scenarios]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 4.8))
    ax1.bar(x_labels, form_errs, color="indianred")
    ax1.set_title("İletişim Bozulması: Ort. Formasyon Hatası (m)")
    ax1.set_ylabel("Formasyon Hatası (m)")
    ax1.tick_params(axis="x", labelsize=9)

    ax2.bar(x_labels, coverages, color="slateblue")
    ax2.set_title("İletişim Bozulması: Alan Kapsama Oranı (%)")
    ax2.set_ylim(0, 110)
    ax2.tick_params(axis="x", labelsize=9)

    plt.tight_layout()
    plt.savefig(os.path.join(RESULTS_DIR, "exp5_comm_degradation.png"), dpi=150)
    plt.close()


def exp6_partition(rows: list[dict]) -> None:
    """
    Alt grup kopması: U3-U5 belirli bir süre U0-U2'den kopuk kalır, sonra yeniden birleşir.
    Sonuçlar rastgele görev yerleşimine duyarlı olduğu için her senaryo 10 farklı
    tohum (seed) ile koşturulur ve ortalaması alınır.
    """
    group = (3, 4, 5)
    seeds = range(10)
    scenarios = [
        ("Kopma Yok", ()),
        ("Kısa Kopma\n(5 s)", ((10, 30, group),)),
        ("Orta Kopma\n(12.5 s)", ((10, 60, group),)),
        ("Kalıcı Kopma", ((10, 10**6, group),)),
    ]
    archs = [("distributed", "Dağıtık (CBBA)"), ("centralized", "Merkezi")]
    metrics = ["time_s", "coverage_pct", "redundant_visits", "idle_uav_s"]
    results: dict[str, dict[str, list[float]]] = {a: {m: [] for m in metrics} for a, _ in archs}

    for arch, _ in archs:
        for label, events in scenarios:
            runs = [
                SwarmSimulator(
                    SimConfig(
                        num_uavs=6, num_tasks=12, architecture=arch, mode="fast_scan",
                        failure_events=(), partition_events=events, seed=sd,
                    )
                ).run_headless()
                for sd in seeds
            ]
            avg = {k: float(np.mean([r[k] for r in runs])) for k in runs[0] if k != "done"}
            clean = label.replace("\n", " ")
            row = {"experiment": f"Exp6_Partition_{arch}_{clean}", **{k: round(v, 2) for k, v in avg.items()}, "done": True}
            rows.append(row)
            print(
                f"[OK] {row['experiment']:42s} | Süre: {avg['time_s']:5.1f}s | Kapsama: %{avg['coverage_pct']:5.1f} | "
                f"Boşa ziyaret: {avg['redundant_visits']:4.1f} | Boşta: {avg['idle_uav_s']:5.1f} İHA·s"
            )
            for m in metrics:
                results[arch][m].append(avg[m])

    x = np.arange(len(scenarios))
    w = 0.38
    labels = [s[0] for s in scenarios]
    titles = {
        "time_s": "Görev Süresi (s)",
        "redundant_visits": "Boşa Ziyaret (başkasının bitirdiği göreve gitme)",
        "idle_uav_s": "Boşta Bekleme (İHA·saniye)",
    }
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6))
    for ax, m in zip(axes, ["time_s", "redundant_visits", "idle_uav_s"]):
        for k, (arch, name) in enumerate(archs):
            ax.bar(x + (k - 0.5) * w, results[arch][m], w, label=name,
                   color=["#55a868", "#4c72b0"][k])
        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=9)
        ax.set_title(titles[m], fontsize=10)
        ax.grid(True, axis="y", alpha=0.3)
    axes[0].legend()
    fig.suptitle("Alt Grup Kopması (U3–U5 kopuk) — 10 senaryo ortalaması", fontsize=11)
    plt.tight_layout()
    plt.savefig(os.path.join(RESULTS_DIR, "exp6_partition.png"), dpi=150)
    plt.close()


def main() -> None:
    rows: list[dict] = []
    print("=== TÜM DENEYLER BAŞLATILIYOR ===\n")
    exp1_scalability(rows)
    exp2_formation_vs_fast_scan(rows)
    exp3_centralized_vs_distributed(rows)
    exp4_fault_tolerance(rows)
    exp5_comm_degradation(rows)
    exp6_partition(rows)

    csv_path = os.path.join(RESULTS_DIR, "experiment_summary.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print(f"\nTamamlandı! 6 grafik ve özet tablo '{RESULTS_DIR}' klasörüne kaydedildi.")


if __name__ == "__main__":
    main()
