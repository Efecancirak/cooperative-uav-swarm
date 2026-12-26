"""
Tüm deneyleri otomatik çalıştırır.

Her deney senaryosu 10 farklı rastgele görev yerleşimiyle (seed 0-9) koşturulur;
grafiklerde ORTALAMA ve hata çubuğu olarak STANDART SAPMA gösterilir.
Böylece sonuçların tek bir şanslı/şanssız senaryoya bağlı olmadığı görülebilir.

Çıktılar:
  results/exp1_scalability.png ... results/exp8_formation_adaptation.png
  results/exp2_area_map.png       (iki modun gördüğü arazi, örnek senaryo)
  results/experiment_summary.csv  (her senaryo için ortalama ve sapma)
"""
from __future__ import annotations
import csv
import os
import sys
from dataclasses import replace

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

SEEDS = list(range(10))  # her senaryo için 10 farklı rastgele görev yerleşimi

# Görülen arazi ölçümü: her İHA'nın yerdeki bu yarıçaplı daireyi gördüğü varsayılır
SENSOR_RADIUS_M = 10.0

# CSV'ye yazılacak metrikler (ortalama + standart sapma)
METRICS = [
    "time_s",
    "coverage_pct",
    "area_seen_pct",
    "completed_tasks",
    "active_uavs",
    "min_dist_m",
    "collisions",
    "avg_formation_error_m",
    "messages",
    "redundant_visits",
    "idle_uav_s",
]


def run_with_area(cfg: SimConfig) -> tuple[dict, np.ndarray]:
    """
    Simülasyonu çalıştırır ve arazinin ne kadarının görüldüğünü ölçer.

    Arazi 1x1 m karelere bölünür; her kare için bir İHA'nın o kareye uçuş boyunca
    en çok ne kadar yaklaştığı (yatay mesafe) tutulur. SENSOR_RADIUS_M içinde kalan
    kareler "görülmüş" sayılır. Yalnızca ölçüm yapar, sürünün davranışını etkilemez.
    """
    sim = SwarmSimulator(cfg)
    x, y = np.meshgrid(np.arange(0.5, cfg.arena_bounds[0]), np.arange(0.5, cfg.arena_bounds[1]))
    closest_sq = np.full(x.shape, np.inf)
    while True:
        for u in sim.uavs:
            if u.active:
                np.minimum(closest_sq, (x - u.position[0]) ** 2 + (y - u.position[1]) ** 2, out=closest_sq)
        if sim.done:
            break
        sim.step()
    closest = np.sqrt(closest_sq)
    summary = sim.get_summary()
    summary["area_seen_pct"] = seen_pct(closest, SENSOR_RADIUS_M)
    return summary, closest


def seen_pct(closest: np.ndarray, radius: float) -> float:
    return 100.0 * float((closest <= radius).mean())


def run_case(label: str, cfg: SimConfig, rows: list[dict]) -> dict:
    """Aynı ayarlarla senaryoyu her seed için çalıştırır, ortalama ve sapmayı döndürür."""
    runs = [run_with_area(replace(cfg, seed=sd))[0] for sd in SEEDS]

    stats: dict = {"experiment": label, "n_runs": len(runs)}
    for m in METRICS:
        values = np.array([r[m] for r in runs], dtype=float)
        stats[m] = round(float(values.mean()), 2)
        stats[f"{m}_std"] = round(float(values.std()), 2)
    # Görevlerin tamamının bittiği koşu oranı
    stats["full_success_pct"] = round(
        100.0 * sum(r["coverage_pct"] >= 100.0 for r in runs) / len(runs), 1
    )
    # En kötü durum: tüm koşulardaki en küçük İHA arası mesafe
    stats["min_dist_worst_m"] = round(min(r["min_dist_m"] for r in runs), 2)
    rows.append(stats)

    print(
        f"[OK] {label:44s} | Süre: {stats['time_s']:5.1f}±{stats['time_s_std']:4.1f}s | "
        f"Kapsama: %{stats['coverage_pct']:5.1f} | Çarpışma: {stats['collisions']:.1f} | "
        f"Mesaj: {stats['messages']:7.0f}"
    )
    return stats


def bar_with_error(ax, labels, stats_list, metric, color, title, ylim=None, ylabel=None):
    means = [s[metric] for s in stats_list]
    stds = [s[f"{metric}_std"] for s in stats_list]
    ax.bar(labels, means, yerr=stds, capsize=5, color=color,
           error_kw={"elinewidth": 1.2, "ecolor": "black", "alpha": 0.7})
    ax.set_title(title, fontsize=10)
    if ylim:
        ax.set_ylim(*ylim)
    if ylabel:
        ax.set_ylabel(ylabel)
    ax.grid(True, axis="y", alpha=0.3)


def footnote(fig) -> None:
    """Yerleşimi düzenler ve alt köşeye 'ortalama ± sapma' notunu ekler."""
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.text(0.99, 0.01, f"Ortalama ± standart sapma, {len(SEEDS)} senaryo",
             ha="right", va="bottom", fontsize=8, color="gray")


def exp1_scalability(rows: list[dict]) -> None:
    """Dağıtık ve merkezi mimarinin İHA sayısıyla nasıl ölçeklendiğini karşılaştırır."""
    uav_counts = [3, 5, 10, 20]
    archs = [
        ("distributed", "Dağıtık (CBBA)", "#55a868", "o"),
        ("centralized", "Merkezi", "#4c72b0", "s"),
    ]
    panels = [
        ("time_s", "Görev Tamamlanma Süresi", "Süre (s)"),
        ("messages", "Toplam Mesaj Sayısı", "Mesaj Sayısı"),
        ("idle_uav_s", "Boşta Bekleme", "İHA·saniye"),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6))
    for arch, name, color, marker in archs:
        stats = [
            run_case(
                f"Exp1_Scalability_{arch}_N={n}",
                SimConfig(num_uavs=n, num_tasks=15, architecture=arch,
                          mode="fast_scan", failure_events=()),
                rows,
            )
            for n in uav_counts
        ]
        for ax, (metric, _, _) in zip(axes, panels):
            ax.errorbar(uav_counts, [s[metric] for s in stats],
                        yerr=[s[f"{metric}_std"] for s in stats],
                        marker=marker, linewidth=2, capsize=5, color=color, label=name)

    for ax, (_, title, ylabel) in zip(axes, panels):
        ax.set_title(title, fontsize=10)
        ax.set_xticks(uav_counts)
        ax.set_xlabel("İHA Sayısı")
        ax.set_ylabel(ylabel)
        ax.set_ylim(bottom=0)
        ax.grid(True, alpha=0.3)
    axes[0].legend()
    fig.suptitle("Ölçeklenebilirlik: Merkezi ve Dağıtık Mimari (15 görev)", fontsize=11)
    footnote(fig)
    plt.savefig(os.path.join(RESULTS_DIR, "exp1_scalability.png"), dpi=150)
    plt.close()


def exp2_formation_vs_fast_scan(rows: list[dict]) -> None:
    modes = [("fast_scan", "Hızlı Tarama"), ("formation", "V-Formasyonu")]
    configs = [
        SimConfig(num_uavs=6, num_tasks=12, architecture="distributed",
                  mode=mode_key, failure_events=())
        for mode_key, _ in modes
    ]
    stats = [run_case(f"Exp2_Mode_{cfg.mode}", cfg, rows) for cfg in configs]

    # Görülen arazi, varsayılan sensör yarıçapına ne kadar bağlı?
    for cfg, (_, name) in zip(configs, modes):
        maps = [run_with_area(replace(cfg, seed=sd))[1] for sd in SEEDS]
        text = ", ".join(
            f"{r:g} m: %{np.mean([seen_pct(m, r) for m in maps]):.0f}" for r in (5.0, 10.0, 15.0)
        )
        print(f"     {name} - sensör yarıçapına göre görülen arazi: {text}")

    labels = [m[1] for m in modes]
    colors = ["steelblue", "seagreen"]
    fig, axes = plt.subplots(1, 4, figsize=(16, 4.2))
    bar_with_error(axes[0], labels, stats, "time_s", colors, "Görev Süresi (s)")
    bar_with_error(axes[1], labels, stats, "coverage_pct", colors, "Görev Kapsama (%)", ylim=(0, 110))
    bar_with_error(axes[2], labels, stats, "area_seen_pct", colors,
                   f"Görülen Arazi (%), sensör {SENSOR_RADIUS_M:g} m", ylim=(0, 110))
    # Hızlı taramada sürü bilerek dağıldığı için formasyon hatası tanımsızdır
    axes[3].bar(labels, [0.0, stats[1]["avg_formation_error_m"]],
                yerr=[0.0, stats[1]["avg_formation_error_m_std"]], capsize=5, color=colors,
                error_kw={"elinewidth": 1.2, "ecolor": "black", "alpha": 0.7})
    axes[3].text(0, 0.01, "tanımsız", ha="center", va="bottom", fontsize=9, color="gray")
    axes[3].set_title("Ort. Formasyon Hatası (m)", fontsize=10)
    axes[3].grid(True, axis="y", alpha=0.3)
    footnote(fig)
    plt.savefig(os.path.join(RESULTS_DIR, "exp2_formation_vs_fast_scan.png"), dpi=150)
    plt.close()

    plot_area_map(configs, labels)


def plot_area_map(configs: list[SimConfig], labels: list[str], seed: int = 0) -> None:
    """Tek bir senaryoda iki modun arazinin hangi kısmını gördüğünü yan yana çizer."""
    fig, axes = plt.subplots(1, 2, figsize=(11, 5.4), sharey=True)
    for ax, cfg, label in zip(axes, configs, labels):
        cfg = replace(cfg, seed=seed)
        summary, closest = run_with_area(cfg)
        ax.imshow(closest <= SENSOR_RADIUS_M, origin="lower", cmap="Greens", vmin=0, vmax=2,
                  extent=(0, cfg.arena_bounds[0], 0, cfg.arena_bounds[1]))
        points = np.array([t.position for t in SwarmSimulator(cfg).tasks])
        ax.scatter(points[:, 0], points[:, 1], marker="^", s=55, color="darkgreen", label="Gözlem noktası")
        ax.set_title(f"{label}: görülen arazi %{summary['area_seen_pct']:.0f}, süre {summary['time_s']:.1f} s",
                     fontsize=10)
        ax.set_xlabel("X (m)")
    axes[0].set_ylabel("Y (m)")
    axes[1].legend(loc="upper right", fontsize=8)
    fig.suptitle(f"Görülen Arazi (yeşil), sensör yarıçapı {SENSOR_RADIUS_M:g} m, tek senaryo (seed {seed})",
                 fontsize=11)
    fig.tight_layout()
    plt.savefig(os.path.join(RESULTS_DIR, "exp2_area_map.png"), dpi=150)
    plt.close()


def exp3_centralized_vs_distributed(rows: list[dict]) -> None:
    cases = [
        ("Merkezi\n(Arızasız)", "centralized", ()),
        ("Dağıtık\n(Arızasız)", "distributed", ()),
        ("Merkezi\n(Lider Arızası)", "centralized", ((25, 0),)),
        ("Dağıtık\n(Lider Arızası)", "distributed", ((25, 0),)),
    ]
    stats = [
        run_case(
            f"Exp3_{arch}_{'fail' if fail else 'ok'}",
            SimConfig(num_uavs=6, num_tasks=12, architecture=arch,
                      mode="fast_scan", failure_events=fail),
            rows,
        )
        for _, arch, fail in cases
    ]

    labels = [c[0] for c in cases]
    colors = ["#4c72b0", "#55a868", "#c44e52", "#55a868"]
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6))
    bar_with_error(axes[0], labels, stats, "coverage_pct", colors,
                   "Hata Toleransı: Görev Kapsama (%)", ylim=(0, 110), ylabel="Görev Kapsama (%)")
    bar_with_error(axes[1], labels, stats, "time_s", colors,
                   "Görev Süresi (s)", ylabel="Süre (s)")
    bar_with_error(axes[2], labels, stats, "messages", colors,
                   "İletişim Yükü: Toplam Mesaj", ylabel="Mesaj Sayısı")
    for ax in axes:
        ax.tick_params(axis="x", labelsize=9)
    footnote(fig)
    plt.savefig(os.path.join(RESULTS_DIR, "exp3_centralized_vs_distributed.png"), dpi=150)
    plt.close()


def exp4_fault_tolerance(rows: list[dict]) -> None:
    scenarios = [
        ("Arıza Yok", ()),
        ("Lider Arızası\n(Adım 25)", ((25, 0),)),
        ("Lider Arızası\n(Adım 40)", ((40, 0),)),
        ("Çoklu Arıza\n(U0+U1)", ((25, 0), (50, 1))),
    ]
    stats = [
        run_case(
            f"Exp4_Fault_{label.replace(chr(10), '_')}",
            SimConfig(num_uavs=6, num_tasks=12, architecture="distributed",
                      mode="fast_scan", failure_events=fail),
            rows,
        )
        for label, fail in scenarios
    ]

    labels = [s[0] for s in scenarios]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.5))
    bar_with_error(ax1, labels, stats, "coverage_pct", "teal",
                   "Araç/Lider Kaybı: Görev Tamamlanma Oranı (%)", ylim=(0, 110))
    bar_with_error(ax2, labels, stats, "time_s", "coral", "Araç/Lider Kaybı: Görev Süresi (s)")
    footnote(fig)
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
    stats = [
        run_case(
            f"Exp5_Comm_{label.split(chr(10))[0]}",
            SimConfig(num_uavs=6, num_tasks=12, architecture="distributed", mode="formation",
                      comm_range=comm_r, packet_loss=loss, delay_steps=delay, failure_events=()),
            rows,
        )
        for label, comm_r, loss, delay in scenarios
    ]

    labels = [s[0] for s in scenarios]
    fig, axes = plt.subplots(1, 3, figsize=(17, 4.8))
    bar_with_error(axes[0], labels, stats, "avg_formation_error_m", "indianred",
                   "Ort. Formasyon Hatası (m)", ylabel="Formasyon Hatası (m)")
    bar_with_error(axes[1], labels, stats, "time_s", "darkkhaki", "Görev Süresi (s)", ylabel="Süre (s)")
    bar_with_error(axes[2], labels, stats, "coverage_pct", "slateblue",
                   "Görev Kapsama (%)", ylim=(0, 110))
    for ax in axes:
        ax.tick_params(axis="x", labelsize=8)
    fig.suptitle("İletişim Bozulması (Formasyon Modu, Dağıtık)", fontsize=11)
    footnote(fig)
    plt.savefig(os.path.join(RESULTS_DIR, "exp5_comm_degradation.png"), dpi=150)
    plt.close()


def exp6_partition(rows: list[dict]) -> None:
    """
    Alt grup kopması: U3-U5 belirli bir süre U0-U2'den kopuk kalır, sonra yeniden birleşir.
    Dağıtık ve merkezi mimari aynı kopma senaryolarında karşılaştırılır.
    """
    group = (3, 4, 5)
    scenarios = [
        ("Kopma Yok", ()),
        ("Kısa Kopma\n(5 s)", ((10, 30, group),)),
        ("Orta Kopma\n(12.5 s)", ((10, 60, group),)),
        ("Kalıcı Kopma", ((10, 10**6, group),)),
    ]
    archs = [("distributed", "Dağıtık (CBBA)", "#55a868"), ("centralized", "Merkezi", "#4c72b0")]
    stats: dict[str, list[dict]] = {}
    for arch, _, _ in archs:
        stats[arch] = [
            run_case(
                f"Exp6_Partition_{arch}_{label.replace(chr(10), ' ')}",
                SimConfig(num_uavs=6, num_tasks=12, architecture=arch, mode="fast_scan",
                          failure_events=(), partition_events=events),
                rows,
            )
            for label, events in scenarios
        ]

    x = np.arange(len(scenarios))
    w = 0.38
    labels = [s[0] for s in scenarios]
    titles = {
        "time_s": "Görev Süresi (s)",
        "redundant_visits": "Boşa Ziyaret (başkasının bitirdiği göreve gitme)",
        "idle_uav_s": "Boşta Bekleme (İHA·saniye)",
    }
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6))
    for ax, m in zip(axes, titles):
        for k, (arch, name, color) in enumerate(archs):
            ax.bar(x + (k - 0.5) * w, [s[m] for s in stats[arch]], w,
                   yerr=[s[f"{m}_std"] for s in stats[arch]], capsize=4,
                   label=name, color=color,
                   error_kw={"elinewidth": 1.1, "ecolor": "black", "alpha": 0.7})
        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=9)
        ax.set_title(titles[m], fontsize=10)
        ax.grid(True, axis="y", alpha=0.3)
    axes[0].legend()
    fig.suptitle("Alt Grup Kopması (U3–U5 kopuk)", fontsize=11)
    footnote(fig)
    plt.savefig(os.path.join(RESULTS_DIR, "exp6_partition.png"), dpi=150)
    plt.close()


def exp7_comm_degradation_cbba(rows: list[dict]) -> None:
    """
    İletişim bozulmasının DAĞITIK GÖREV PAYLAŞIMINA (CBBA, hızlı tarama modu) etkisi.
    Deney 5 ile aynı iletişim koşulları kullanılır; orada formasyon, burada görev
    dağıtımı ölçülür. CBBA tabloları da paket kaybına ve gecikmeye maruz kalır.
    """
    scenarios = [
        ("İdeal\nR=60m\nL=0, D=0", 60.0, 0.0, 0),
        ("Kısa Menzil\nR=20m\nL=0, D=0", 20.0, 0.0, 0),
        ("Paket Kaybı\nR=45m\nL=%40, D=0", 45.0, 0.4, 0),
        ("Gecikme\nR=45m\nL=0, D=8", 45.0, 0.0, 8),
        ("Ağır Bozulma\nR=25m\nL=%40, D=8", 25.0, 0.4, 8),
    ]
    stats = [
        run_case(
            f"Exp7_CBBA_Comm_{label.split(chr(10))[0]}",
            SimConfig(num_uavs=6, num_tasks=12, architecture="distributed", mode="fast_scan",
                      comm_range=comm_r, packet_loss=loss, delay_steps=delay, failure_events=()),
            rows,
        )
        for label, comm_r, loss, delay in scenarios
    ]

    labels = [s[0] for s in scenarios]
    fig, axes = plt.subplots(1, 3, figsize=(17, 4.8))
    bar_with_error(axes[0], labels, stats, "time_s", "darkkhaki", "Görev Süresi (s)", ylabel="Süre (s)")
    bar_with_error(axes[1], labels, stats, "redundant_visits", "indianred",
                   "Boşa Ziyaret (başkasının bitirdiği göreve gitme)", ylabel="Adet")
    bar_with_error(axes[2], labels, stats, "messages", "slateblue",
                   "Toplam Mesaj", ylabel="Mesaj Sayısı")
    for ax in axes:
        ax.tick_params(axis="x", labelsize=8)
    fig.suptitle("İletişim Bozulması (Hızlı Tarama, Dağıtık CBBA Görev Paylaşımı)", fontsize=11)
    footnote(fig)
    plt.savefig(os.path.join(RESULTS_DIR, "exp7_comm_degradation_cbba.png"), dpi=150)
    plt.close()


RECOVERY_THRESHOLD_M = 0.5  # formasyon hatası bunun altına inince "toparlandı" sayılır


def exp8_formation_adaptation(rows: list[dict]) -> None:
    """
    Formasyonun İHA sayısına uyumu:
      a) farklı sürü büyüklükleri (4, 6, 10 İHA)
      b) görev sırasında İHA kaybı: kalan İHA'lar daha küçük bir V'ye geçer
    """
    scenarios = [
        ("4 İHA", 4, ()),
        ("6 İHA", 6, ()),
        ("10 İHA", 10, ()),
        ("6→5 İHA\n(lider kaybı)", 6, ((40, 0),)),
        ("6→4 İHA\n(iki kayıp)", 6, ((40, 0), (60, 1))),
    ]
    stats = []
    curves = []
    for label, n, fail in scenarios:
        cfg = SimConfig(num_uavs=n, num_tasks=12, architecture="distributed",
                        mode="formation", failure_events=fail)
        stats.append(run_case(f"Exp8_Formation_{label.replace(chr(10), ' ')}", cfg, rows))
        if not fail:
            continue

        # Arıza sonrası toparlanma: hatanın zaman içindeki değişimi
        histories = []
        for sd in SEEDS:
            sim = SwarmSimulator(replace(cfg, seed=sd))
            sim.run_headless()
            histories.append(sim.form_errors)
        for step, uav_id in fail:
            peaks = [h[step] for h in histories]
            recovery = [
                next(k for k, e in enumerate(h[step:]) if e < RECOVERY_THRESHOLD_M) * cfg.dt
                for h in histories
            ]
            print(f"     U{uav_id} kaybı (adım {step}): hata {np.mean(peaks):.2f} m'ye çıktı, "
                  f"{np.mean(recovery):.2f}±{np.std(recovery):.2f} s'de toparlandı "
                  f"(en uzun {max(recovery):.2f} s)")
        shortest = min(len(h) for h in histories)
        curves.append((label.replace("\n", " "), fail, cfg.dt,
                       np.mean([h[:shortest] for h in histories], axis=0)))

    labels = [s[0] for s in scenarios]
    colors = ["#4c72b0"] * 3 + ["#c44e52"] * 2
    fig, axes = plt.subplots(1, 3, figsize=(17, 4.8))
    bar_with_error(axes[0], labels, stats, "time_s", colors, "Görev Süresi (s)", ylabel="Süre (s)")
    bar_with_error(axes[1], labels, stats, "avg_formation_error_m", colors,
                   "Ort. Formasyon Hatası (m)", ylabel="Hata (m)")
    for ax in axes[:2]:
        ax.tick_params(axis="x", labelsize=8)

    for (name, _, dt, mean_err), color, style in zip(curves, ["#dd8452", "#c44e52"], ["-", "--"]):
        axes[2].plot(np.arange(len(mean_err)) * dt, mean_err, style, color=color, linewidth=2, label=name)
    for step, uav_id in scenarios[-1][2]:
        axes[2].axvline(step * SimConfig().dt, color="gray", linestyle=":", linewidth=1)
        axes[2].text(step * SimConfig().dt + 0.3, 6.6, f"U{uav_id} kaybı", fontsize=8, color="dimgray")
    axes[2].set_title("Arıza Sonrası Toparlanma (10 senaryo ortalaması)", fontsize=10)
    axes[2].set_xlabel("Zaman (s)")
    axes[2].set_ylabel("Formasyon Hatası (m)")
    axes[2].set_ylim(bottom=0)
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(fontsize=8, loc="center right")
    fig.suptitle("V-Formasyonunun İHA Sayısına Uyumu", fontsize=11)
    footnote(fig)
    plt.savefig(os.path.join(RESULTS_DIR, "exp8_formation_adaptation.png"), dpi=150)
    plt.close()


def main() -> None:
    rows: list[dict] = []
    print(f"=== TÜM DENEYLER BAŞLATILIYOR (her senaryo {len(SEEDS)} tekrar) ===\n")
    exp1_scalability(rows)
    exp2_formation_vs_fast_scan(rows)
    exp3_centralized_vs_distributed(rows)
    exp4_fault_tolerance(rows)
    exp5_comm_degradation(rows)
    exp6_partition(rows)
    exp7_comm_degradation_cbba(rows)
    exp8_formation_adaptation(rows)

    csv_path = os.path.join(RESULTS_DIR, "experiment_summary.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print(f"\nTamamlandı! 9 grafik ve özet tablo '{RESULTS_DIR}' klasörüne kaydedildi.")


if __name__ == "__main__":
    main()
