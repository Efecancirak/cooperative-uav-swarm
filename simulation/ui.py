"""
Sunum arayüzü: simülasyonu düğmelerle yönetir.

Çalıştırma:  python simulation/ui.py

  - Hazır senaryolar tek tıkla başlar.
  - Uçuş sürerken İHA düşürülebilir, iletişim koparılıp geri bağlanabilir.
  - Boşluk tuşu: başlat/duraklat, R: baştan başlat.
"""
from __future__ import annotations
from dataclasses import replace
import os
import sys

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

try:
    import tkinter as tk
    from tkinter import filedialog, ttk
except ModuleNotFoundError:
    sys.exit("Bu arayüz için tkinter gerekli. Bunun yerine şunu çalıştırabilirsiniz: python simulation/run.py")

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from simulation.view import VIEW_DEFAULT, VIEW_TOP, SwarmView
from src.simulator import SimConfig, SwarmSimulator

ARCHITECTURES = {"Dağıtık": "distributed", "Merkezi": "centralized"}
MODES = {
    "Hızlı tarama": ("fast_scan", "v"),
    "V formasyonu": ("formation", "v"),
    "Çizgi formasyonu": ("formation", "line"),
    "Daire formasyonu": ("formation", "circle"),
}
UAV_COUNTS = ("4", "6", "10")
SPEEDS = {"Yavaş": 250, "Normal": 90, "Hızlı": 15}  # kareler arası bekleme (ms)

LEADER_FAILURE_STEP = 35
PARTITION_START, PARTITION_END = 10, 60
FOREVER = 10**6  # kullanıcı geri bağlayana kadar süren kopma

# Hazır senaryolar: ad -> (mod, lider arızası, iletişim kopması)
PRESETS = {
    "Arızasız uçuş": ("Hızlı tarama", False, False),
    "Lider arızası": ("Hızlı tarama", True, False),
    "İletişim kopması": ("Hızlı tarama", False, True),
}

STATUS_FIELDS = ("Süre", "Görev", "Aktif İHA", "Çarpışma", "En yakın mesafe", "Mesaj")


def partition_group(num_uavs: int) -> tuple[int, ...]:
    """Kopan alt grup: sürünün numarası büyük olan yarısı (6 İHA'da U3, U4, U5)."""
    return tuple(range(num_uavs - num_uavs // 2, num_uavs))


class SwarmApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.running = False
        self.timer: str | None = None
        self.config = SimConfig(failure_events=())
        self.sim = SwarmSimulator(self.config)

        root.title("İHA Sürüsü Simülasyonu")
        root.geometry("1240x680")
        root.minsize(1000, 600)
        try:
            root.state("zoomed")  # Windows'ta tam ekran açılır
        except tk.TclError:
            pass

        style = ttk.Style(root)
        style.configure("TButton", padding=3)
        style.configure("Main.TButton", padding=5, font=("Segoe UI", 11, "bold"))
        style.configure("Value.TLabel", font=("Segoe UI", 15, "bold"))
        style.configure("Name.TLabel", foreground="gray40")
        style.configure("Title.TLabel", font=("Segoe UI", 12, "bold"))

        self.architecture = tk.StringVar(value="Dağıtık")
        self.mode = tk.StringVar(value="Hızlı tarama")
        self.uav_count = tk.StringVar(value="6")
        self.speed = tk.StringVar(value="Normal")
        self.target = tk.StringVar()
        self.title = tk.StringVar()
        self.status = {name: tk.StringVar(value="-") for name in STATUS_FIELDS}

        self._build_sidebar()
        self._build_main()
        root.bind("<space>", lambda _e: self.toggle_run())
        root.bind("<r>", lambda _e: self.restart())
        root.protocol("WM_DELETE_WINDOW", self.close)

        self.apply_settings()

    # ------------------------------------------------------------------
    # Pencere düzeni
    # ------------------------------------------------------------------
    def _build_sidebar(self) -> None:
        side = ttk.Frame(self.root, padding=8)
        side.pack(side="left", fill="y")

        box = ttk.LabelFrame(side, text="Hazır senaryolar", padding=6)
        box.pack(fill="x")
        box.columnconfigure((1, 2), weight=1)
        for row, name in enumerate(PRESETS):
            ttk.Label(box, text=name).grid(row=row, column=0, sticky="w", padx=(0, 6))
            for column, architecture in enumerate(ARCHITECTURES, start=1):
                ttk.Button(box, text=architecture, width=8, takefocus=False,
                           command=lambda n=name, a=architecture: self.start_preset(n, a),
                           ).grid(row=row, column=column, sticky="ew", padx=1, pady=1)
        ttk.Label(box, text="Formasyon").grid(row=len(PRESETS), column=0, sticky="w", padx=(0, 6))
        shapes = ttk.Frame(box)
        shapes.grid(row=len(PRESETS), column=1, columnspan=2, sticky="ew")
        for text, mode in (("V", "V formasyonu"), ("Çizgi", "Çizgi formasyonu"), ("Daire", "Daire formasyonu")):
            ttk.Button(shapes, text=text, width=5, takefocus=False,
                       command=lambda m=mode: self.start_formation(m),
                       ).pack(side="left", fill="x", expand=True, padx=1, pady=1)

        box = ttk.LabelFrame(side, text="Kontrol", padding=6)
        box.pack(fill="x", pady=(8, 0))
        self.run_button = ttk.Button(box, text="Başlat", style="Main.TButton",
                                     takefocus=False, command=self.toggle_run)
        self.run_button.pack(fill="x")
        ttk.Button(box, text="Baştan başlat", takefocus=False,
                   command=self.restart).pack(fill="x", pady=(3, 0))
        self._combo_row(box, "Hız", self.speed, tuple(SPEEDS), None)

        box = ttk.LabelFrame(side, text="Uçuş sırasında müdahale", padding=6)
        box.pack(fill="x", pady=(8, 0))
        self.leader_button = ttk.Button(box, text="Lideri düşür", takefocus=False,
                                        command=self.fail_leader)
        self.leader_button.pack(fill="x")
        row = ttk.Frame(box)
        row.pack(fill="x", pady=3)
        self.target_box = ttk.Combobox(row, textvariable=self.target, state="readonly", width=6)
        self.target_box.pack(side="left")
        self.fail_button = ttk.Button(row, text="Seçili İHA'yı düşür", takefocus=False,
                                      command=self.fail_selected)
        self.fail_button.pack(side="left", fill="x", expand=True, padx=(4, 0))
        self.link_button = ttk.Button(box, text="İletişimi kopar", takefocus=False,
                                      command=self.toggle_link)
        self.link_button.pack(fill="x")

        box = ttk.LabelFrame(side, text="Ayarlar (değişince baştan başlar)", padding=6)
        box.pack(fill="x", pady=(8, 0))
        self._combo_row(box, "Mimari", self.architecture, tuple(ARCHITECTURES), self.apply_settings)
        self._combo_row(box, "Uçuş", self.mode, tuple(MODES), self.apply_settings)
        self._combo_row(box, "İHA sayısı", self.uav_count, UAV_COUNTS, self.apply_settings)
        ttk.Button(box, text="Görev yerlerini değiştir", takefocus=False,
                   command=self.new_map).pack(fill="x", pady=(3, 0))

    @staticmethod
    def _combo_row(parent, label: str, variable: tk.StringVar, values, on_change) -> None:
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=(3, 0))
        ttk.Label(row, text=label, width=10).pack(side="left")
        combo = ttk.Combobox(row, textvariable=variable, values=values, state="readonly", width=16)
        combo.pack(side="left", fill="x", expand=True)

        def selected(_event) -> None:
            combo.selection_clear()
            parent.focus_set()  # boşluk tuşu yeniden başlat/duraklat için çalışsın
            if on_change:
                on_change()

        combo.bind("<<ComboboxSelected>>", selected)

    def _build_main(self) -> None:
        main = ttk.Frame(self.root, padding=(0, 8, 8, 8))
        main.pack(side="left", fill="both", expand=True)

        top = ttk.Frame(main)
        top.pack(fill="x")
        ttk.Label(top, textvariable=self.title, style="Title.TLabel").pack(side="left")
        ttk.Button(top, text="Görüntüyü kaydet", takefocus=False,
                   command=self.save_image).pack(side="right")
        ttk.Button(top, text="Üstten bak", takefocus=False,
                   command=lambda: self.change_view(VIEW_TOP)).pack(side="right", padx=4)
        ttk.Button(top, text="Yandan bak", takefocus=False,
                   command=lambda: self.change_view(VIEW_DEFAULT)).pack(side="right")

        bar = ttk.Frame(main, padding=(0, 6))
        bar.pack(fill="x")
        for i, name in enumerate(STATUS_FIELDS):
            cell = ttk.Frame(bar)
            cell.grid(row=0, column=i, sticky="w")
            bar.columnconfigure(i, weight=1, uniform="status")
            ttk.Label(cell, text=name, style="Name.TLabel").pack(anchor="w")
            ttk.Label(cell, textvariable=self.status[name], style="Value.TLabel").pack(anchor="w")

        # Alt alan önce yerleşir ki küçük ekranda çizim daralsın, kayıtlar kaybolmasın
        self.log = tk.Text(main, height=4, state="disabled", wrap="word", font=("Consolas", 9),
                           relief="flat", background="gray95")
        self.log.pack(side="bottom", fill="x")

        figure = Figure(figsize=(8, 5))
        axes = figure.add_subplot(111, projection="3d")
        figure.subplots_adjust(top=0.97, bottom=0.05, left=0.0, right=1.0)
        axes.set_box_aspect((4, 4, 3), zoom=1.04)
        self.canvas = FigureCanvasTkAgg(figure, master=main)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self.view = SwarmView(figure, axes, banner_y=0.97)
        self.view.add_legend(figure)

    # ------------------------------------------------------------------
    # Senaryo seçimi
    # ------------------------------------------------------------------
    def start_preset(self, name: str, architecture: str) -> None:
        mode, leader_fails, link_breaks = PRESETS[name]
        self._select(architecture, mode)
        self.load(
            self._config(
                failure_events=((LEADER_FAILURE_STEP, 0),) if leader_fails else (),
                partition_events=((PARTITION_START, PARTITION_END, partition_group(6)),) if link_breaks else (),
            ),
            title=f"{name}, {architecture.lower()} mimari",
        )
        self.set_running(True)

    def start_formation(self, mode: str) -> None:
        self._select("Dağıtık", mode)
        self.load(self._config(), title=mode)
        self.set_running(True)

    def _select(self, architecture: str, mode: str) -> None:
        self.architecture.set(architecture)
        self.mode.set(mode)
        self.uav_count.set("6")

    def apply_settings(self) -> None:
        """Ayarlardan yeni bir uçuş hazırlar; Başlat'a basılınca uçar."""
        title = f"{self.architecture.get()} mimari, {self.mode.get().lower()}, {self.uav_count.get()} İHA"
        self.load(self._config(), title=title)

    def _config(self, **events) -> SimConfig:
        mode, shape = MODES[self.mode.get()]
        return SimConfig(
            num_uavs=int(self.uav_count.get()),
            num_tasks=12,
            architecture=ARCHITECTURES[self.architecture.get()],
            mode=mode,
            formation_shape=shape,
            failure_events=events.get("failure_events", ()),
            partition_events=events.get("partition_events", ()),
            seed=self.config.seed,
        )

    def new_map(self) -> None:
        self.load(replace(self.config, seed=self.config.seed + 1), title=self.title.get())

    def restart(self) -> None:
        self.load(self.config, title=self.title.get())
        self.set_running(True)

    def load(self, config: SimConfig, title: str) -> None:
        self.set_running(False)
        self.config = config  # müdahaleler buna yazılmaz; "Baştan başlat" temiz başlar
        self.sim = SwarmSimulator(config)
        self.title.set(title)
        self.view.reset(VIEW_TOP if config.mode == "formation" else VIEW_DEFAULT)
        self.refresh()

    # ------------------------------------------------------------------
    # Çalıştırma döngüsü
    # ------------------------------------------------------------------
    def set_running(self, running: bool) -> None:
        self.running = running
        if self.timer is not None:
            self.root.after_cancel(self.timer)
            self.timer = None
        self.run_button.configure(text="Duraklat" if running else "Başlat")
        if running:
            self.timer = self.root.after(1, self.tick)

    def toggle_run(self) -> None:
        if self.sim.done:
            self.restart()
        else:
            self.set_running(not self.running)

    def tick(self) -> None:
        self.timer = None
        self.sim.step()
        self.refresh()
        if self.sim.done:
            self.set_running(False)
        elif self.running:
            self.timer = self.root.after(SPEEDS[self.speed.get()], self.tick)

    # ------------------------------------------------------------------
    # Uçuş sırasında müdahale
    # ------------------------------------------------------------------
    def fail_leader(self) -> None:
        leader = next((u.uav_id for u in self.sim.uavs if u.active and u.is_leader), None)
        if leader is not None:
            self.fail_uav(leader)

    def fail_selected(self) -> None:
        if self.target.get():
            self.fail_uav(int(self.target.get()[1:]))

    def fail_uav(self, uav_id: int) -> None:
        event = (self.sim.step_count, uav_id)
        self._intervene(failure_events=self.sim.cfg.failure_events + (event,))

    def toggle_link(self) -> None:
        now, events = self.sim.step_count, self.sim.cfg.partition_events
        if self._link_broken():
            # Süren kopmayı şimdi bitir
            events = tuple((a, now if a <= now < b else b, g) for a, b, g in events)
        else:
            events += ((now, FOREVER, partition_group(self.sim.cfg.num_uavs)),)
        self._intervene(partition_events=events)

    def _link_broken(self) -> bool:
        now = self.sim.step_count
        return any(a <= now < b for a, b, _ in self.sim.cfg.partition_events)

    def _intervene(self, **events) -> None:
        """Olayı simülasyona ekler. Duraklatılmışsa etkisi görülsün diye bir adım ilerletir."""
        if self.sim.done:
            return
        self.sim.cfg = replace(self.sim.cfg, **events)
        if not self.running:
            self.tick()

    # ------------------------------------------------------------------
    # Ekranı güncelleme
    # ------------------------------------------------------------------
    def refresh(self) -> None:
        summary = self.sim.get_summary()
        distance = summary["min_dist_m"]
        self.status["Süre"].set(f"{summary['time_s']:.1f} s")
        self.status["Görev"].set(f"{summary['completed_tasks']} / {summary['total_tasks']}")
        self.status["Aktif İHA"].set(f"{summary['active_uavs']} / {summary['total_uavs']}")
        self.status["Çarpışma"].set(str(summary["collisions"]))
        self.status["En yakın mesafe"].set(f"{distance:.1f} m" if distance >= 0 else "-")
        self.status["Mesaj"].set(str(summary["messages"]))

        active = [u for u in self.sim.uavs if u.active]
        names = [f"U{u.uav_id}" for u in active]
        self.target_box.configure(values=names)
        if self.target.get() not in names:
            self.target.set(names[-1] if names else "")

        can_fail = not self.sim.done and len(active) > 1
        has_leader = any(u.is_leader for u in active)
        self._enable(self.leader_button, can_fail and has_leader)
        self._enable(self.fail_button, can_fail)
        # Kopma, görev paylaşımını etkiler; formasyon modunda görev paylaşımı yoktur
        self._enable(self.link_button, not self.sim.done and self.sim.cfg.mode == "fast_scan")
        self.link_button.configure(text="Bağlantıyı geri getir" if self._link_broken() else "İletişimi kopar")

        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.insert("end", "\n".join(self.sim.event_log) or "Olay yok.")
        self.log.configure(state="disabled")
        self.log.see("end")

        self.view.draw(self.sim)
        self.canvas.draw()
        self.root.update_idletasks()  # hızlı modda da yazılar ve düğmeler güncel kalsın

    @staticmethod
    def _enable(button: ttk.Button, enabled: bool) -> None:
        button.state(["!disabled" if enabled else "disabled"])

    def change_view(self, view: tuple[float, float]) -> None:
        self.view.set_view(view)
        self.canvas.draw()

    def save_image(self) -> None:
        was_running = self.running
        self.set_running(False)
        path = filedialog.asksaveasfilename(
            title="Görüntüyü kaydet", defaultextension=".png", filetypes=[("PNG görüntüsü", "*.png")])
        if path:
            self.canvas.figure.savefig(path, dpi=200)
            self.canvas.draw()
        if was_running:
            self.set_running(True)

    def close(self) -> None:
        self.set_running(False)
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    SwarmApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
