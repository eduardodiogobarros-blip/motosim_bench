import os
import sys
import threading
import subprocess
import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext

HERE = os.path.dirname(os.path.abspath(__file__))
TESTS_DIR = os.path.abspath(os.path.join(HERE, "..", "tests"))
sys.path.insert(0, os.path.join(TESTS_DIR, "Simulation Models"))

from race_engine import list_folder_models
from batch_runner import run_batch_simulation

class SBKSimulatorGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MotoSim Bench — Motorcycle Dynamics & Control Simulator")
        self.geometry("1040x760")
        self.configure(bg="#181825")

        self.circuits_avail = list_folder_models("Circuits")
        self.vehicles_avail = list_folder_models("Vehicle models")
        self.riders_avail = list_folder_models("Rider models")
        self.tyres_avail = list_folder_models("Tyre Models")
        self.tcs_avail = list_folder_models("Traction Control Models")

        self.configs = []
        self._build_ui()
        self._load_default_comparison()
        self._on_tc_changed()

    def _build_ui(self):
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("TFrame", background="#181825")
        style.configure("TLabelframe", background="#1e1e2e", foreground="#89b4fa", font=("Helvetica", 10, "bold"))
        style.configure("TLabelframe.Label", background="#1e1e2e", foreground="#89b4fa")
        style.configure("TLabel", background="#1e1e2e", foreground="#cdd6f4", font=("Helvetica", 9))
        style.configure("TButton", font=("Helvetica", 9, "bold"), padding=5)
        style.map("TCombobox", fieldbackground=[("disabled", "#2a2b3d"), ("readonly", "#313244")], foreground=[("disabled", "#6c7086"), ("readonly", "#ffffff")])

        top_bar = ttk.Frame(self)
        top_bar.pack(fill="x", padx=12, pady=(10, 4))
        tk.Label(top_bar, text="MotoSim Bench — Motorcycle Dynamics & Control Simulator", bg="#181825", fg="#89b4fa", font=("Helvetica", 14, "bold")).pack(side="left")

        main_pane = ttk.Frame(self)
        main_pane.pack(fill="both", expand=True, padx=12, pady=6)

        left_frame = ttk.LabelFrame(main_pane, text="1. Select Circuits & Race Length", padding=10)
        left_frame.pack(side="left", fill="y", padx=(0, 8))

        tk.Label(left_frame, text="Number of Laps (1 = Sprint, 20 = Full Race):", bg="#1e1e2e", fg="#cdd6f4").pack(anchor="w")
        self.laps_var = tk.StringVar(value="20")
        tk.Entry(left_frame, textvariable=self.laps_var, width=10, bg="#313244", fg="#ffffff", insertbackground="white").pack(anchor="w", pady=(2, 10))

        tk.Label(left_frame, text="Circuits to Simulate (Check one or more):", bg="#1e1e2e", fg="#cdd6f4").pack(anchor="w", pady=(0, 4))
        self.circuit_vars = {}
        for c in self.circuits_avail:
            var = tk.BooleanVar(value=("portimao" in c.lower()))
            cb = tk.Checkbutton(
                left_frame, text=c, variable=var,
                bg="#1e1e2e", fg="#cdd6f4", selectcolor="#313244",
                activebackground="#1e1e2e", activeforeground="#89b4fa"
            )
            cb.pack(anchor="w", pady=2)
            self.circuit_vars[c] = var

        right_frame = ttk.LabelFrame(main_pane, text="2. Comparison Setups (Add 2 or More Setups to Compare)", padding=10)
        right_frame.pack(side="left", fill="both", expand=True)

        form = ttk.Frame(right_frame)
        form.pack(fill="x", pady=(0, 8))

        self.tc_var = tk.StringVar(value=self.tcs_avail[0] if self.tcs_avail else "")
        self.tyre_var = tk.StringVar(value=self.tyres_avail[0] if self.tyres_avail else "")
        self.veh_var = tk.StringVar(value=self.vehicles_avail[0] if self.vehicles_avail else "")
        self.rid_var = tk.StringVar(value=self.riders_avail[0] if self.riders_avail else "")
        self.tc_level_var = tk.StringVar(value="-")
        self.label_var = tk.StringVar(value="")
        self.lap_schedule_var = tk.StringVar(value="")

        fields = [
            ("Traction Control:", self.tc_var, self.tcs_avail),
            ("Tyre Model:", self.tyre_var, self.tyres_avail),
            ("Vehicle Model:", self.veh_var, self.vehicles_avail),
            ("Rider Model:", self.rid_var, self.riders_avail),
        ]
        for idx, (lbl, var, opts) in enumerate(fields):
            ttk.Label(form, text=lbl).grid(row=idx // 2, column=(idx % 2) * 2, sticky="w", padx=4, pady=3)
            cb = ttk.Combobox(form, textvariable=var, values=opts, state="readonly", width=26)
            cb.grid(row=idx // 2, column=(idx % 2) * 2 + 1, sticky="w", padx=4, pady=3)
            if lbl == "Traction Control:":
                cb.bind("<<ComboboxSelected>>", self._on_tc_changed)

        ttk.Label(form, text="Default TC Level (1-8):").grid(row=2, column=0, sticky="w", padx=4, pady=3)
        self.lvl_combo = ttk.Combobox(form, textvariable=self.tc_level_var, values=[str(i) for i in range(1, 9)], state="disabled", width=6)
        self.lvl_combo.grid(row=2, column=1, sticky="w", padx=4, pady=3)

        ttk.Label(form, text="Custom Name (optional):").grid(row=2, column=2, sticky="w", padx=4, pady=3)
        tk.Entry(form, textvariable=self.label_var, width=26, bg="#313244", fg="#ffffff", insertbackground="white").grid(row=2, column=3, sticky="w", padx=4, pady=3)

        ttk.Label(form, text="Marelli Per-Lap Levels:").grid(row=3, column=0, sticky="w", padx=4, pady=3)
        self.sched_entry = tk.Entry(form, textvariable=self.lap_schedule_var, width=42, bg="#313244", fg="#a6e3a1", disabledbackground="#2a2b3d", disabledforeground="#6c7086", insertbackground="white", state="disabled")
        self.sched_entry.grid(row=3, column=1, columnspan=2, sticky="w", padx=4, pady=3)
        self.sched_entry.bind("<FocusIn>", lambda _e: self.lap_schedule_var.set("") if "e.g." in self.lap_schedule_var.get() else None)
        self.sched_btn = ttk.Button(form, text="Configure Per-Lap Grid...", command=self._open_lap_scheduler, state="disabled")
        self.sched_btn.grid(row=3, column=3, sticky="w", padx=4, pady=3)

        btn_row = ttk.Frame(right_frame)
        btn_row.pack(fill="x", pady=4)
        ttk.Button(btn_row, text="+ Add Setup to Comparison", command=self._add_config).pack(side="left", padx=(0, 6))
        ttk.Button(btn_row, text="Remove Selected", command=self._remove_selected).pack(side="left", padx=(0, 6))
        ttk.Button(btn_row, text="Clear All Setups", command=self._load_default_comparison).pack(side="left")

        self.cfg_listbox = tk.Listbox(right_frame, height=6, bg="#313244", fg="#a6e3a1", font=("Consolas", 9), selectbackground="#45475a")
        self.cfg_listbox.pack(fill="x", pady=6)

        ctrl_bar = ttk.Frame(self)
        ctrl_bar.pack(fill="x", padx=12, pady=4)
        self.run_btn = tk.Button(
            ctrl_bar, text="RUN SIMULATION", command=self._start_simulation,
            bg="#1c69d4", fg="white", font=("Helvetica", 11, "bold"), padx=16, pady=6, relief="flat"
        )
        self.run_btn.pack(side="left")

        self.open_btn = tk.Button(
            ctrl_bar, text="Open Telemetry Folder", command=self._open_telemetry_folder,
            bg="#313244", fg="#cdd6f4", font=("Helvetica", 9, "bold"), padx=12, pady=6, relief="flat"
        )
        self.open_btn.pack(side="left", padx=10)

        log_frame = ttk.LabelFrame(self, text="Live Simulation Telemetry & Progress", padding=8)
        log_frame.pack(fill="both", expand=True, padx=12, pady=(4, 12))
        self.log_box = scrolledtext.ScrolledText(log_frame, height=12, bg="#11111b", fg="#cdd6f4", font=("Consolas", 9))
        self.log_box.pack(fill="both", expand=True)
        self.last_out_dir = os.path.join(TESTS_DIR, "Telemetry")

    def _on_tc_changed(self, _event=None):
        is_marelli = "Marelli" in self.tc_var.get()
        if is_marelli:
            self.lvl_combo.config(state="readonly")
            if self.tc_level_var.get() == "-":
                self.tc_level_var.set("3")
            self.sched_entry.config(state="normal")
            self.sched_btn.config(state="normal")
            if not self.lap_schedule_var.get().strip():
                self.lap_schedule_var.set("e.g. 2,3,4... (blank = Default Level)")
        else:
            self.tc_level_var.set("-")
            self.lvl_combo.config(state="disabled")
            self.lap_schedule_var.set("")
            self.sched_entry.config(state="disabled")
            self.sched_btn.config(state="disabled")

    def _open_lap_scheduler(self):
        try:
            nl = max(1, int(self.laps_var.get()))
        except ValueError:
            messagebox.showerror("Invalid Laps", "Enter a valid number of laps first.")
            return

        existing = [int(x.strip()) for x in self.lap_schedule_var.get().split(",") if x.strip().isdigit()]
        default_lvl = int(self.tc_level_var.get()) if self.tc_level_var.get().isdigit() else 3
        levels = [existing[i] if i < len(existing) else default_lvl for i in range(nl)]

        win = tk.Toplevel(self)
        win.title(f"Magneti Marelli Per-Lap TC Intrusion Map (1=Low .. 8=High) — {nl} Laps")
        win.configure(bg="#1e1e2e")
        win.geometry("560x420")

        tk.Label(win, text="Set TC Intrusion Level (1 to 8) for each lap:", bg="#1e1e2e", fg="#89b4fa", font=("Helvetica", 10, "bold")).pack(pady=(10, 4))
        grid_frame = tk.Frame(win, bg="#1e1e2e")
        grid_frame.pack(fill="both", expand=True, padx=14, pady=6)

        lap_vars = []
        cols = 5
        for i in range(nl):
            r, c = divmod(i, cols)
            cell = tk.Frame(grid_frame, bg="#1e1e2e")
            cell.grid(row=r, column=c, padx=6, pady=4, sticky="w")
            tk.Label(cell, text=f"L{i+1:02d}:", bg="#1e1e2e", fg="#cdd6f4", font=("Consolas", 9)).pack(side="left")
            v = tk.StringVar(value=str(levels[i]))
            ttk.Combobox(cell, textvariable=v, values=[str(k) for k in range(1, 9)], state="readonly", width=3).pack(side="left", padx=2)
            lap_vars.append(v)

        def save_sched():
            self.lap_schedule_var.set(",".join(v.get() for v in lap_vars))
            win.destroy()

        ttk.Button(win, text="Apply Per-Lap Schedule", command=save_sched).pack(pady=10)

    def _load_default_comparison(self):
        self.configs.clear()
        self.cfg_listbox.delete(0, tk.END)

    def _append_cfg(self, label, tc, tyre, veh, rid, tc_level=3, lap_levels=None):
        item = {"label": label, "tc": tc, "tyre": tyre, "vehicle": veh, "rider": rid, "tc_level": int(tc_level), "lap_levels": lap_levels}
        self.configs.append(item)
        tag = f" (Per-Lap: {lap_levels[0]}->{lap_levels[-1]})" if lap_levels else (f" (Lvl {tc_level})" if "Marelli" in tc else "")
        self.cfg_listbox.insert(tk.END, f"[{label}]  TC: {tc}{tag} | Tyre: {tyre} | Bike: {veh}")

    def _add_config(self):
        tc = self.tc_var.get()
        tyre = self.tyre_var.get()
        veh = self.veh_var.get()
        rid = self.rid_var.get()
        is_m = "Marelli" in tc
        lvl = int(self.tc_level_var.get()) if (is_m and self.tc_level_var.get().isdigit()) else 3
        raw_sched = self.lap_schedule_var.get().strip()
        parsed = [int(x.strip()) for x in raw_sched.split(",") if x.strip().isdigit()] if (is_m and raw_sched and "e.g." not in raw_sched) else []
        try:
            nl = max(1, int(self.laps_var.get()))
        except ValueError:
            nl = 20
        sched = ([parsed[i] if i < len(parsed) else lvl for i in range(nl)]) if parsed else None
        tag = f" (Maps {sched[0]}->{sched[-1]})" if sched else (f" (Lvl {lvl})" if is_m else "")
        lbl = self.label_var.get().strip() or f"{tc.replace('.py', '')}{tag}"
        self._append_cfg(lbl, tc, tyre, veh, rid, lvl, sched)
        self.label_var.set("")

    def _remove_selected(self):
        sel = self.cfg_listbox.curselection()
        if sel:
            idx = sel[0]
            self.cfg_listbox.delete(idx)
            self.configs.pop(idx)

    def _log(self, msg):
        self.after(0, lambda: (self.log_box.insert(tk.END, msg + "\n"), self.log_box.see(tk.END)))

    def _open_telemetry_folder(self):
        subprocess.Popen(["xdg-open", self.last_out_dir])

    def _start_simulation(self):
        try:
            n_laps = int(self.laps_var.get())
            if n_laps < 1:
                raise ValueError
        except ValueError:
            messagebox.showerror("Invalid Laps", "Please enter a valid positive integer for number of laps.")
            return

        selected = [(c, "wet" in c.lower()) for c, v in self.circuit_vars.items() if v.get()]
        if not selected:
            messagebox.showerror("No Circuit Selected", "Please select at least one circuit.")
            return
        if not self.configs:
            messagebox.showerror("No Setup Selected", "Please add at least one simulation setup.")
            return

        self.run_btn.config(state="disabled", text="RUNNING...")
        self.log_box.delete("1.0", tk.END)

        def worker():
            try:
                out_dir = run_batch_simulation(selected, n_laps, list(self.configs), log_callback=self._log)
                self.last_out_dir = out_dir
            except Exception as e:
                self._log(f"\nERROR: {e}")
            finally:
                self.after(0, lambda: self.run_btn.config(state="normal", text="RUN SIMULATION"))

        threading.Thread(target=worker, daemon=True).start()

if __name__ == "__main__":
    app = SBKSimulatorGUI()
    app.mainloop()
