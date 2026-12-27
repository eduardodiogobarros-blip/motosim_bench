import os
import csv
from datetime import datetime
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from race_engine import TESTS_DIR, load_circuit, build_controller, create_tyre_instance, simulate_lap

def run_batch_simulation(selected_circuits, n_laps, configs, log_callback=print):
    run_id = datetime.now().strftime(f"sim_{n_laps}laps_%Y%m%d_%H%M%S")
    out_dir = os.path.join(TESTS_DIR, "Telemetry", run_id)
    os.makedirs(out_dir, exist_ok=True)
    log_callback(f"=== Output folder: {out_dir} ===")

    all_rows = []
    tele_lines = [f"SBK SIMULATION SUITE — {n_laps} LAPS | {len(configs)} CONFIGURATIONS"]

    for circuit_file, is_wet in selected_circuits:
        track = load_circuit(circuit_file)
        c_name = circuit_file.replace(".py", "")
        mode_str = "wet" if is_wet else "race"

        states = []
        for cfg_item in configs:
            states.append({
                "label": cfg_item["label"],
                "ctrl": build_controller(cfg_item["tc"], mode_str, cfg_item.get("tc_level", 3)),
                "lap_levels": cfg_item.get("lap_levels", None),
                "tyre": create_tyre_instance(cfg_item["tyre"]),
                "vehicle": cfg_item["vehicle"],
                "rider": cfg_item["rider"],
                "wear": 0.0,
                "cum_time": 0.0,
                "laps": [],
            })

        log_callback("\n" + "=" * 132)
        log_callback(f"  CIRCUIT: {c_name.upper()} ({mode_str.upper()}) — {n_laps} LAP(S)")
        for idx, st in enumerate(states):
            tag = "REF" if idx == 0 else f"CMP-{idx}"
            log_callback(f"  [{tag}] {st['label']}")
        log_callback("=" * 132)

        if len(states) == 2:
            s0_short = states[0]["label"][:12]
            s1_short = states[1]["label"][:12]
            hdr = (
                f"{'Lap':>3} | {s0_short:>12} | {s1_short:>12} | {'Delta':>7} | {'CumGap':>7} | "
                f"{'Wear (1/2)':>13} | {'Temp (1/2)':>13} | {'RMSE (1/2)':>15} | {'Saves (1/2)':>11}"
            )
            log_callback(hdr)
            log_callback("-" * 132)
        else:
            hdr = (
                f"{'Lap':>3} | {'Setup':<26} | {'LapTime':>8} | {'Delta':>7} | {'CumGap':>7} | "
                f"{'Wear':>6} | {'Temp':>6} | {'RMSE':>7} | {'Saves':>5}"
            )
            log_callback(hdr)
            log_callback("-" * 132)

        tele_lines.append(f"\n==================== CIRCUIT: {c_name} ({mode_str.upper()}) ====================")
        key_laps = {1, max(1, n_laps // 2), n_laps}

        for lap_num in range(1, n_laps + 1):
            rec = lap_num in key_laps
            for st in states:
                if st["lap_levels"] and hasattr(st["ctrl"], "set_tc_level"):
                    lvl_now = st["lap_levels"][min(lap_num - 1, len(st["lap_levels"]) - 1)]
                    st["ctrl"].set_tc_level(lvl_now)
                res = simulate_lap(
                    st["ctrl"], track, st["vehicle"], st["rider"],
                    st["tyre"], st["wear"], is_wet, rec
                )
                st["wear"] = res["end_wear"]
                st["cum_time"] += res["lap_time"]
                st["laps"].append(res)

                all_rows.append([
                    c_name, mode_str, lap_num, st["label"],
                    round(res["lap_time"], 3), round(st["cum_time"], 3),
                    round(st["wear"] * 100.0, 2), round(res["avg_temp"], 1),
                    round(res["rmse"], 4), res["saves"]
                ])
                if rec:
                    tele_lines.append(f"\n--- {st['label']} | Lap {lap_num:02d} | {res['lap_time']:.2f}s | Wear {st['wear']*100:.1f}% ---")
                    tele_lines.extend(res["trace_50hz"])

            if len(states) == 2:
                r0 = states[0]["laps"][-1]
                r1 = states[1]["laps"][-1]
                d = r0["lap_time"] - r1["lap_time"]
                cg = states[0]["cum_time"] - states[1]["cum_time"]
                w_str = f"{states[0]['wear']*100:5.1f}/{states[1]['wear']*100:5.1f}%"
                t_str = f"{r0['avg_temp']:5.1f}/{r1['avg_temp']:5.1f}C"
                rm_str = f"{r0['rmse']:.4f}/{r1['rmse']:.4f}"
                sv_str = f"{r0['saves']:4d} / {r1['saves']:<4d}"
                log_callback(
                    f"{lap_num:3d} | {r0['lap_time']:11.2f}s | {r1['lap_time']:11.2f}s | "
                    f"{d:+6.2f}s | {cg:+6.2f}s | {w_str:>13} | {t_str:>13} | {rm_str:>15} | {sv_str:>11}"
                )
            else:
                ref_lap = states[0]["laps"][-1]["lap_time"]
                ref_cum = states[0]["cum_time"]
                for idx, st in enumerate(states):
                    r = st["laps"][-1]
                    d = 0.0 if idx == 0 else (r["lap_time"] - ref_lap)
                    cg = 0.0 if idx == 0 else (st["cum_time"] - ref_cum)
                    d_txt = "   REF " if idx == 0 else f"{d:+6.2f}s"
                    cg_txt = "   REF " if idx == 0 else f"{cg:+6.2f}s"
                    log_callback(
                        f"{lap_num:3d} | {st['label'][:26]:<26} | {r['lap_time']:7.2f}s | {d_txt:>7} | {cg_txt:>7} | "
                        f"{st['wear']*100:5.1f}% | {r['avg_temp']:5.1f}C | {r['rmse']:7.4f} | {r['saves']:5d}"
                    )
                log_callback("-" * 132)

        log_callback("-" * 132)
        if len(states) == 2:
            tot0, tot1 = states[0]["cum_time"], states[1]["cum_time"]
            cg_tot = tot0 - tot1
            w_tot = f"{states[0]['wear']*100:5.1f}/{states[1]['wear']*100:5.1f}%"
            t_tot = f"{np.mean([x['avg_temp'] for x in states[0]['laps']]):5.1f}/{np.mean([x['avg_temp'] for x in states[1]['laps']]):5.1f}C"
            rm_tot = f"{np.mean([x['rmse'] for x in states[0]['laps']]):.4f}/{np.mean([x['rmse'] for x in states[1]['laps']]):.4f}"
            sv_tot = f"{sum(x['saves'] for x in states[0]['laps']):4d} / {sum(x['saves'] for x in states[1]['laps']):<4d}"
            log_callback(
                f"TOT | {tot0:11.2f}s | {tot1:11.2f}s | {cg_tot:+6.2f}s | {cg_tot:+6.2f}s | "
                f"{w_tot:>13} | {t_tot:>13} | {rm_tot:>15} | {sv_tot:>11}"
            )
        else:
            ref_tot = states[0]["cum_time"]
            for idx, st in enumerate(states):
                cg_txt = "   REF " if idx == 0 else f"{st['cum_time'] - ref_tot:+6.2f}s"
                log_callback(
                    f"TOT | {st['label'][:26]:<26} | {st['cum_time']:7.2f}s | {'---':>7} | {cg_txt:>7} | "
                    f"{st['wear']*100:5.1f}% | {np.mean([x['avg_temp'] for x in st['laps']]):5.1f}C | "
                    f"{np.mean([x['rmse'] for x in st['laps']]):7.4f} | {sum(x['saves'] for x in st['laps']):5d}"
                )

        # Generate 4-panel chart
        fig, axes = plt.subplots(4, 1, figsize=(11, 13), sharex=True)
        laps_x = list(range(1, n_laps + 1))
        colors_list = ["#1f77b4", "#d62728", "#2ca02c", "#ff7f0e", "#9467bd", "#8c564b"]

        for idx, st in enumerate(states):
            col = colors_list[idx % len(colors_list)]
            lt = [r["lap_time"] for r in st["laps"]]
            wr = [r["end_wear"] * 100.0 for r in st["laps"]]
            tp = [r["avg_temp"] for r in st["laps"]]
            sv = [r["saves"] for r in st["laps"]]

            axes[0].plot(laps_x, lt, marker="o", color=col, linewidth=2, label=st["label"])
            axes[1].plot(laps_x, wr, marker="o", color=col, linewidth=2, label=st["label"])
            axes[2].plot(laps_x, tp, marker="o", color=col, linewidth=2, label=st["label"])
            axes[3].plot(laps_x, sv, marker="s", color=col, linewidth=2, label=st["label"])

        axes[0].set_ylabel("Lap Time (s)")
        axes[0].set_title(f"{c_name.upper()} ({mode_str.upper()}) — {n_laps}-Lap Multi-Configuration Comparison")
        axes[0].grid(True, alpha=0.3); axes[0].legend()

        axes[1].axhline(100.0, color="gray", linestyle=":")
        axes[1].set_ylabel("Tire Wear (%)"); axes[1].set_ylim(0, 105); axes[1].grid(True, alpha=0.3); axes[1].legend()

        axes[2].axhspan(88.0, 98.0, color="green", alpha=0.10, label="Optimal Window (88-98C)")
        axes[2].set_ylabel("Carcass Temp (C)"); axes[2].grid(True, alpha=0.3); axes[2].legend()

        axes[3].set_ylabel("Slide Saves"); axes[3].set_xlabel("Lap Number"); axes[3].set_xticks(laps_x)
        axes[3].grid(True, alpha=0.3); axes[3].legend()

        plt.tight_layout()
        plt.savefig(os.path.join(out_dir, f"{c_name}_{mode_str}_{n_laps}laps_charts.png"), dpi=150)
        plt.close(fig)

    csv_path = os.path.join(out_dir, "simulation_results.csv")
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Circuit", "Condition", "Lap", "Configuration", "Lap_Time_s", "Cum_Time_s", "Wear_Pct", "Avg_Temp_C", "Slip_RMSE", "Slide_Saves"])
        w.writerows(all_rows)

    with open(os.path.join(out_dir, "telemetry_50hz.txt"), "w") as f:
        f.write("\n".join(tele_lines))

    log_callback(f"\n=== DONE! All charts, CSV, and telemetry saved in:\n{out_dir} ===")
    return out_dir
