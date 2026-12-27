# MotoSim Bench — Modular Motorcycle Dynamics & Control Simulation Workbench

**MotoSim Bench** A non-linear Modular closed-loop motorcycle dynamics & control simulation workbench designed for race engineers, vehicle dynamicists, and control-systems developers. It provides a plug-and-play environment to benchmark traction control models, strategies, thermo-mechanical tire degradation, engine brake logic, tire compounds, rider aggression profiles, and multi-segment racing circuits across single-lap sprints or full multi-lap race distances. 

![MotoSim Bench Live Demo](assets/motosim_demo.gif)

---

## Why MotoSim Bench Is Built for Race Engineers

Trackside testing is expensive, limited by regulations, and subject to shifting ambient conditions. **MotoSim Bench** gives race engineers a deterministic, repeatable virtual test bench where every subsystem is cleanly decoupled:

* **True Plug-and-Play Modularity:** Circuits, vehicles, tires, riders, and ECU control models live in independent directories (`tests/`). Drop any new `.py` model into a folder and the workbench automatically discovers it—allowing you to run side-by-side A/B/C comparisons without touching the underlying physics engine.
* **Multi-Configuration & Per-Lap Strategy Testing:** Compare multiple setups simultaneously on the exact same virtual asphalt—whether testing two different tire compounds, comparing a WorldSBK-spec ECU against a production sportbike TC, or programming **per-lap traction control intrusion schedules (Maps 1–8)** to evaluate stint management strategies.
* **Actionable Engineering Outputs:** Every simulation run automatically generates a timestamped folder inside `tests/Telemetry/` containing:
  * **4-Panel Stint Comparison Charts (`.png`):** Lap-by-lap pace degradation, cumulative tire wear, carcass temperature against the optimal operating window, and slide-save events.
  * **High-Resolution 50 Hz Telemetry Logs (`.txt`):** Channel-by-channel traces including segment name, gear, RPM, ground speed, lean angle, rider vs. effective throttle, slip ratio, carcass slip angle, and surface temperature.
  * **Structured Lap-by-Lap Data (`.csv`):** Ready for external post-processing in Python, MATLAB, or trackside telemetry tools.

---

## Simulation Fidelity: How Faithfully It Represents Reality

Rather than relying on simplified point-mass lap-time approximations, **MotoSim Bench** solves coupled vehicle, powertrain, tire, and rider dynamics at **500 Hz (2 ms time step)**:

### 1. Coupled Thermo-Mechanical Tire Physics (`Tyre Models/`)
* **Non-Linear Pacejka & Combined-Slip Coupling:** Captures steep post-peak traction drop-off once longitudinal slip exceeds the elastic limit, lean-generated camber thrust, and combined-slip friction coupling that reduces forward drive capacity when cornering near 58° of lean.
* **Transient Carcass Relaxation:** Models sidewall wind-up and relaxation lengths so slip builds dynamically under torque spikes rather than jumping instantaneously.
* **Real-Time Thermal & Stint Degradation:** Tracks carcass temperature from 86 °C tire warmers against rolling hysteresis, camber flexing, surface scrub, and convective airflow cooling around the **88–98 °C optimal slick window**—while progressively softening carcass stiffness and narrowing the usable grip window as wear accumulates over a full race distance.

### 2. Race-Calibrated Vehicle & Powertrain Plant (`Vehicle models/`)
* **Full Longitudinal & Rotational Dynamics:** Calibrated to WorldSBK mass distribution, wheelbase, center-of-gravity height, front/rear wheel rotational inertias, dynamic weight transfer under braking/acceleration, aerodynamic drag, and downforce.
* **Powertrain & Chassis Interactions:** Features a 6-speed seamless gearbox, RPM-dependent torque and engine-braking curves up to the 15,100 rpm rev limit, tire cross-sectional profile radius compensation at high lean angles, and realistic combustion recovery lag plus suspension pitch unloading when abrupt ignition/fuel cuts occur.

### 3. Adaptive Virtual Rider (`Rider models/`)
* **Look-Ahead Trajectory & Braking Profiling:** Evaluates current corner radius, distance to the next braking zone, upcoming corner radius, and local tarmac grip to modulate braking pressure, lean rate, and throttle pickup smoothly.
* **Human Stint & Slide Response:** Progressively scales down riding aggression and maximum lean angle as rear tire wear climbs—and triggers realistic throttle-cut panic and caution windows whenever an uncontained rear slide exceeds safe limits.

---

## Repository Architecture

```text
MotoSim_Bench/
├── assets/
│   └── motosim_demo.gif                   # Live workbench demonstration
├── Simulator/
│   ├── sbk_simulator_gui.py               # Desktop GUI (Tkinter)
│   └── Launch_Workbench.sh                # One-click Ubuntu launcher
└── tests/
    ├── Circuits/                          # Portimão, Imola, Motegi, Sepang (Wet)
    ├── Vehicle models/                    # BMW M 1000 RR SBK chassis & powertrain plant
    ├── Tyre Models/                       # Coupled Pacejka & carcass thermal model
    ├── Rider models/                      # Look-ahead adaptive virtual rider (WorldSBK_rider.py)
    ├── Traction Control Models/           # WorldSBK Magneti Marelli ECU & Mid-Tier Sportbike TC
    ├── Simulation Models/                 # 500 Hz physics engine, batch runner & core types
    └── Telemetry/                         # Auto-generated timestamped CSVs, charts & 50 Hz logs
```

---

## Quick Start (Ubuntu / Linux)

1. **Install Dependencies:**
   ```bash
   sudo apt-get update && sudo apt-get install -y python3-tk python3-numpy python3-matplotlib
   ```

2. **Launch the Workbench:**
   ```bash
   python3 Simulator/sbk_simulator_gui.py
   ```
   *(Or run `./Simulator/Launch_Workbench.sh` directly.)*

3. **Run Your First Benchmark:**
   * Select one or more circuits on the left and enter the desired number of laps (`1` for a sprint benchmark, `20` for a full race stint).
   * Add two or more setups on the right (for example, comparing **Magneti Marelli WorldSBK ECU** at different intrusion levels against **Mid-Tier Sportbike TC**) and click **RUN SIMULATION**.
