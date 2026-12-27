"""Superbike (BMW M 1000 RR WorldSBK class) vehicle, sensor, and controller configuration."""
from dataclasses import dataclass, field
from typing import Tuple

@dataclass
class WheelConfig:
    name: str
    radius: float
    inertia: float
    brake_gain: float
    max_pressure: float
    max_pressure_rate: float

@dataclass
class BikeConfig:
    mass: float = 242.0            # 174 kg wet Superbike + 68 kg rider [kg]
    wheelbase: float = 1.478       # [m] BMW M 1000 RR SBK swingarm wheelbase
    cg_height: float = 0.605       # [m] BMW M 1000 RR SBK CG height
    gear_ratios: Tuple[float, ...] = (13.45, 10.65, 8.80, 7.50, 6.55, 5.85)
    upshift_rpm: float = 15100.0
    downshift_rpm: float = 10200.0
    front: WheelConfig = field(default_factory=lambda: WheelConfig(
        name="front", radius=0.305, inertia=0.58,
        brake_gain=68.0, max_pressure=16.0, max_pressure_rate=115.0))
    rear: WheelConfig = field(default_factory=lambda: WheelConfig(
        name="rear", radius=0.315, inertia=0.82,
        brake_gain=36.0, max_pressure=12.0, max_pressure_rate=95.0))

@dataclass
class SlipTargetConfig:
    front_low: float = 0.13
    rear_low: float = 0.13
    front_mid: float = 0.09
    rear_mid: float = 0.09
    lean_break: float = 20.0
    lean_zero: float = 58.0

@dataclass
class LQRWeights:
    q_slip: float = 2.4
    q_int: float = 0.08
    r_press: float = 2.5e-7

@dataclass
class SystemConfig:
    dt: float = 0.002
    ride_mode: str = "race"   # "race" or "wet"
    bike: BikeConfig = field(default_factory=lambda: BikeConfig())
    slip: SlipTargetConfig = field(default_factory=lambda: SlipTargetConfig())
    lqr: LQRWeights = field(default_factory=lambda: LQRWeights())
    input_deadband: float = 0.02
    min_speed: float = 1.5
    g: float = 9.81

import numpy as np


@dataclass
class SensorInput:
    omega_front: float
    omega_rear: float
    a_long: float
    lean_deg: float
    throttle: float
    brake: float
    rpm: float = 0.0

class TorqueMap:
    # Calibrado para BMW M 1000 RR SBK (4 cilindros em linha ShiftCam, limite FIM ~15100 rpm)
    _RPM = np.array([3000.0, 5000.0, 7000.0, 9000.0, 11000.0, 13000.0, 14500.0, 15500.0])
    _TORQUE = np.array([62.0, 80.0, 96.0, 109.0, 115.0, 117.0, 112.0, 102.0])
    _EB = np.array([7.5, 11.5, 16.5, 21.0, 26.0, 31.0, 36.5, 41.0])

    def at(self, rpm: float) -> float:
        return float(np.interp(rpm, self._RPM, self._TORQUE))

    def engine_brake_at(self, rpm: float) -> float:
        return float(np.interp(rpm, self._RPM, self._EB))
