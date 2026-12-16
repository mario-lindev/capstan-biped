"""The proposed robot in one place: dimensions, drive, mass budget, parts list.

Every mass carries its source. "published" is a manufacturer figure, "cad" is
computed from the concept parts in cad/, "estimate" is a guess to be replaced
by a kitchen scale.
"""
from dataclasses import dataclass
from math import acos, atan2, pi, sqrt
from .model import Joint, Transmission

G = 9.81

# ODrive M8325s 100KV and S1, from docs.odriverobotics.com and the ODrive shop.
MOTOR_KT_NM_A = 0.083
MOTOR_KV_RPM_V = 100.0
MOTOR_MASS_KG = 0.840
MOTOR_DIAMETER_M = 0.092
MOTOR_DEPTH_M = 0.0465
MOTOR_PEAK_A = 80.0          # 3 second rating
MOTOR_PHASE_OHM = 0.024
S1_FREE_AIR_A = 20.0
S1_HEAT_SPREADER_A = 40.0
BUS_V = 24.0                 # assumed bench supply

# Not published. A 0.4 kg ring at 40 mm radius; measure with a spin-down test.
ROTOR_INERTIA_KG_M2 = 6.4e-4

DRIVE = Transmission(drive_radius_m=0.010, joint_radius_m=0.080, anchored=True)
JOINT = Joint()              # 2.5 N m working limit, 30 A at the motor

THIGH_M = 0.220
SHANK_M = 0.220
ANKLE_HEIGHT_M = 0.055       # ankle axis above the sole
HEEL_M = 0.060               # ankle axis to heel
TOE_M = 0.110                # ankle axis to toe
FOOT_WIDTH_M = 0.070
STANCE_M = 0.250             # distance between foot centrelines
PRINTER_BED_MM = (330, 320, 325)

ROPE_DIAMETER_M = 0.002
GROOVE_PITCH_M = 0.0024
DEAD_WRAPS = 1.0             # wraps left on the drive drum at each end of travel


@dataclass(frozen=True)
class JointSpec:
    name: str
    lower_rad: float
    upper_rad: float
    centre_distance_m: float  # drive drum axis to joint axis

    @property
    def range_rad(self):
        return self.upper_rad - self.lower_rad


# Positive hip swings the leg forward, positive knee folds the shank back,
# positive ankle lifts the toe.
JOINTS = (
    JointSpec("hip", -0.8, 1.6, 0.150),
    JointSpec("knee", 0.0, 1.8, 0.220),
    JointSpec("ankle", -0.8, 0.9, 0.140),
)


@dataclass(frozen=True)
class RopeLayout:
    span_m: float
    joint_tangent_rad: float
    rope_travel_m: float
    drive_turns: float
    drive_width_m: float
    fleet_angle_rad: float
    rope_length_m: float


def rope_layout(spec, drive=DRIVE):
    """Rope geometry for one joint: how much rope moves and how wide the drum must be."""
    c, big, small = spec.centre_distance_m, drive.joint_radius_m, drive.drive_radius_m
    if c <= big + small:
        raise ValueError(f"{spec.name}: drums overlap at {c} m centre distance")
    span = sqrt(c * c - (big - small) ** 2)
    travel = big * spec.range_rad
    turns = travel / (2 * pi * small)
    width = (turns + 2 * DEAD_WRAPS) * GROOVE_PITCH_M + ROPE_DIAMETER_M
    walk = turns * GROOVE_PITCH_M
    wrapped = travel + 2 * pi * small * 2 * DEAD_WRAPS
    return RopeLayout(span, acos((big - small) / c), travel, turns, width,
                      atan2(walk / 2, span), 2 * span + wrapped + big * spec.range_rad)


@dataclass(frozen=True)
class MassItem:
    name: str
    each_kg: float
    count: int
    source: str

    @property
    def total_kg(self):
        return self.each_kg * self.count


# Printed masses come from `python cad/build_parts.py` (solid CAD volume at
# 1.15 g/cm3 for carbon-fibre nylon, times a 0.65 fill factor).
PRINTED_KG = {
    "thigh link": 0.177, "shank link": 0.143, "joint drum": 0.113, "ankle drum": 0.091,
    "drive drum": 0.009, "foot": 0.151, "torso frame": 0.274, "body shell": 0.275,
    "electronics tray": 0.052, "encoder cap": 0.010,
}
S1_MASS_KG = 0.080           # 35 g board (published) plus spreader, screws and leads (estimate)
ELECTRONICS_KG = 0.300       # computer, CAN, IMU, converter, encoders, wiring (estimate)


def mass_budget(actuators=6):
    """Mass items for a 6-actuator planar robot or the 8-actuator free-walking one."""
    if actuators not in (6, 8):
        raise ValueError("the plan has a 6-actuator and an 8-actuator robot")
    p = PRINTED_KG
    return [
        MassItem("M8325s motor", MOTOR_MASS_KG, actuators, "published"),
        MassItem("ODrive S1 with heat spreader", S1_MASS_KG, actuators, "estimate"),
        MassItem("Joint drum (hip, knee)", p["joint drum"], actuators - 2, "cad"),
        MassItem("Ankle drum", p["ankle drum"], 2, "cad"),
        MassItem("Drive drum", p["drive drum"], actuators, "cad"),
        MassItem("Thigh link", p["thigh link"], 2, "cad"),
        MassItem("Shank link", p["shank link"], 2, "cad"),
        MassItem("Foot", p["foot"], 2, "cad"),
        MassItem("Torso frame", p["torso frame"], 1, "cad"),
        MassItem("Body shell", p["body shell"], 1, "cad"),
        MassItem("Electronics tray", p["electronics tray"], 1, "cad"),
        MassItem("Joint encoder cap", p["encoder cap"], actuators, "cad"),
        MassItem("Shafts, bearings, screws per joint", 0.090, actuators, "estimate"),
        MassItem("Computer, CAN, IMU, power, wiring", ELECTRONICS_KG, 1, "estimate"),
    ]


def total_mass(actuators=6):
    """Robot mass in kg, without a battery: power comes down the boom or tether."""
    return sum(item.total_kg for item in mass_budget(actuators))


def motor_current(joint_torque_nm, drive=DRIVE):
    """Motor current in A needed to hold a joint torque."""
    return abs(joint_torque_nm) / (drive.ratio * drive.efficiency * MOTOR_KT_NM_A)


def no_load_speed(drive=DRIVE, bus_v=BUS_V):
    """Joint speed in rad/s where the motor runs out of voltage (78 % modulation)."""
    return MOTOR_KV_RPM_V * bus_v * 0.78 * 2 * pi / 60 / drive.ratio
