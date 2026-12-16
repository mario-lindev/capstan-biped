"""Electronics of the proposed robot: CAN messages, bus load, power, wiring, fault checks.

The message layouts follow ODrive's published CANSimple protocol. Nothing here
opens a real bus and none of it has been run against hardware.

    Raspberry Pi 5 -- SPI --> 2-channel CAN board --> 3 ODrive S1 per leg --> motors
    each S1 reads two RS-485 encoders: one behind the motor, one on the joint
"""
from dataclasses import dataclass
from math import log, pi
from struct import calcsize, pack, unpack

from . import design as d
from .rope import Rope

CAN_BIT_RATE = 1_000_000
CONTROL_HZ = 500
ENCODER_COUNTS = 4096                    # ODrive OA1, 12 bit
CLOSED_LOOP, IDLE = 8, 1                 # axis states
BROADCAST = 0x3F

# name: (command id, struct format), from the CANSimple message table
MESSAGES = {
    "heartbeat": (0x01, "<IBBB"),        # error, state, procedure result, trajectory done
    "estop": (0x02, "<"),
    "rx_sdo": (0x04, "<BHB"),            # opcode, endpoint, reserved: asks for the joint encoder
    "tx_sdo": (0x05, "<BHBf"),
    "set_axis_state": (0x07, "<I"),
    "encoder_estimates": (0x09, "<ff"),  # position in turns, velocity in turns/s
    "set_controller_mode": (0x0B, "<II"),
    "set_input_torque": (0x0E, "<f"),    # N m at the motor
    "set_limits": (0x0F, "<ff"),         # turns/s, A
    "bus_voltage_current": (0x17, "<ff"),
}
_BY_ID = {command: name for name, (command, _) in MESSAGES.items()}


@dataclass(frozen=True)
class Frame:
    can_id: int
    data: bytes


def encode(node, name, *values):
    """Build one frame. Node ids are 0 to 62; 63 addresses every drive on the bus."""
    if not 0 <= node <= BROADCAST:
        raise ValueError("node id must be between 0 and 63")
    command, layout = MESSAGES[name]
    return Frame(node << 5 | command, pack(layout, *values))


def decode(frame):
    """Return (node, message name, values)."""
    name = _BY_ID.get(frame.can_id & 0x1F)
    if name is None:
        raise ValueError(f"unknown command {frame.can_id & 0x1F:#04x}")
    layout = MESSAGES[name][1]
    if len(frame.data) < calcsize(layout):
        raise ValueError(f"{name} needs {calcsize(layout)} bytes, got {len(frame.data)}")
    return frame.can_id >> 5, name, unpack(layout, frame.data[:calcsize(layout)])


def frame_bits(payload_bytes):
    """Longest an 11-bit-id CAN frame can be on the wire, with worst-case bit stuffing."""
    return 47 + 8 * payload_bytes + (34 + 8 * payload_bytes - 1) // 4


def bus_load(control_hz=CONTROL_HZ, axes=3, joint_encoder_hz=None):
    """Worst-case share of one bus used by `axes` drives. Above 1.0 it cannot work."""
    size = {name: frame_bits(calcsize(layout)) for name, (_, layout) in MESSAGES.items()}
    joint_hz = control_hz if joint_encoder_hz is None else joint_encoder_hz
    per_axis = (control_hz * (size["set_input_torque"] + size["encoder_estimates"])
                + joint_hz * (size["rx_sdo"] + size["tx_sdo"]) + 10 * size["heartbeat"])
    return axes * per_axis / CAN_BIT_RATE


@dataclass(frozen=True)
class Axis:
    """One joint as the computer sees it."""
    name: str
    bus: str
    node: int
    sign: int = 1
    zero_turns: float = 0.0

    def torque_frame(self, joint_torque_nm, limit_nm=d.JOINT.motor_limit_nm):
        """Torque command, scaled to the motor and clipped to its working limit."""
        motor = joint_torque_nm / (d.DRIVE.ratio * d.DRIVE.efficiency)
        if motor != motor:
            raise ValueError("torque is not a number")
        return encode(self.node, "set_input_torque", self.sign * max(-limit_nm, min(limit_nm, motor)))

    def joint_angle(self, motor_turns):
        """Joint angle in rad if the rope were rigid."""
        return self.sign * (motor_turns - self.zero_turns) * 2 * pi / d.DRIVE.ratio


AXES = tuple(Axis(f"{side} {spec.name}", f"can{bus}", 1 + 3 * bus + j)
             for bus, side in enumerate(("right", "left")) for j, spec in enumerate(d.JOINTS))


def stretch_at(torque_nm, centre_distance_m):
    """Rope stretch seen at the joint, in rad, while both spans are taut."""
    stiffness = 2 * Rope(span_m=centre_distance_m + 0.03).stiffness_n_m * d.DRIVE.joint_radius_m ** 2
    return torque_nm / stiffness


class RopeMonitor:
    """Compares the motor encoder with the joint encoder.

    The two should differ only by rope stretch. A bigger difference means a rope
    has slipped, come loose or snapped, and the robot should stop. The default
    limit is four times the largest stretch in any simulated test.
    """

    def __init__(self, limit_rad=0.02, hold_s=0.004):
        self.limit_rad, self.hold_s, self.over_s = limit_rad, hold_s, 0.0

    def update(self, motor_side_rad, joint_rad, dt):
        """Return True once the mismatch has lasted `hold_s`."""
        self.over_s = self.over_s + dt if abs(motor_side_rad - joint_rad) > self.limit_rad else 0.0
        return self.over_s >= self.hold_s


def electrical_power(motor_nm, motor_rad_s):
    """Power drawn by one motor in W: shaft power plus copper loss. Negative is regeneration."""
    amps = motor_nm / d.MOTOR_KT_NM_A
    return motor_nm * motor_rad_s + 1.5 * amps ** 2 * d.MOTOR_PHASE_OHM


def brake_resistor_range(peak_regen_w, bus_v=d.BUS_V, clamp_a=80.0):
    """Smallest and largest resistor in ohm for a shared regen clamp."""
    if peak_regen_w <= 0:
        raise ValueError("peak regeneration must be positive")
    return bus_v / clamp_a, bus_v ** 2 / peak_regen_w


def precharge_seconds(ohms, farads, remaining=0.05):
    """Time for the bus capacitors to charge through a resistor to within `remaining`."""
    return -ohms * farads * log(remaining)


@dataclass(frozen=True)
class Wire:
    start: str
    end: str
    carries: str
    conductor: str
    connector: str


WIRING = (
    Wire("24 V supply", "Contactor", "main power", "2 x 12 AWG", "ring terminals"),
    Wire("Stop buttons (rig and robot)", "Contactor coil", "normally closed loop", "2 x 22 AWG", "screw terminals"),
    Wire("Contactor", "Main fuse", "main power", "2 x 12 AWG", "ring terminals"),
    Wire("Main fuse", "Regen clamp and resistor", "energy returned by the legs", "2 x 12 AWG", "screw terminals"),
    Wire("Main fuse", "Robot bus bars, along the boom", "24 V", "2 x 12 AWG", "locking plug at the body"),
    Wire("Bus bars", "ODrive S1, six branches", "24 V, one fuse each", "2 x 16 AWG", "S1 DC+ and DC- pads"),
    Wire("Bus bars", "5 V converter", "24 V", "2 x 20 AWG", "screw terminals"),
    Wire("5 V converter", "Raspberry Pi 5", "5 V, 5 A", "2 x 18 AWG", "USB-C"),
    Wire("Raspberry Pi 5", "2-channel CAN board", "SPI", "40-pin header", "stacked"),
    Wire("Raspberry Pi 5", "IMU", "SPI", "6 x 28 AWG", "JST-GH"),
    Wire("CAN board channel 0", "Right hip, knee, ankle S1", "CAN, daisy chain", "twisted pair and ground", "JST-GH 4 pin, J16 to J17"),
    Wire("CAN board channel 1", "Left hip, knee, ankle S1", "CAN, daisy chain", "twisted pair and ground", "JST-GH 4 pin, J16 to J17"),
    Wire("Each S1", "Its motor", "three phases", "3 x 14 AWG silicone", "S1 A, B, C pads"),
    Wire("Each S1", "Motor encoder", "RS-485 and 5 V", "6 x 28 AWG", "J11 to Molex CLIK-Mate 6 pin"),
    Wire("Each S1", "Joint encoder", "RS-485 and 5 V", "6 x 28 AWG", "J11 to Molex CLIK-Mate 6 pin"),
)

START_UP = (
    "Both stop buttons released, contactor open, robot hanging from its strap",
    "Close the precharge path, wait, then close the contactor",
    "Wait for a heartbeat from all six drives; stop if one is missing or reports an error",
    "Check every joint encoder against its motor encoder",
    "Set torque mode, speed and current limits, and the drive watchdog",
    "Enter closed loop with zero torque, then raise the gains",
)
