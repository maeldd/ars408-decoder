"""Signal layout of the ARS408 object-mode messages.

Bit layout taken from the ROS driver Project-MANAS/ars_40X (object_list.hpp,
radar_state.hpp) and checked against a real radar on a bench. Value tables
(DynProp, OutputType, MotionRxState) and the 0x700 layout follow the Continental
documentation and have not all been verified.
"""
from __future__ import annotations

from dataclasses import dataclass, field

ID_RADAR_STATE = 0x201
ID_OBJ_STATUS = 0x60A
ID_OBJ_GENERAL = 0x60B
ID_VERSION = 0x700

DYN_PROP = {
    0: "moving", 1: "stationary", 2: "oncoming", 3: "stationary candidate",
    4: "unknown", 5: "crossing stationary", 6: "crossing moving", 7: "stopped",
}
OUTPUT_TYPE = {0: "none", 1: "objects", 2: "clusters"}
MOTION_RX = {0: "speed and yaw rate OK", 1: "speed missing", 2: "yaw rate missing",
             3: "speed and yaw rate missing"}


@dataclass
class RadarObject:
    id: int
    dist_long: float  # m, ahead of the radar
    dist_lat: float   # m, positive to the left
    vrel_long: float  # m/s, positive = moving away
    vrel_lat: float   # m/s
    dyn_prop: int
    rcs: float        # dBm²

    @property
    def dyn_label(self) -> str:
        return DYN_PROP.get(self.dyn_prop, str(self.dyn_prop))


@dataclass
class RadarState:
    max_distance: int  # m
    sensor_id: int
    sort_index: int
    radar_power: int
    output_type: int
    send_quality: bool
    send_ext_info: bool
    motion_rx: int
    rcs_threshold: int
    nvm_read_ok: bool
    errors: list[str] = field(default_factory=list)


@dataclass
class ObjectCycle:
    meas_counter: int
    announced: int  # number of objects announced in 0x60A
    objects: list[RadarObject]


def decode_object_status(d: bytes) -> tuple[int, int, int]:
    """0x60A Obj_0_Status -> (number of objects, measurement counter, interface version)."""
    return d[0], (d[1] << 8) | d[2], d[3] >> 4


def decode_object_general(d: bytes) -> RadarObject:
    """0x60B Obj_1_General -> one object."""
    return RadarObject(
        id=d[0],
        dist_long=round(((d[1] << 5) | (d[2] >> 3)) * 0.2 - 500.0, 1),
        dist_lat=round((((d[2] & 0x07) << 8) | d[3]) * 0.2 - 204.6, 1),
        vrel_long=((d[4] << 2) | (d[5] >> 6)) * 0.25 - 128.0,
        vrel_lat=(((d[5] & 0x3F) << 3) | (d[6] >> 5)) * 0.25 - 64.0,
        dyn_prop=d[6] & 0x07,
        rcs=d[7] * 0.5 - 64.0,
    )


def is_empty_slot(d: bytes) -> bool:
    """Some ARS408-compatible radars always send a fixed number of 0x60B frames per
    cycle (slot number in bits 3-4 of byte 6). An empty slot has every physical value
    at zero: distance 0/0, speeds 0, RCS 0. Genuine ARS408 never sends such frames,
    so filtering them is harmless."""
    return d[1:6] == b"\x4e\x23\xff\x80\x20" and d[6] & 0xE7 == 0 and d[7] == 0x80


def decode_radar_state(d: bytes) -> RadarState:
    """0x201 RadarState -> configuration and health of the radar."""
    errors = [name for bit, name in ((1, "voltage"), (2, "temporary"), (3, "temperature"),
                                     (4, "interference"), (5, "persistent"))
              if d[2] >> bit & 1]
    return RadarState(
        max_distance=((d[1] << 2) | (d[2] >> 6)) * 2,
        sensor_id=d[4] & 0x07,
        sort_index=(d[4] >> 4) & 0x07,
        radar_power=((d[3] & 0x03) << 1) | (d[4] >> 7),
        output_type=(d[5] >> 2) & 0x03,
        send_quality=bool(d[5] >> 4 & 1),
        send_ext_info=bool(d[5] >> 5 & 1),
        motion_rx=d[5] >> 6,
        rcs_threshold=(d[7] >> 2) & 0x07,
        nvm_read_ok=bool(d[0] >> 6 & 1),
        errors=errors,
    )


def decode_version(d: bytes) -> str:
    """0x700 VersionID -> "major.minor.patch"."""
    return f"{d[0]}.{d[1]}.{d[2]}"


class ObjectListAssembler:
    """Groups a 0x60A and the 0x60B frames that follow it into one cycle."""

    def __init__(self, skip_empty_slots: bool = True):
        self.skip_empty_slots = skip_empty_slots
        self._current: ObjectCycle | None = None

    def feed(self, can_id: int, data: bytes) -> ObjectCycle | None:
        """Feed one frame. Returns the previous cycle, complete, when a new 0x60A arrives."""
        if can_id == ID_OBJ_STATUS:
            done = self._current
            n, counter, _ = decode_object_status(data)
            self._current = ObjectCycle(meas_counter=counter, announced=n, objects=[])
            return done
        if can_id == ID_OBJ_GENERAL and self._current is not None:
            if not (self.skip_empty_slots and is_empty_slot(data)):
                self._current.objects.append(decode_object_general(data))
        return None
