"""Decoder for Continental ARS408-21 radar CAN messages (and compatible radars), object mode.

Pure Python, no dependencies: feed it (can_id, data) pairs from any CAN adapter.
"""
from ._decode import (DYN_PROP, ID_OBJ_GENERAL, ID_OBJ_STATUS, ID_RADAR_STATE, ID_VERSION,
                      MOTION_RX, OUTPUT_TYPE, ObjectCycle, ObjectListAssembler, RadarObject,
                      RadarState, decode_object_general, decode_object_status,
                      decode_radar_state, decode_version, is_empty_slot)

__version__ = "0.1.0"
__all__ = [
    "ObjectListAssembler", "ObjectCycle", "RadarObject", "RadarState",
    "decode_object_general", "decode_object_status", "decode_radar_state", "decode_version",
    "is_empty_slot", "ID_RADAR_STATE", "ID_OBJ_STATUS", "ID_OBJ_GENERAL", "ID_VERSION",
    "DYN_PROP", "OUTPUT_TYPE", "MOTION_RX",
]
