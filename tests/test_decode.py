"""Decoder tests against a bench recording (wall at ~2 m, small object moved at 0.4-1 m)."""
from pathlib import Path

from ars408 import (ObjectListAssembler, decode_object_general, decode_object_status,
                    decode_radar_state, decode_version, is_empty_slot)

FIXTURE = Path(__file__).parent / "fixtures" / "bench_wall_2m.txt"


def frames():
    for line in FIXTURE.read_text().splitlines():
        if not line.startswith("#"):
            _ts, can_id, data = line.split()
            yield int(can_id, 16), bytes.fromhex(data)


def cycles(**kw):
    asm = ObjectListAssembler(**kw)
    return [c for c in (asm.feed(i, d) for i, d in frames()) if c]


def test_radar_state():
    s = decode_radar_state(bytes.fromhex("4014000010c40000"))
    assert s.max_distance == 160
    assert s.output_type == 1  # objects
    assert s.motion_rx == 3    # no speed / yaw-rate input on the bench
    assert s.errors == [] and s.nvm_read_ok


def test_version_and_status():
    assert decode_version(bytes.fromhex("0100000000000000")) == "1.0.0"
    assert decode_object_status(bytes.fromhex("0223bd1000000000")) == (2, 0x23BD, 1)


def test_object_scaling():
    o = decode_object_general(bytes.fromhex("024e6bff80201080"))
    assert (o.id, o.dist_long, o.dist_lat, o.vrel_long, o.vrel_lat, o.rcs) == (2, 1.8, 0.0, 0, 0, 0)
    assert is_empty_slot(bytes.fromhex("004e23ff80200880"))
    assert not is_empty_slot(bytes.fromhex("024e6bff80201080"))


def test_object_count_matches_status_once_empty_slots_are_skipped():
    cs = cycles()
    assert len(cs) > 700
    assert all(len(c.objects) == c.announced for c in cs)
    # without filtering, this radar always sends 3 slots
    assert {len(c.objects) for c in cycles(skip_empty_slots=False)} == {3}


def test_bench_geometry():
    objs = [o for c in cycles() for o in c.objects]
    wall = [o for o in objs if o.dist_long > 1.2]
    near = [o for o in objs if o.dist_long <= 1.2]
    assert sorted(o.dist_long for o in wall)[len(wall) // 2] in (1.8, 2.0)  # median ≈ 2 m wall
    assert all(abs(o.dist_lat) <= 1.0 for o in near)
    assert any(o.vrel_long != 0 for o in near)  # the moved object has a speed
