# ars408-decoder

Decoder for the CAN messages of **Continental ARS408-21** automotive radars and the many
ARS408-compatible radars, in **object mode** (`0x201`, `0x60A`, `0x60B`, `0x700`).

- Pure Python, no dependencies for decoding: feed it `(can_id, data)` from any source.
- `ars408-monitor`: live object list through any [python-can](https://python-can.readthedocs.io/)
  adapter (SocketCAN, PCAN, Kvaser, …) or a recorded log file.
- Works on macOS with the cheap "USBCAN II" adapter often bundled with these radars, via
  [usbcan2-macos](https://github.com/maeldd/usbcan2-macos).

## Decoded messages

| ID      | Message          | Fields |
|---------|------------------|--------|
| `0x201` | RadarState       | max range, output type, sensor ID, sort index, power, motion input state, errors |
| `0x60A` | Obj_0_Status     | number of objects, measurement counter, interface version |
| `0x60B` | Obj_1_General    | ID, longitudinal / lateral distance (m), relative speeds (m/s), dynamic property, RCS (dBm²) |
| `0x700` | VersionID        | software version |

Not decoded yet: clusters (`0x600`, `0x701`), object quality / extended info (`0x60C`, `0x60D`),
radar configuration (`0x200`).

Conventions: `dist_long` is ahead of the radar, `dist_lat` is positive to the left,
`vrel_long` is positive when the object moves away.

### ARS408-compatible radars

Some compatible radars always send a fixed number of `0x60B` frames per cycle (3 on the unit used
here), padding the unused ones with "empty slots" whose values are all zero. `ObjectListAssembler`
skips them by default (`skip_empty_slots=False` to keep them). They also leave RCS at 0.

## Install

```bash
pip install "ars408-decoder[monitor] @ git+https://github.com/maeldd/ars408-decoder"
# with the USBCAN II adapter on macOS:
pip install "ars408-decoder[usbcan2] @ git+https://github.com/maeldd/ars408-decoder"
```

## Usage

```bash
ars408-monitor -i usbcan2                 # USBCAN II adapter, 500 kbit/s
ars408-monitor -i socketcan -c can0       # Linux SocketCAN
ars408-monitor -f recording.asc           # replay a log
```

```
[state] range 160 m, output objects, sensor 0, speed and yaw rate missing, errors: none

-- cycle 181: 2 object(s)
   ID   long m   lat m  v long  v lat    RCS  state
    1      0.4     0.6    0.00   0.00    0.0  moving
    2      2.0     0.0    0.00   0.00    0.0  moving
```

As a library:

```python
from ars408 import ObjectListAssembler

asm = ObjectListAssembler()
for can_id, data in my_frames:            # from any CAN source
    cycle = asm.feed(can_id, data)
    if cycle:
        for obj in cycle.objects:
            print(obj.id, obj.dist_long, obj.dist_lat, obj.vrel_long, obj.dyn_label)
```

## Sources and validation

The bit layout comes from the ROS driver [Project-MANAS/ars_40X](https://github.com/Project-MANAS/ars_40X).
Distances and speeds were checked on a bench (wall at 2 m, object moved at 0.4–1 m); that recording
is used by the tests. Value tables for the dynamic property and radar state follow the Continental
documentation and are not all verified.

## Development

```bash
pip install -e ".[monitor,test]"
pytest
```

## License

MIT. Not affiliated with Continental.
