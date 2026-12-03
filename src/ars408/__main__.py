"""Live object list from an ARS408 radar, through any python-can interface.

    ars408-monitor -i usbcan2                    # USBCAN II adapter (usbcan2-macos)
    ars408-monitor -i socketcan -c can0          # Linux SocketCAN
    ars408-monitor -f recording.asc              # replay a python-can log file
"""
import argparse
import time

from ._decode import (ID_OBJ_GENERAL, ID_OBJ_STATUS, ID_RADAR_STATE, ID_VERSION, MOTION_RX,
                      OUTPUT_TYPE, ObjectCycle, ObjectListAssembler, decode_radar_state,
                      decode_version)


def print_cycle(c: ObjectCycle) -> None:
    print(f"\n-- cycle {c.meas_counter}: {len(c.objects)} object(s)")
    if c.objects:
        print(f"  {'ID':>3} {'long m':>8} {'lat m':>7} {'v long':>7} {'v lat':>6} {'RCS':>6}  state")
    for o in sorted(c.objects, key=lambda o: o.dist_long):
        print(f"  {o.id:>3} {o.dist_long:>8.1f} {o.dist_lat:>7.1f} {o.vrel_long:>7.2f} "
              f"{o.vrel_lat:>6.2f} {o.rcs:>6.1f}  {o.dyn_label}")


def handle(asm: ObjectListAssembler, can_id: int, data: bytes) -> None:
    if can_id == ID_RADAR_STATE:
        s = decode_radar_state(data)
        print(f"\n[state] range {s.max_distance} m, output {OUTPUT_TYPE.get(s.output_type, s.output_type)}, "
              f"sensor {s.sensor_id}, {MOTION_RX.get(s.motion_rx, s.motion_rx)}, "
              f"errors: {', '.join(s.errors) or 'none'}")
    elif can_id == ID_VERSION:
        print(f"\n[version] {decode_version(data)}")
    elif can_id in (ID_OBJ_STATUS, ID_OBJ_GENERAL):
        cycle = asm.feed(can_id, data)
        if cycle:
            print_cycle(cycle)


def main():
    import can

    ap = argparse.ArgumentParser(prog="ars408-monitor", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-i", "--interface", default="usbcan2", help="python-can interface")
    ap.add_argument("-c", "--channel", default=None)
    ap.add_argument("-b", "--bitrate", type=int, default=500_000)
    ap.add_argument("-f", "--file", help="read a python-can log file (.asc, .blf, .log, ...) instead")
    ap.add_argument("-d", "--duration", type=float, default=None, help="seconds (live only)")
    args = ap.parse_args()

    asm = ObjectListAssembler()
    if args.file:
        for msg in can.LogReader(args.file):
            handle(asm, msg.arbitration_id, bytes(msg.data))
        return

    kwargs = {"interface": args.interface, "bitrate": args.bitrate}
    if args.channel is not None:
        kwargs["channel"] = args.channel
    end = None if args.duration is None else time.monotonic() + args.duration
    with can.Bus(**kwargs) as bus:
        try:
            while end is None or time.monotonic() < end:
                msg = bus.recv(timeout=0.2)
                if msg is not None:
                    handle(asm, msg.arbitration_id, bytes(msg.data))
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
