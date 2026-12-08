import argparse
import collections
import contextlib
import datetime
import math
import pathlib
import struct
import sys
import time

import can
from python_can_gs_usb_fd.bus import parse_channel
from python_can_gs_usb_fd.device import GsUsbDevice
from python_can_gs_usb_fd.protocol import FEATURE_GET_STATE


def read_bus_state(bus, label):
    if not bus._dev.bt_const.feature & FEATURE_GET_STATE:
        print(f"{label} unavailable (adapter does not report hardware error counters)")
        return
    try:
        print(label, bus.error_counters(), flush=True)
    except can.CanError as error:
        print(f"{label}: unavailable ({error})", flush=True)


def timing_options(config):
    serial, channel = parse_channel(config["channel"])
    device, _ = GsUsbDevice.acquire_channel(serial, channel)
    try:
        clock = device.bt_const.fclk_can
    finally:
        device.release()
    if clock == 60_000_000:
        # Preserve the measured WeAct timing. Automatic selection can yield 60% on this clock.
        return {"timing": can.BitTimingFd(
            f_clock=clock, nom_brp=1, nom_tseg1=89, nom_tseg2=30, nom_sjw=1,
            data_brp=1, data_tseg1=10, data_tseg2=4, data_sjw=1,
        )}
    return dict(bitrate=500_000, data_bitrate=4_000_000, sample_point=75, data_sample_point=75)


def monitor(bus, seconds):
    counts = collections.Counter()
    last = {}
    largest_gap = collections.defaultdict(float)
    first = {}
    last_state = {}
    start = time.monotonic()
    deadline = start + seconds

    while (remaining := deadline - time.monotonic()) > 0:
        msg = bus.recv(timeout=min(remaining, 0.25))
        if msg is None:
            continue
        if msg.is_error_frame:
            counts["error"] += 1
            continue
        if not msg.is_rx:
            counts["local TX"] += 1
            continue
        expected = {0x181: 24, 0x381: 20}.get(msg.arbitration_id)
        if expected is None:
            counts[f"other 0x{msg.arbitration_id:X}"] += 1
            continue
        if not (msg.is_fd and msg.bitrate_switch and not msg.is_extended_id
                and len(msg.data) == expected):
            counts[f"format mismatch 0x{msg.arbitration_id:X}"] += 1
            continue

        label = f"0x{msg.arbitration_id:X}"
        if msg.error_state_indicator:
            counts[f"ESI set {label}"] += 1
        if label in last:
            largest_gap[label] = max(largest_gap[label], msg.timestamp - last[label])
        else:
            first[label] = msg.timestamp
        last[label] = msg.timestamp
        counts[label] += 1
        if msg.arbitration_id == 0x181:
            uptime, pwm_l, pwm_r, voltage = struct.unpack_from("<IhhH", msg.data, 8)
            last_state[label] = f"state={msg.data[0]} fault=0x{msg.data[1]:02X} pwm=({pwm_l},{pwm_r}) bus_mV={voltage} uptime_ms={uptime}"
        else:
            speed = struct.unpack_from("<h", msg.data, 12)[0]
            last_state[label] = f"v_mm_s={speed}"

    print(f"Capture time {time.monotonic() - start:.2f} s")
    for label in ("0x181", "0x381"):
        count = counts.pop(label, 0)
        if count < 2:
            print(f"{label}: {count} valid frames")
        else:
            duration = last[label] - first[label]
            rate = (count - 1) / duration if duration > 0 else 0
            print(f"{label}: {count} valid frames, {rate:.2f} Hz, longest inter-frame gap {1000 * largest_gap[label]:.1f} ms")
        if label in last_state:
            print(last_state[label])
    print(f"Reported error frames: {counts.pop('error', 0)} (bus error reports not enabled)")
    if counts:
        print("Other observations:", counts.most_common(10))


def loopback_payload(sequence):
    length = (16, 20, 24)[sequence % 3]
    return struct.pack("<I", sequence) + bytes([sequence % 251]) * (length - 4)


def capture_loopback(bus, deadline, count, received, echoed):
    while (remaining := deadline - time.monotonic()) > 0:
        reply = bus.recv(timeout=remaining)
        if (reply is None or reply.arbitration_id != 0x5A5 or not reply.is_fd
                or not reply.bitrate_switch or len(reply.data) < 4):
            continue
        sequence = struct.unpack_from("<I", reply.data)[0]
        if sequence < count and bytes(reply.data) == loopback_payload(sequence):
            (received if reply.is_rx else echoed).add(sequence)


def loopback(bus, count, rate):
    print(f"Target: {count} frames at {rate:g} frames/s; payloads 16, 20 and 24 bytes")
    received = set()
    echoed = set()
    start = time.monotonic()
    sent = 0
    error = None
    for sequence in range(count):
        message = can.Message(arbitration_id=0x5A5, is_extended_id=False,
                              is_fd=True, bitrate_switch=True, data=loopback_payload(sequence))
        try:
            bus.send(message, timeout=0.25)
            sent += 1
            capture_loopback(bus, time.monotonic() + 1 / rate, count, received, echoed)
        except (can.CanError, OSError) as exc:
            error = exc
            print(f"First error at frame {sequence + 1} (zero-based sequence {sequence}), "
                  f"{time.monotonic() - start:.3f} s: {type(exc).__name__}: {exc}")
            break
    if error is None:
        try:
            capture_loopback(bus, time.monotonic() + 0.35, count, received, echoed)
        except (can.CanError, OSError) as exc:
            error = exc
            print(f"First error while collecting replies: {type(exc).__name__}: {exc}")
    print(f"Internal FD+BRS loopback in {time.monotonic() - start:.2f} s: "
          f"{sent}/{count} sent, {len(received)}/{count} received, {len(echoed)}/{count} TX echoes")
    if len(received) < sent:
        first_missing = next(index for index in range(sent) if index not in received)
        print(f"First missing or mismatched payload: frame {first_missing + 1}")
    passed = error is None and len(received) == count
    print("RESULT:", "PASS" if passed else "FAIL")
    return 0 if passed else 1


def parse_arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=12)
    parser.add_argument("--loopback", action="store_true")
    parser.add_argument("--frames", type=int, default=600)
    parser.add_argument("--rate", type=float, default=60)
    parser.add_argument("--report", action="store_true", help="save the console output under logs")
    args = parser.parse_args()
    if not 1 <= args.frames <= 2**32 or not math.isfinite(args.rate) or args.rate <= 0:
        parser.error("--frames and --rate must be positive and the frame count must fit uint32")
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be positive")
    return args


def run(args):
    configs = can.detect_available_configs(interfaces=["gs_usb_fd"])
    print("Discovered WinUSB CAN channels:", len(configs), flush=True)
    if len(configs) != 1:
        print("Plug in one gs_usb/Candlelight CAN FD adapter, or close the program using it.")
        return 2
    config = configs[0]
    try:
        with can.Bus(**config, **timing_options(config), loopback=args.loopback,
                     receive_own_messages=args.loopback) as bus:
            print(bus.channel_info)
            print(f"Timing: {bus.timing}")
            read_bus_state(bus, "Initial state / RX errors / TX errors:")
            result = loopback(bus, args.frames, args.rate) if args.loopback else monitor(bus, args.seconds)
            read_bus_state(bus, "Final state / RX errors / TX errors:")
            return result or 0
    except (can.CanError, OSError, LookupError, ValueError, NotImplementedError) as error:
        print(f"First error: {type(error).__name__}: {error}")
        print("RESULT: FAIL")
        return 1


class ConsoleReport:
    def __init__(self, console, log):
        self.console = console
        self.log = log

    def write(self, data):
        self.console.write(data)
        return self.log.write(data)

    def flush(self):
        self.console.flush()
        self.log.flush()


def main():
    args = parse_arguments()
    if not args.report:
        return run(args)
    log_dir = pathlib.Path(__file__).resolve().parent / "logs"
    log_dir.mkdir(exist_ok=True)
    timestamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    log_path = log_dir / f"canfd-{timestamp}.log"
    with log_path.open("w", encoding="utf-8", buffering=1) as log:
        report = ConsoleReport(sys.stdout, log)
        with contextlib.redirect_stdout(report), contextlib.redirect_stderr(report):
            print(f"Started: {datetime.datetime.now().isoformat(timespec='seconds')}")
            print(f"Report: {log_path}")
            return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
