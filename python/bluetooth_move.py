"""Monitor or test Relaybot from a terminal over Bluetooth or USB serial."""

import argparse
from time import monotonic

import serial


def check_link(port):
    # The Nano may reset when its USB port opens. Retry the link check briefly.
    deadline = monotonic() + 5
    next_ping = 0
    first_counts = None
    last_counts = None
    while monotonic() < deadline:
        now = monotonic()
        if now >= next_ping:
            port.write(b"P")
            # Avoid repeatedly sending at the same point in the telemetry cycle.
            next_ping = now + 0.73
        line = port.read_until(size=128).strip()
        if line == b"LINK,RELAYBOT,2":
            return True
        if line.startswith(b"RX,"):
            try:
                marker, d0, edges, frames, pings = line.split(b",")
                last_counts = tuple(int(value) for value in (d0, edges, frames, pings))
            except ValueError:
                continue
            if first_counts is None:
                first_counts = last_counts
    if first_counts is not None:
        print(f"Nano RX (D0 bytes, D8 edges, D8 frames, pings): {first_counts} -> {last_counts}")
    return False


def monitor(port):
    """Print the firmware's complete serial lines without sending commands."""
    print(f"Listening on {port.port} at 9600 baud. Press Ctrl+C to exit.", flush=True)
    pending = bytearray()
    while True:
        # A read can end halfway through a line, so keep the unfinished part.
        pending.extend(port.read_until(size=128))
        lines = pending.split(b"\n")
        pending[:] = lines.pop()
        if len(pending) > 1024:
            pending.clear()
        for line in lines:
            print(line.decode("ascii", errors="replace").rstrip("\r"), flush=True)


def move_forward(port):
    final_replies = {
        b"MOVE,DONE": ("Move complete.", 0),
        b"MOVE,BLOCKED": ("Move blocked: obstacle within 20 cm.", 1),
        b"MOVE,NO_ECHO": ("Move blocked: no front echo.", 1),
        b"MOVE,UNSTABLE": ("Move blocked: front readings disagree.", 1),
        b"MOVE,LIVE_NO_ECHO": ("Robot stopped during motion: live clearance echo was lost.", 1),
    }
    port.write(b"G")
    deadline = monotonic() + 3
    while monotonic() < deadline:
        reply = port.read_until(size=128).strip()
        if reply == b"MOVE,CHECKING":
            print("Checking the distance ahead.", flush=True)
        elif reply == b"MOVE,START":
            print("Motor command started.", flush=True)
        elif reply.startswith(b"MOVE,OBSTACLE,"):
            distance = reply.rsplit(b",", 1)[1].decode("ascii", errors="replace")
            print(f"Robot stopped during motion: obstacle at {distance} cm.")
            return 1
        elif reply in final_replies:
            message, status = final_replies[reply]
            print(message)
            return status
    print("No final move reply. Check the robot before trying again.")
    return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", default="COM7",
                        help="Serial port or socket://host:port (default: COM7)")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--monitor", action="store_true",
                        help="Print live telemetry without sending motor commands")
    action.add_argument("--move", action="store_true", help="Request one 100 ms forward move")
    args = parser.parse_args()

    try:
        with serial.serial_for_url(args.port, baudrate=9600, timeout=0.2, write_timeout=1) as port:
            if args.monitor:
                # Telemetry can still arrive when the command wire is disconnected.
                monitor(port)
                return 0
            if not check_link(port):
                print("Port opened, but the Nano did not answer. Check power, wiring, and radio settings.")
                return 1
            print("Command link verified.", flush=True)
            return move_forward(port) if args.move else 0
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError) as error:
        print(f"Serial error on {args.port}: {error}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
