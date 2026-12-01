"""Check the Relaybot Bluetooth link and optionally request one short move."""

import argparse
from time import monotonic

import serial


def check_link(port):
    deadline = monotonic() + 5
    next_ping = 0
    while monotonic() < deadline:
        now = monotonic()
        if now >= next_ping:
            port.write(b"P")
            next_ping = now + 0.8
        line = port.read_until(size=128).strip()
        if line == b"LINK,RELAYBOT,2":
            return True
    return False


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
    parser.add_argument("port", nargs="?", default="COM7", help="Bluetooth COM port (default: COM7)")
    parser.add_argument("--move", action="store_true", help="Request one 100 ms forward move")
    args = parser.parse_args()

    try:
        with serial.Serial(args.port, 9600, timeout=0.2, write_timeout=1) as port:
            if not check_link(port):
                print("No command reply. With the latest firmware, try moving Bluetooth HT from D0 to D8.")
                return 1
            print("Command link verified.", flush=True)
            return move_forward(port) if args.move else 0
    except (OSError, ValueError) as error:
        print(f"Serial error on {args.port}: {error}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
