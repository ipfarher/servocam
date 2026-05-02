#!/home/servo/pan-tilt-controller/.venv/bin/python3
"""
Interactive CLI controller for the Pimoroni Pan-Tilt HAT.

Controls:
  Arrow keys / WASD  - Move pan/tilt by step
  +/-                - Increase/decrease step size
  c                  - Center both servos
  1                  - Sweep pan axis
  2                  - Sweep tilt axis
  q / ESC            - Quit

Run:  python3 cli_control.py
"""

import sys
import tty
import termios
import signal
from servo_controller import PanTiltController


def read_key():
    """Read a single keypress (handles arrow key escape sequences)."""
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ch = sys.stdin.read(1)
        if ch == "\x1b":
            seq = sys.stdin.read(2)
            mapping = {"[A": "UP", "[B": "DOWN", "[C": "RIGHT", "[D": "LEFT"}
            return mapping.get(seq, "ESC")
        return ch
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def print_status(ctrl, step):
    """Print the current servo state."""
    bar_pan = int((ctrl.pan + 90) / 180 * 40)
    bar_tilt = int((ctrl.tilt + 90) / 180 * 40)
    sys.stdout.write(f"\r\033[K  Pan: {ctrl.pan:+4d}° [{'█' * bar_pan}{'░' * (40 - bar_pan)}]"
                     f"  Tilt: {ctrl.tilt:+4d}° [{'█' * bar_tilt}{'░' * (40 - bar_tilt)}]"
                     f"  Step: {step}°  ")
    sys.stdout.flush()


def main():
    ctrl = PanTiltController()
    step = 5

    # Handle Ctrl+C gracefully
    def on_exit(*_):
        print("\n\nCentering servos and exiting...")
        ctrl.center()
        ctrl.disable()
        sys.exit(0)

    signal.signal(signal.SIGINT, on_exit)

    print("╔══════════════════════════════════════════════╗")
    print("║       Pimoroni Pan-Tilt HAT Controller       ║")
    print("╠══════════════════════════════════════════════╣")
    print("║  Arrows/WASD  Move servos                    ║")
    print("║  +/-          Change step size                ║")
    print("║  c            Center both servos              ║")
    print("║  1            Sweep pan axis                  ║")
    print("║  2            Sweep tilt axis                 ║")
    print("║  q / ESC      Quit                            ║")
    print("╚══════════════════════════════════════════════╝")
    print()

    print_status(ctrl, step)

    while True:
        key = read_key()

        if key in ("q", "Q", "ESC"):
            on_exit()

        elif key in ("LEFT", "a", "A"):
            ctrl.pan_left(step)
        elif key in ("RIGHT", "d", "D"):
            ctrl.pan_right(step)
        elif key in ("UP", "w", "W"):
            ctrl.tilt_up(step)
        elif key in ("DOWN", "s", "S"):
            ctrl.tilt_down(step)

        elif key in ("c", "C"):
            ctrl.center()

        elif key == "+":
            step = min(step + 1, 45)
        elif key == "-":
            step = max(step - 1, 1)

        elif key == "1":
            sys.stdout.write("\r\033[K  Sweeping pan axis...")
            sys.stdout.flush()
            ctrl.sweep("pan")
        elif key == "2":
            sys.stdout.write("\r\033[K  Sweeping tilt axis...")
            sys.stdout.flush()
            ctrl.sweep("tilt")

        print_status(ctrl, step)


if __name__ == "__main__":
    main()
