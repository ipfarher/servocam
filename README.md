# Pan-Tilt HAT Controller

Python project to control the [Pimoroni Pan-Tilt HAT](https://shop.pimoroni.com/products/pan-tilt-hat) on a Raspberry Pi 2B.

## Hardware

- Raspberry Pi 2B
- Pimoroni Pan-Tilt HAT (I2C address `0x15`)
- Two servo motors (pan = horizontal, tilt = vertical)

## Project Structure

```
pan-tilt-controller/
├── servo_controller.py   # Core servo control module
├── cli_control.py        # Interactive terminal controller (arrow keys / WASD)
├── web_control.py        # Flask web server with browser UI
├── templates/
│   └── index.html        # Web interface (joystick, d-pad, sliders)
├── requirements.txt
└── README.md
```

## Setup

```bash
cd ~/pan-tilt-controller

# Create virtual environment and install dependencies
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# Verify I2C is enabled and HAT is detected
i2cdetect -y 1
# Should show device at address 0x15
```

## Usage

### 1. CLI Controller (keyboard)

```bash
source .venv/bin/activate
python3 cli_control.py
```

| Key          | Action              |
|--------------|---------------------|
| Arrows / WASD | Move pan/tilt      |
| `+` / `-`   | Change step size     |
| `c`          | Center both servos   |
| `1`          | Sweep pan axis       |
| `2`          | Sweep tilt axis      |
| `q` / ESC    | Quit                 |

### 2. Web Controller (browser)

```bash
source .venv/bin/activate
python3 web_control.py
```

Open `http://<your-pi-ip>:5000` in a browser. Features:
- **Virtual joystick** – click & drag to position servos
- **D-pad buttons** – step-based directional control
- **Sliders** – precise angle control (-90° to +90°)
- **Keyboard** – arrow keys / WASD work in the browser too
- **Sweep** – full-range sweep on either axis

### 3. Python API

```python
from servo_controller import PanTiltController

ctrl = PanTiltController()

ctrl.set_pan(45)           # Pan to 45°
ctrl.set_tilt(-30)         # Tilt to -30°
ctrl.set_position(0, 0)    # Both at once
ctrl.center()              # Back to (0, 0)

ctrl.pan_left(10)          # Relative move
ctrl.tilt_up(15)

ctrl.smooth_move(60, -45, duration=2.0)  # Animated move
ctrl.sweep("pan")                         # Full sweep

ctrl.disable()             # Stop PWM signals
```

## Servo Range

Both axes: **-90°** to **+90°** (180° total range).
