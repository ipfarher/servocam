#!/home/servo/pan-tilt-controller/.venv/bin/python3
"""
Web-based controller for the Pimoroni Pan-Tilt HAT.
Provides a browser UI with a virtual joystick and controls.

Run:  python3 web_control.py
Then open:  http://<raspberry-pi-ip>:5000
"""

from flask import Flask, render_template, jsonify, request
from servo_controller import PanTiltController

app = Flask(__name__)
ctrl = PanTiltController()


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/api/status")
def status():
    return jsonify(pan=ctrl.pan, tilt=ctrl.tilt)


@app.route("/api/move", methods=["POST"])
def move():
    data = request.get_json(force=True)
    pan = data.get("pan", ctrl.pan)
    tilt = data.get("tilt", ctrl.tilt)
    p, t = ctrl.set_position(int(pan), int(tilt))
    return jsonify(pan=p, tilt=t)


@app.route("/api/center", methods=["POST"])
def center():
    p, t = ctrl.center()
    return jsonify(pan=p, tilt=t)


@app.route("/api/step", methods=["POST"])
def step():
    data = request.get_json(force=True)
    direction = data.get("direction", "")
    amount = int(data.get("step", 5))

    actions = {
        "left":  lambda: ctrl.pan_left(amount),
        "right": lambda: ctrl.pan_right(amount),
        "up":    lambda: ctrl.tilt_up(amount),
        "down":  lambda: ctrl.tilt_down(amount),
    }

    if direction in actions:
        actions[direction]()

    return jsonify(pan=ctrl.pan, tilt=ctrl.tilt)


@app.route("/api/sweep/<axis>", methods=["POST"])
def sweep(axis):
    if axis in ("pan", "tilt"):
        ctrl.sweep(axis, speed=0.01)
    return jsonify(pan=ctrl.pan, tilt=ctrl.tilt)


if __name__ == "__main__":
    print("Starting Pan-Tilt HAT Web Controller...")
    print("Open http://<your-pi-ip>:5000 in a browser")
    app.run(host="0.0.0.0", port=5000, debug=False)
