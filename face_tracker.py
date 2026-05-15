#!/home/servo/pan-tilt-controller/.venv/bin/python3
"""
Face-tracking controller for the Pimoroni Pan-Tilt HAT.
Uses a USB webcam (e.g. Microsoft LifeCam HD-3000) and OpenCV to detect
a face and steer the pan-tilt servos to keep it centred in the frame.

Run:  python3 face_tracker.py
Web:  python3 face_tracker.py --web
      Then open http://<pi-ip>:5001 for a live MJPEG stream + controls.
"""

import argparse
import signal
import sys
import threading
import time

import cv2
from servo_controller import PanTiltController

# ---------------------------------------------------------------------------
# Cascade classifier shipped with OpenCV
# ---------------------------------------------------------------------------
CASCADE_PATH = cv2.data.haarcascades + "haarcascade_frontalface_default.xml"

# ---------------------------------------------------------------------------
# Default tunables (can be overridden via CLI flags)
# ---------------------------------------------------------------------------
DEFAULT_CAMERA = 0          # /dev/video0
FRAME_W = 640
FRAME_H = 480
DETECT_SCALE = 0.5          # Scale factor for faster detection

# PID-like proportional gains (simple P-controller is usually enough)
PAN_KP = 0.12
TILT_KP = 0.10

# Dead-zone: ignore offsets smaller than this fraction of frame size
DEAD_ZONE = 0.05

# Maximum degrees the servo can move per frame (limits jitter)
MAX_STEP = 3


# ---------------------------------------------------------------------------
# FaceTracker
# ---------------------------------------------------------------------------
class FaceTracker:
    """Captures frames, detects faces, and drives the pan-tilt servos."""

    def __init__(self, camera_index: int = DEFAULT_CAMERA,
                 pan_kp: float = PAN_KP, tilt_kp: float = TILT_KP):
        self.ctrl = PanTiltController()
        self.cascade = cv2.CascadeClassifier(CASCADE_PATH)
        if self.cascade.empty():
            raise RuntimeError(f"Could not load cascade from {CASCADE_PATH}")

        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            raise RuntimeError(f"Cannot open camera index {camera_index}")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)

        self.pan_kp = pan_kp
        self.tilt_kp = tilt_kp

        # Latest frame (shared with web streamer)
        self._lock = threading.Lock()
        self._frame = None
        self._tracking = True
        self._running = True

    # ------------------------------------------------------------------
    # Properties
    # ------------------------------------------------------------------
    @property
    def frame(self):
        """Return the latest annotated frame (thread-safe)."""
        with self._lock:
            return self._frame.copy() if self._frame is not None else None

    @property
    def tracking(self) -> bool:
        return self._tracking

    @tracking.setter
    def tracking(self, value: bool):
        self._tracking = value

    # ------------------------------------------------------------------
    # Core loop
    # ------------------------------------------------------------------
    def run(self):
        """Main tracking loop – call from the main thread."""
        print(f"Camera opened ({FRAME_W}x{FRAME_H}). Tracking faces…")
        print("Press Ctrl+C to quit.\n")

        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue

            display = frame.copy()
            center_x, center_y = frame.shape[1] // 2, frame.shape[0] // 2

            if self._tracking:
                faces = self._detect(frame)

                if len(faces) > 0:
                    # Pick the largest face
                    face = max(faces, key=lambda r: r[2] * r[3])
                    x, y, w, h = face
                    fx, fy = x + w // 2, y + h // 2

                    # Normalised error (-1 … +1) relative to frame centre
                    err_x = (fx - center_x) / center_x
                    err_y = (fy - center_y) / center_y

                    self._update_servos(err_x, err_y)

                    # Draw rectangle + crosshair on display frame
                    cv2.rectangle(display, (x, y), (x + w, y + h),
                                  (0, 255, 0), 2)
                    cv2.circle(display, (fx, fy), 4, (0, 255, 0), -1)

            # HUD: servo angles
            cv2.putText(display,
                        f"Pan {self.ctrl.pan:+d}  Tilt {self.ctrl.tilt:+d}",
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 255, 255), 2)
            cv2.putText(display,
                        "TRACKING" if self._tracking else "PAUSED",
                        (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 0) if self._tracking else (0, 0, 255), 1)

            # Draw centre crosshair
            cv2.line(display, (center_x - 15, center_y),
                     (center_x + 15, center_y), (255, 255, 255), 1)
            cv2.line(display, (center_x, center_y - 15),
                     (center_x, center_y + 15), (255, 255, 255), 1)

            with self._lock:
                self._frame = display

    # ------------------------------------------------------------------
    # Detection
    # ------------------------------------------------------------------
    def _detect(self, frame):
        """Detect faces in the frame using the Haar cascade."""
        small = cv2.resize(frame, None,
                           fx=DETECT_SCALE, fy=DETECT_SCALE,
                           interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        gray = cv2.equalizeHist(gray)

        rects = self.cascade.detectMultiScale(
            gray,
            scaleFactor=1.1,
            minNeighbors=5,
            minSize=(30, 30),
        )

        # Scale rectangles back to original frame size
        inv = 1.0 / DETECT_SCALE
        return [(int(x * inv), int(y * inv),
                 int(w * inv), int(h * inv)) for (x, y, w, h) in rects]

    # ------------------------------------------------------------------
    # Servo update (simple P-controller with dead-zone)
    # ------------------------------------------------------------------
    def _update_servos(self, err_x: float, err_y: float):
        """Adjust pan/tilt by a proportional amount based on face offset."""
        if abs(err_x) > DEAD_ZONE:
            delta_pan = err_x * self.pan_kp * 90  # map to degrees
            delta_pan = max(-MAX_STEP, min(MAX_STEP, delta_pan))
            self.ctrl.set_pan(self.ctrl.pan + int(round(delta_pan)))

        if abs(err_y) > DEAD_ZONE:
            delta_tilt = -err_y * self.tilt_kp * 90
            delta_tilt = max(-MAX_STEP, min(MAX_STEP, delta_tilt))
            self.ctrl.set_tilt(self.ctrl.tilt + int(round(delta_tilt)))

    # ------------------------------------------------------------------
    # Cleanup
    # ------------------------------------------------------------------
    def stop(self):
        self._running = False
        self.cap.release()
        self.ctrl.center()
        self.ctrl.disable()
        print("\nFace tracker stopped. Servos centred and disabled.")


# ---------------------------------------------------------------------------
# Optional Flask web UI with MJPEG stream
# ---------------------------------------------------------------------------
def run_web(tracker: FaceTracker, port: int = 5001):
    """Start a lightweight Flask server that streams the annotated video."""
    from flask import Flask, Response, jsonify, render_template_string

    app = Flask(__name__)

    PAGE = """<!DOCTYPE html>
<html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Face Tracker</title>
<style>
  body{margin:0;background:#111;color:#eee;font-family:system-ui;
       display:flex;flex-direction:column;align-items:center;padding:16px}
  h1{color:#00d4ff;font-size:1.4rem;margin-bottom:12px}
  img{border:2px solid #00d4ff44;border-radius:8px;max-width:100%}
  .controls{margin-top:14px;display:flex;gap:10px}
  button{padding:8px 20px;border:1px solid #00d4ff44;border-radius:6px;
         background:#16213e;color:#eee;cursor:pointer;font-size:.95rem}
  button:hover{background:#1a3a5c;border-color:#00d4ff}
  .status{margin-top:10px;font-size:.9rem}
  .status span{color:#00d4ff;font-weight:bold}
</style>
</head><body>
<h1>&#x1F3AF; Face Tracker</h1>
<img src="/video_feed" alt="Camera stream">
<div class="controls">
  <button onclick="fetch('/api/toggle',{method:'POST'}).then(r=>r.json()).then(update)">Toggle Tracking</button>
  <button onclick="fetch('/api/center',{method:'POST'}).then(r=>r.json()).then(update)">Centre Servos</button>
</div>
<div class="status">
  Tracking: <span id="st">—</span> &nbsp;|&nbsp;
  Pan: <span id="pan">—</span>° &nbsp;|&nbsp;
  Tilt: <span id="tilt">—</span>°
</div>
<script>
function update(d){
  document.getElementById('st').textContent=d.tracking?'ON':'OFF';
  document.getElementById('pan').textContent=d.pan;
  document.getElementById('tilt').textContent=d.tilt;
}
setInterval(()=>fetch('/api/status').then(r=>r.json()).then(update),500);
</script>
</body></html>"""

    @app.route("/")
    def index():
        return render_template_string(PAGE)

    def generate():
        while True:
            frame = tracker.frame
            if frame is None:
                time.sleep(0.03)
                continue
            ret, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if not ret:
                continue
            yield (b"--frame\r\n"
                   b"Content-Type: image/jpeg\r\n\r\n" + jpeg.tobytes() + b"\r\n")
            time.sleep(0.03)  # ~30 fps cap

    @app.route("/video_feed")
    def video_feed():
        return Response(generate(),
                        mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/api/status")
    def status():
        return jsonify(tracking=tracker.tracking,
                       pan=tracker.ctrl.pan, tilt=tracker.ctrl.tilt)

    @app.route("/api/toggle", methods=["POST"])
    def toggle():
        tracker.tracking = not tracker.tracking
        return jsonify(tracking=tracker.tracking,
                       pan=tracker.ctrl.pan, tilt=tracker.ctrl.tilt)

    @app.route("/api/center", methods=["POST"])
    def center():
        tracker.ctrl.center()
        return jsonify(tracking=tracker.tracking,
                       pan=tracker.ctrl.pan, tilt=tracker.ctrl.tilt)

    # Run Flask in a daemon thread so the main thread runs the tracker loop
    thread = threading.Thread(target=lambda: app.run(
        host="0.0.0.0", port=port, debug=False, threaded=True
    ), daemon=True)
    thread.start()
    print(f"Web stream available at http://<your-pi-ip>:{port}")


# ---------------------------------------------------------------------------
# CLI entry point
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="Face-tracking pan-tilt controller")
    parser.add_argument("-c", "--camera", type=int, default=DEFAULT_CAMERA,
                        help="Camera device index (default: 0)")
    parser.add_argument("--web", action="store_true",
                        help="Start MJPEG web stream on port 5001")
    parser.add_argument("--port", type=int, default=5001,
                        help="Web stream port (default: 5001)")
    parser.add_argument("--pan-kp", type=float, default=PAN_KP,
                        help=f"Pan proportional gain (default: {PAN_KP})")
    parser.add_argument("--tilt-kp", type=float, default=TILT_KP,
                        help=f"Tilt proportional gain (default: {TILT_KP})")
    args = parser.parse_args()

    tracker = FaceTracker(camera_index=args.camera,
                          pan_kp=args.pan_kp, tilt_kp=args.tilt_kp)

    def shutdown(*_):
        tracker.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    if args.web:
        run_web(tracker, port=args.port)

    tracker.run()


if __name__ == "__main__":
    main()
