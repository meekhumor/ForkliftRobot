import os
import re
import io
import base64
import signal
import subprocess
import threading
import shlex
import json
import math
import time
import urllib.request
import urllib.error
import urllib.parse
import collections
from pathlib import Path

import yaml
from PIL import Image
from flask import Flask, Response, jsonify, render_template, request

try:
    import cv2
except ImportError:
    cv2 = None

try:
    import numpy as np
except ImportError:
    np = None

PROJECT = Path(__file__).resolve().parent.parent
LOG_DIR = PROJECT / "logs"
MAP_DIR = PROJECT / "maps"
ACTIVE_MAP_FILE = MAP_DIR / ".active_map"
ROS_SETUP = "/opt/ros/jazzy/setup.bash"
WS_SETUP = str(Path.home() / "ros2_ws" / "install" / "setup.bash")

LOG_DIR.mkdir(parents=True, exist_ok=True)
MAP_DIR.mkdir(parents=True, exist_ok=True)

app = Flask(__name__, template_folder="templates", static_folder="static")

# ── In-memory debug ring buffers ──────────────────────────────────────────────
_debug_rings: dict = {
    "esp32_net": collections.deque(maxlen=600),   # ESP32 command RTT log
    "api_calls": collections.deque(maxlen=400),   # Flask API call log
    "nav_debug": collections.deque(maxlen=600),   # Navigation & mission events
}
_debug_lock = threading.Lock()

def _dlog(ring: str, msg: str):
    """Append one millisecond-precision line to a debug ring buffer."""
    ms  = int(time.time() * 1000) % 1000
    ts  = time.strftime("%H:%M:%S") + f".{ms:03d}"
    with _debug_lock:
        _debug_rings[ring].append(f"[{ts}]  {msg}")

_api_req_time = threading.local()   # per-thread request start time

# ── Non-blocking drive channel for the approach control loop ─────────────────
# ESP32 RTT is 500-900ms on a phone hotspot. Blocking send_esp32_drive() inside
# the 100ms control loop stalls it to ~700ms/tick, causing the bot to overshoot
# the marker before the stop command arrives.
#
# This channel decouples the two: the control loop always sets the *desired*
# state and returns in <1ms; a background thread sends the latest pending
# command to the ESP32 as fast as the link allows (one outstanding request
# at a time, latest-wins if commands stack up).
class _ApproachDriveChannel:
    def __init__(self):
        self._lock    = threading.Lock()
        self._pending = None      # (left, right) latest desired, or None
        self._last_ok = True      # result of last completed send
        self._event   = threading.Event()
        self._idle    = threading.Event()   # SET when no in-flight HTTP send
        self._idle.set()                    # starts idle
        threading.Thread(target=self._run, daemon=True).start()

    def send(self, left: int, right: int) -> bool:
        """Queue a drive command and return last-known ok status immediately."""
        with self._lock:
            self._pending = (int(left), int(right))
            ok = self._last_ok
        self._idle.clear()   # pending work, no longer idle
        self._event.set()
        return ok

    def flush_stop(self, timeout: float = 2.5) -> bool:
        """Overwrite pending with (0,0) and block until the background thread
        has finished its current in-flight HTTP request AND confirmed the stop.

        On a 700 ms RTT phone hotspot, send_esp32_drive has a 0.5 s timeout so
        every call times out before the ESP32 responds.  Commands still execute
        on the ESP32 but are unacknowledged, meaning a rotation command queued
        on the last approach tick can arrive at the ESP32 *after* all subsequent
        Python stop calls have timed out — causing rotation during the lift.

        flush_stop() guarantees no such delayed packet is still on the wire
        when the caller proceeds to the centering / lift phase.
        Returns True if confirmed idle, False if the timeout was hit.
        """
        with self._lock:
            self._pending = (0, 0)
        self._idle.clear()   # mark non-idle: stop must be sent
        self._event.set()    # wake background if waiting
        return self._idle.wait(timeout=timeout)

    def _run(self):
        while True:
            self._event.wait()
            self._event.clear()
            with self._lock:
                pending = self._pending
                self._pending = None
            if pending is not None:
                ok, _ = send_esp32_drive(pending[0], pending[1])
                with self._lock:
                    self._last_ok = ok
            # Signal idle only when no new command arrived while we were sending.
            with self._lock:
                more = self._pending is not None
            if not more:
                self._idle.set()

_approach_drive = _ApproachDriveChannel()

# ESP32 Motor Controller Configuration (communicates over phone hotspot)
esp32_config = {
    "ip": os.environ.get("ESP32_IP", "10.59.210.232"),
    "port": int(os.environ.get("ESP32_PORT", 80)),
    "online": False,
    "last_check": 0,
    "telemetry": {},
    "fail_streak": 0,   # consecutive poll failures before flipping offline
}

# Fixed ROS processes
COMMANDS = {
    "lidar": (
        f"source {ROS_SETUP} && source {WS_SETUP} && "
        "exec ros2 launch sllidar_ros2 sllidar_c1_launch.py "
        "serial_port:=/dev/ttyUSB1"
    ),
    "transform": (
        f"source {ROS_SETUP} && "
        "exec ros2 run tf2_ros static_transform_publisher "
        "--x 0 --y 0 --z 0 --yaw 3.14159265 --pitch 0 --roll 0 "
        "--frame-id base_link --child-frame-id laser"
    ),
    "odometry": (
        f"source {ROS_SETUP} && source {WS_SETUP} && "
        "exec ros2 launch rf2o_laser_odometry "
        "rf2o_laser_odometry.launch.py"
    ),
    "slam": (
        f"source {ROS_SETUP} && source {WS_SETUP} && "
        "exec ros2 launch slam_toolbox online_async_launch.py "
        f"slam_params_file:={PROJECT}/config/forklift_slam.yaml "
        "use_sim_time:=false"
    ),
    "localization": (
        f"source {ROS_SETUP} && source {WS_SETUP} && "
        f"exec ros2 launch nav2_bringup localization_launch.py "
        f"map:={PROJECT}/maps/forklift_map.yaml "
        f"params_file:={PROJECT}/config/navigation/nav2_params.yaml "
        "use_sim_time:=false"
    ),
    "navigation": (
        f"source {ROS_SETUP} && source {WS_SETUP} && "
        f"exec ros2 launch {PROJECT}/lidar/launch/navigation.launch.py "
        f"params_file:={PROJECT}/config/navigation/nav2_params.yaml "
        "autostart:=true"
    ),
    "bridge": (
        f"source {ROS_SETUP} && source {WS_SETUP} && "
        f"exec python3 {PROJECT}/forklift_bridge/forklift_bridge/cmd_vel_to_esp32.py --ros-args -p esp32_ip:={esp32_config['ip']}"
    ),
    "rosbridge": (
        f"source {ROS_SETUP} && "
        "exec ros2 launch rosbridge_server rosbridge_websocket_launch.xml"
    ),
}

processes = {}
log_handles = {}
lock = threading.RLock()


def detect_lidar_port():
    """Find the active serial port for the RPLIDAR C1 (CP2102N USB to UART)."""
    by_id = Path("/dev/serial/by-id")
    if by_id.exists():
        for p in by_id.glob("*"):
            name = p.name.lower()
            if any(k in name for k in ("cp2102", "silicon_labs", "rplidar", "sllidar", "usb_to_uart")):
                return str(p)
    if Path("/dev/ttyUSB1").exists():
        return "/dev/ttyUSB1"
    if Path("/dev/ttyUSB0").exists():
        return "/dev/ttyUSB0"
    for p in sorted(Path("/dev").glob("ttyUSB*")):
        return str(p)
    return "/dev/ttyUSB1"


def process_running(name):
    proc = processes.get(name)
    return proc is not None and proc.poll() is None


def start_process(name):
    if process_running(name):
        return

    # Open in write mode so each run starts with clean logs (avoiding stale errors from past runs)
    log_file = open(LOG_DIR / f"{name}.log", "w", buffering=1)

    # Dynamic command adjustment
    cmd = COMMANDS[name]
    if name == "lidar":
        try:
            subprocess.run(["pkill", "-9", "-f", "sllidar_node"], stderr=subprocess.DEVNULL)
            time.sleep(0.3)
        except Exception:
            pass
        port = detect_lidar_port()
        cmd = (
            f"source {ROS_SETUP} && source {WS_SETUP} && "
            f"exec ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:={port}"
        )
    elif name == "bridge":
        cmd = f"source {ROS_SETUP} && source {WS_SETUP} && exec python3 {PROJECT}/forklift_bridge/forklift_bridge/cmd_vel_to_esp32.py --ros-args -p esp32_ip:={esp32_config['ip']}"
    elif name == "localization":
        # Clean any orphaned map_server or amcl nodes from previous crashed runs to prevent lifecycle conflicts
        try:
            subprocess.run(["pkill", "-9", "-f", "nav2_map_server|nav2_amcl|lifecycle_manager_localization"], stderr=subprocess.DEVNULL)
            time.sleep(0.3)
        except Exception:
            pass
        active_map = get_active_map_name()
        if not active_map:
            log_file.close()
            raise RuntimeError("No saved map found in maps/. Please map and save a map first.")
        map_yaml = MAP_DIR / f"{active_map}.yaml"
        cmd = (
            f"source {ROS_SETUP} && source {WS_SETUP} && "
            f"exec ros2 launch nav2_bringup localization_launch.py "
            f"map:={shlex.quote(str(map_yaml))} "
            f"params_file:={PROJECT}/config/navigation/nav2_params.yaml "
            "use_sim_time:=false"
        )
    elif name == "rosbridge":
        # Free port 9090 from any lingering orphan instances to prevent [Errno 98] Address already in use
        try:
            subprocess.run(["pkill", "-9", "-f", "rosbridge_websocket|rosapi_node"], stderr=subprocess.DEVNULL)
            subprocess.run("fuser -k 9090/tcp", shell=True, stderr=subprocess.DEVNULL)
            time.sleep(0.5)
        except Exception:
            pass

    proc = subprocess.Popen(
        ["bash", "-lc", cmd],
        cwd=str(PROJECT),
        stdout=log_file,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )

    processes[name] = proc
    log_handles[name] = log_file


def stop_process(name):
    proc = processes.get(name)

    if proc is None:
        return

    if proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass

    handle = log_handles.pop(name, None)
    if handle:
        handle.close()

    processes.pop(name, None)


def mapping_status():
    return {
        name: process_running(name)
        for name in ("rosbridge", "lidar", "transform", "odometry", "slam")
    }


def nav2_status():
    return {
        name: process_running(name)
        for name in ("rosbridge", "lidar", "transform", "odometry", "localization", "navigation", "bridge")
    }


def nuclear_cleanup():
    """Kill ALL stale ROS 2 node processes system-wide and clear Fast DDS SHM.

    This prevents duplicate node accumulation (10 RF2O nodes, 6 smoother servers,
    etc.) that builds up across dashboard restarts when orphaned children escape
    process group tracking.
    """
    patterns = [
        "sllidar_node",
        "rf2o_laser_odometry",
        "static_transform_publisher",
        "slam_toolbox",
        "nav2_map_server",
        "nav2_amcl",
        "lifecycle_manager",
        "controller_server",
        "planner_server",
        "bt_navigator",
        "behavior_server",
        "velocity_smoother",
        "waypoint_follower",
        "smoother_server",
        "rosbridge_websocket",
        "rosapi_node",
        "cmd_vel_to_esp32",
    ]
    for pattern in patterns:
        try:
            subprocess.run(["pkill", "-9", "-f", pattern], stderr=subprocess.DEVNULL)
        except Exception:
            pass

    # Free rosbridge port
    try:
        subprocess.run("fuser -k 9090/tcp", shell=True, stderr=subprocess.DEVNULL)
    except Exception:
        pass

    # Clean stale Fast DDS shared memory segments that cause
    # "Failed init_port fastrtps_port7003 / open_and_lock_file failed" warnings
    try:
        shm_path = Path("/dev/shm")
        for f in shm_path.glob("fastrtps_*"):
            try:
                f.unlink()
            except Exception:
                pass
        for f in shm_path.glob("sem.fastrtps_*"):
            try:
                f.unlink()
            except Exception:
                pass
    except Exception:
        pass

    time.sleep(0.8)


# ---------------- ESP32 Communication Helpers ----------------



def send_esp32_cmd(action, speed=70, timeout=0.5):
    """Send manual movement / lift action to the ESP32.

    Retries once after 200 ms on failure — covers brief hotspot jitter and the
    ~1 s reconnect window after the ESP32 rejoins the mobile hotspot.
    """
    url = f"http://{esp32_config['ip']}:{esp32_config['port']}/cmd?a={urllib.parse.quote(str(action))}&s={int(speed)}"
    for attempt in range(2):
        t0 = time.time()
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "JetsonDashboard/1.0"})
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                rtt = int((time.time() - t0) * 1000)
                esp32_config["online"] = True
                esp32_config["fail_streak"] = 0
                _dlog("esp32_net", f"CMD   a={action:<4s} s={int(speed):3d}  RTT={rtt:4d}ms  OK")
                return True, resp.read().decode("utf-8", errors="ignore")
        except Exception as e:
            rtt = int((time.time() - t0) * 1000)
            if attempt == 0:
                _dlog("esp32_net",
                      f"CMD   a={action:<4s} s={int(speed):3d}  RTT={rtt:4d}ms  RETRY  {e}")
                time.sleep(0.20)
            else:
                _dlog("esp32_net",
                      f"CMD   a={action:<4s} s={int(speed):3d}  RTT={rtt:4d}ms  FAIL  {e}")
                return False, str(e)
    return False, "unreachable"


def send_esp32_drive(left, right, timeout=0.5):
    """Send continuous left/right speed to the ESP32."""
    url = f"http://{esp32_config['ip']}:{esp32_config['port']}/drive?l={int(left)}&r={int(right)}"
    t0 = time.time()
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "JetsonDashboard/1.0"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            rtt = int((time.time() - t0) * 1000)
            esp32_config["online"] = True
            esp32_config["fail_streak"] = 0
            _dlog("esp32_net", f"DRIVE L={left:+4d} R={right:+4d}  RTT={rtt:4d}ms  OK")
            return True, resp.read().decode("utf-8", errors="ignore")
    except Exception as e:
        rtt = int((time.time() - t0) * 1000)
        _dlog("esp32_net", f"DRIVE L={left:+4d} R={right:+4d}  RTT={rtt:4d}ms  FAIL  {e}")
        return False, str(e)


def poll_esp32_status(timeout=1.2):
    """Check ESP32 connection and retrieve telemetry.

    Requires 3 consecutive failures before flipping online → False so that
    transient WiFi jitter (phone hotspot) does not cause visible flicker.
    """
    now = time.time()
    if now - esp32_config["last_check"] < 2.0:
        return esp32_config["online"]

    esp32_config["last_check"] = now
    url = f"http://{esp32_config['ip']}:{esp32_config['port']}/status"
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "JetsonDashboard/1.0"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = json.loads(resp.read().decode("utf-8", errors="ignore"))
            esp32_config["online"] = True
            esp32_config["fail_streak"] = 0
            esp32_config["telemetry"] = data
            return True
    except Exception:
        esp32_config["fail_streak"] += 1
        if esp32_config["fail_streak"] >= 3:
            esp32_config["online"] = False
        return False


# ---------------- Web Routes ----------------

# ── API call timing hooks ─────────────────────────────────────────────────────
# High-frequency endpoints excluded to avoid flooding the api_calls ring.
_API_LOG_SKIP = {"/api/status", "/api/mission/status", "/api/camera/status",
                 "/api/autodock/status", "/api/approach/status",
                 "/api/logs", "/api/logs/debug", "/api/logs/list",
                 "/api/camera/stream", "/"}

@app.before_request
def _before_api():
    _api_req_time.t = time.time()

@app.after_request
def _after_api(response):
    path = request.path
    if path.startswith("/api/") and path not in _API_LOG_SKIP:
        dt = int((time.time() - getattr(_api_req_time, "t", time.time())) * 1000)
        _dlog("api_calls",
              f"{request.method:<6s} {path:<45s} {response.status_code}  {dt:4d}ms")
    return response


@app.route("/")
def home():
    return render_template("index.html")


@app.route("/health")
def health():
    return jsonify(status="online", project="Forklift Robot Control Center")


@app.route("/api/config", methods=["GET", "POST"])
def api_config():
    """Get or update ESP32 controller IP address."""
    if request.method == "POST":
        data = request.get_json() or {}
        new_ip = data.get("ip") or request.form.get("ip")
        new_port = data.get("port") or request.form.get("port")
        if new_ip:
            esp32_config["ip"] = str(new_ip).strip()
        if new_port:
            esp32_config["port"] = int(new_port)
        poll_esp32_status(timeout=0.6)

    return jsonify(
        ip=esp32_config["ip"],
        port=esp32_config["port"],
        online=esp32_config["online"],
        telemetry=esp32_config["telemetry"]
    )


@app.route("/api/status")
def api_status():
    with lock:
        if not process_running("rosbridge"):
            try:
                start_process("rosbridge")
            except Exception:
                pass
        m_state = mapping_status()
        n_state = nav2_status()
        r_running = process_running("rosbridge")

    # Async check ESP32 status
    poll_esp32_status()

    return jsonify(
        status="online",
        mapping=m_state["slam"],
        navigating=n_state["navigation"],
        rosbridge=r_running,
        esp32_online=esp32_config["online"],
        esp32_ip=esp32_config["ip"],
        processes={**m_state, **n_state, "rosbridge": r_running},
        telemetry=esp32_config["telemetry"],
    )


class _ManualCmdChannel:
    """Single-flight, latest-wins sender for manual RC commands.

    The browser repeats the held button every 180 ms. Sending each repeat on
    its own thread stacked 3-5 concurrent requests on the single-threaded
    ESP32 web server, so RTTs grew to ~1 s, half of them timed out and stop
    commands queued behind stale drive commands. Here only one request is on
    the wire at a time; anything arriving meanwhile replaces the pending one.
    A stop that fails is retried unless a newer command has superseded it.
    """
    STOP_ACTIONS = {"S", "LS", "X"}
    STOP_RETRIES = 3

    def __init__(self):
        self._lock    = threading.Lock()
        self._pending = None          # (kind, a, b, attempt)
        self._event   = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def send_cmd(self, action: str, speed: int):
        self._put(("cmd", action, speed, 0))

    def send_drive(self, left: int, right: int):
        self._put(("drive", left, right, 0))

    def clear(self):
        with self._lock:
            self._pending = None

    def _put(self, item):
        with self._lock:
            self._pending = item
        self._event.set()

    def _run(self):
        while True:
            self._event.wait()
            self._event.clear()
            with self._lock:
                item, self._pending = self._pending, None
            if item is None:
                continue
            kind, a, b, attempt = item
            if kind == "drive":
                ok, _ = send_esp32_drive(a, b, timeout=0.8)
                is_stop = a == 0 and b == 0
            else:
                ok, _ = send_esp32_cmd(a, b, timeout=0.8)
                is_stop = a in self.STOP_ACTIONS
            if not ok and is_stop and attempt < self.STOP_RETRIES:
                with self._lock:
                    if self._pending is None:          # nothing newer queued
                        self._pending = (kind, a, b, attempt + 1)
                        self._event.set()

_manual_cmd = _ManualCmdChannel()


@app.route("/api/motor", methods=["GET", "POST"])
def api_motor():
    """Relay RC buttons / speed adjustments from the Jetson web UI to the ESP32.

    Returns immediately to the browser (fire-and-forget) so the button press
    feels instant regardless of WiFi latency to the ESP32.  The actual send
    goes through _manual_cmd: one request in flight, latest command wins,
    failed stops are retried.
    """
    action = request.args.get("a")
    speed  = request.args.get("s", 70)
    left   = request.args.get("l")
    right  = request.args.get("r")

    if request.is_json:
        body   = request.get_json()
        action = action or body.get("action") or body.get("a")
        speed  = body.get("speed") or body.get("s") or speed
        left   = left  or body.get("left")  or body.get("l")
        right  = right or body.get("right") or body.get("r")

    # Any manual command cancels autonomous pipelines
    if action not in (None, "PING") or left is not None:
        if aruco_approach.running():
            aruco_approach.stop("Manual control override")
        if auto_dock.running():
            auto_dock.stop("Manual control override")
        if mission.running():
            mission.stop("Manual control override")

    if not action and (left is None or right is None):
        return jsonify(success=False, error="Missing action 'a' or drive values 'l','r'"), 400

    _action = str(action) if action else None
    _speed  = int(speed)
    _left   = int(float(left))  if left  is not None else None
    _right  = int(float(right)) if right is not None else None

    if _left is not None and _right is not None:
        _manual_cmd.send_drive(_left, _right)
    elif _action:
        _manual_cmd.send_cmd(_action, _speed)
    return jsonify(success=True, message="dispatched")


@app.route("/api/estop", methods=["POST"])
def api_estop():
    """Emergency Stop: immediately halts all ESP32 motors and stops ROS movement."""
    # 0. Abort all autonomous pipelines
    aruco_approach.stop("EMERGENCY STOP")
    auto_dock.stop("EMERGENCY STOP")
    mission.stop("EMERGENCY STOP")

    # 1. Direct hardware stop on ESP32 (drop any queued manual command first
    #    so a stale drive can't be sent after the stop)
    _manual_cmd.clear()
    ok, msg = send_esp32_cmd("X", timeout=1.0)

    # 2. Publish zero cmd_vel in ROS
    stop_cmd = (
        f"source {ROS_SETUP} && "
        "ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0, y: 0, z: 0}, angular: {x: 0, y: 0, z: 0}}'"
    )
    subprocess.Popen(["bash", "-lc", stop_cmd], start_new_session=True)

    return jsonify(success=True, message="EMERGENCY STOP dispatched to all systems")


# ---------------- Mapping Controls ----------------

@app.route("/api/mapping/start", methods=["POST"])
def mapping_start():
    order = ("rosbridge", "lidar", "transform", "odometry", "slam")

    with lock:
        # Nuke ALL stale ROS nodes before starting to prevent duplicate node accumulation
        nuclear_cleanup()
        # Also clear our tracked process table
        for name in list(processes.keys()):
            processes.pop(name, None)
            log_handles.pop(name, None)

        try:
            for name in order:
                start_process(name)
                if processes[name].poll() is not None:
                    raise RuntimeError(f"{name} exited during startup")
                threading.Event().wait(1.5)

            return jsonify(
                success=True,
                message="Mapping processes started",
                processes=mapping_status(),
            )

        except Exception as exc:
            for name in reversed(order):
                stop_process(name)
            return jsonify(success=False, error=str(exc)), 500


@app.route("/api/mapping/stop", methods=["POST"])
def mapping_stop():
    with lock:
        for name in ("slam", "odometry", "transform", "lidar"):
            stop_process(name)

        return jsonify(
            success=True,
            message="Mapping processes stopped",
            processes=mapping_status(),
        )


def sanitize_map_name(raw_name):
    """Sanitize a user-supplied map name into a safe filename stem."""
    if not raw_name:
        return ""
    cleaned = re.sub(r"[^a-zA-Z0-9_-]+", "_", str(raw_name).strip())
    return cleaned.strip("_-")[:64]


def resolve_map_files(name):
    """Return (yaml_path, image_path, meta) for a saved map, or raise FileNotFoundError."""
    safe = sanitize_map_name(name)
    if not safe:
        raise ValueError("Invalid map name")
    yaml_path = MAP_DIR / f"{safe}.yaml"
    if not yaml_path.exists():
        raise FileNotFoundError(f"Map '{safe}' not found")
    with open(yaml_path, "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f) or {}
    img_rel = meta.get("image") or f"{safe}.pgm"
    img_path = Path(img_rel)
    if not img_path.is_absolute():
        img_path = (yaml_path.parent / img_path).resolve()
    if not img_path.exists():
        raise FileNotFoundError(f"Map image '{img_path.name}' not found")
    return yaml_path, img_path, meta


def list_saved_maps():
    """Return metadata for all saved maps in MAP_DIR, newest first."""
    items = []
    for yaml_path in MAP_DIR.glob("*.yaml"):
        try:
            with open(yaml_path, "r", encoding="utf-8") as f:
                meta = yaml.safe_load(f) or {}
            img_rel = meta.get("image") or f"{yaml_path.stem}.pgm"
            img_path = Path(img_rel)
            if not img_path.is_absolute():
                img_path = (yaml_path.parent / img_path).resolve()
            if not img_path.exists():
                continue
            with Image.open(img_path) as im:
                width, height = im.size
            items.append({
                "name": yaml_path.stem,
                "resolution": float(meta.get("resolution", 0.05)),
                "origin": meta.get("origin", [0.0, 0.0, 0.0]),
                "width": width,
                "height": height,
                "mtime": yaml_path.stat().st_mtime,
            })
        except Exception:
            continue
    items.sort(key=lambda m: m["mtime"], reverse=True)
    return items


def get_active_map_name():
    """Return the currently selected map name, falling back to an existing map."""
    if ACTIVE_MAP_FILE.exists():
        candidate = sanitize_map_name(ACTIVE_MAP_FILE.read_text(encoding="utf-8").strip())
        if candidate and (MAP_DIR / f"{candidate}.yaml").exists():
            return candidate
    if (MAP_DIR / "forklift_map.yaml").exists():
        return "forklift_map"
    saved = list_saved_maps()
    return saved[0]["name"] if saved else None


def set_active_map_name(name):
    """Persist the active map name after verifying it exists."""
    safe = sanitize_map_name(name)
    resolve_map_files(safe)
    ACTIVE_MAP_FILE.write_text(safe, encoding="utf-8")
    return safe


def crop_map_files(name, x, y, width, height, save_as=None):
    """Crop a saved map PGM and update its YAML origin and image reference."""
    yaml_path, img_path, meta = resolve_map_files(name)
    with Image.open(img_path) as im:
        orig_w, orig_h = im.size
        x = int(round(x))
        y = int(round(y))
        width = int(round(width))
        height = int(round(height))

        if x < 0 or y < 0 or width < 5 or height < 5 or (x + width) > orig_w or (y + height) > orig_h:
            raise ValueError(
                f"Crop box ({x}, {y}, {width}x{height}) out of bounds for {orig_w}x{orig_h} map"
            )

        cropped = im.crop((x, y, x + width, y + height)).convert("L")

    resolution = float(meta.get("resolution", 0.05))
    origin = meta.get("origin", [0.0, 0.0, 0.0])
    ox = float(origin[0])
    oy = float(origin[1])
    oyaw = float(origin[2]) if len(origin) > 2 else 0.0

    # ROS map_server origin is the bottom-left pixel of the image; image (0,0) is top-left.
    dx_m = x * resolution
    dy_m = (orig_h - (y + height)) * resolution
    new_ox = ox + dx_m * math.cos(oyaw) - dy_m * math.sin(oyaw)
    new_oy = oy + dx_m * math.sin(oyaw) + dy_m * math.cos(oyaw)

    target_name = sanitize_map_name(save_as) if save_as else sanitize_map_name(name)
    if not target_name:
        raise ValueError("Invalid target map name")

    target_pgm = MAP_DIR / f"{target_name}.pgm"
    target_yaml = MAP_DIR / f"{target_name}.yaml"

    cropped.save(target_pgm)
    meta["image"] = target_pgm.name
    meta["origin"] = [round(new_ox, 6), round(new_oy, 6), oyaw]

    with open(target_yaml, "w", encoding="utf-8") as f:
        yaml.safe_dump(meta, f, sort_keys=False)

    set_active_map_name(target_name)
    return {
        "name": target_name,
        "width": width,
        "height": height,
        "resolution": resolution,
        "origin": meta["origin"],
    }


@app.route("/api/map/save", methods=["POST"])
def map_save():
    data = request.get_json(silent=True) or {}
    raw_name = data.get("name", "")
    overwrite = bool(data.get("overwrite", False))

    map_name = sanitize_map_name(raw_name)
    if not map_name:
        map_name = datetime.now().strftime("map_%Y%m%d_%H%M%S")

    output = MAP_DIR / map_name
    if (MAP_DIR / f"{map_name}.yaml").exists() and not overwrite:
        return jsonify(
            success=False,
            exists=True,
            name=map_name,
            error=f"Map '{map_name}' already exists. Choose a different name or confirm overwrite.",
        ), 409

    command = (
        f"source {ROS_SETUP} && source {WS_SETUP} && "
        f"ros2 run nav2_map_server map_saver_cli -f {shlex.quote(str(output))}"
    )

    try:
        result = subprocess.run(
            ["bash", "-lc", command],
            cwd=str(PROJECT),
            capture_output=True,
            text=True,
            timeout=90,
        )

        if result.returncode != 0:
            return jsonify(
                success=False,
                error=(result.stderr or result.stdout)[-3000:],
            ), 500

        set_active_map_name(map_name)

        return jsonify(
            success=True,
            message=f"Map '{map_name}' saved",
            name=map_name,
            active_map=map_name,
            files=[
                str(output) + ".yaml",
                str(output) + ".pgm",
            ],
        )

    except subprocess.TimeoutExpired:
        return jsonify(success=False, error="Map save timed out"), 504


@app.route("/api/maps", methods=["GET"])
def api_maps_list():
    return jsonify(
        success=True,
        maps=list_saved_maps(),
        active_map=get_active_map_name(),
    )


_map_sync_lock = threading.Lock()


def push_active_map_to_ros(timeout_s: int = 12) -> None:
    """Make a running nav2 map_server serve the active saved map.

    map_server publishes /map latched (transient-local). One left over from an
    earlier session keeps serving the pre-crop map, and every new dashboard
    page receives it and draws it over the cropped one. load_map swaps it in
    place. If no map_server is running the call just times out, which is harmless.
    Runs in the background; concurrent requests are skipped.
    """
    name = get_active_map_name()
    if not name:
        return
    yaml_path = MAP_DIR / f"{name}.yaml"

    def _run():
        if not _map_sync_lock.acquire(blocking=False):
            return
        try:
            req = shlex.quote(json.dumps({"map_url": str(yaml_path)}))
            cmd = (f"source {ROS_SETUP} && timeout {int(timeout_s)} "
                   f"ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap {req}")
            res = subprocess.run(["bash", "-lc", cmd], capture_output=True,
                                 text=True, timeout=timeout_s + 5)
            ok = "result=0" in res.stdout.replace(" ", "")
            _dlog("nav_debug", f"MAP SYNC  {name}  -> map_server "
                               f"{'loaded' if ok else 'not running / failed'}")
        except Exception as exc:
            _dlog("nav_debug", f"MAP SYNC  {name}  error: {exc}")
        finally:
            _map_sync_lock.release()

    threading.Thread(target=_run, daemon=True).start()


@app.route("/api/maps/sync", methods=["POST"])
def api_maps_sync():
    """Push the active saved map to a running map_server (see push_active_map_to_ros)."""
    push_active_map_to_ros()
    return jsonify(success=True, active_map=get_active_map_name())


@app.route("/api/maps/select", methods=["POST"])
def api_maps_select():
    data = request.get_json(silent=True) or {}
    name = data.get("name", "")
    try:
        active = set_active_map_name(name)
        push_active_map_to_ros()
        return jsonify(success=True, active_map=active)
    except (ValueError, FileNotFoundError) as exc:
        return jsonify(success=False, error=str(exc)), 404


@app.route("/api/maps/<name>/data", methods=["GET"])
def api_map_data(name):
    try:
        _, img_path, meta = resolve_map_files(name)
        with Image.open(img_path) as im:
            gray = im.convert("L")
            width, height = gray.size
            buf = io.BytesIO()
            gray.save(buf, format="PNG")
            img_b64 = base64.b64encode(buf.getvalue()).decode("ascii")

        origin = meta.get("origin", [0.0, 0.0, 0.0])
        return jsonify(
            success=True,
            name=sanitize_map_name(name),
            image_data_url=f"data:image/png;base64,{img_b64}",
            info={
                "width": width,
                "height": height,
                "resolution": float(meta.get("resolution", 0.05)),
                "origin": {
                    "x": float(origin[0]),
                    "y": float(origin[1]),
                    "yaw": float(origin[2]) if len(origin) > 2 else 0.0,
                },
            },
        )
    except (ValueError, FileNotFoundError) as exc:
        return jsonify(success=False, error=str(exc)), 404
    except Exception as exc:
        return jsonify(success=False, error=str(exc)), 500


@app.route("/api/maps/crop", methods=["POST"])
def api_maps_crop():
    data = request.get_json(silent=True) or {}
    try:
        result = crop_map_files(
            name=data.get("name", ""),
            x=data.get("x", 0),
            y=data.get("y", 0),
            width=data.get("width", 0),
            height=data.get("height", 0),
            save_as=data.get("save_as"),
        )
        push_active_map_to_ros()
        return jsonify(success=True, message=f"Map '{result['name']}' cropped and YAML updated", **result)
    except (ValueError, FileNotFoundError) as exc:
        return jsonify(success=False, error=str(exc)), 400
    except Exception as exc:
        return jsonify(success=False, error=str(exc)), 500


@app.route("/api/maps/<name>", methods=["DELETE"])
def api_maps_delete(name):
    try:
        yaml_path, img_path, _ = resolve_map_files(name)
        safe = yaml_path.stem
        yaml_path.unlink(missing_ok=True)
        if img_path.parent == MAP_DIR:
            img_path.unlink(missing_ok=True)
        if ACTIVE_MAP_FILE.exists() and ACTIVE_MAP_FILE.read_text(encoding="utf-8").strip() == safe:
            ACTIVE_MAP_FILE.unlink(missing_ok=True)
        return jsonify(success=True, deleted=safe, active_map=get_active_map_name())
    except (ValueError, FileNotFoundError) as exc:
        return jsonify(success=False, error=str(exc)), 404


# ---------------- System Logs Viewer API ----------------

@app.route("/api/logs", methods=["GET"])
def api_logs():
    """Retrieve the latest lines of a process log file."""
    name = request.args.get("name", "slam").strip()
    lines_count = int(request.args.get("lines", 120))
    lines_count = min(max(lines_count, 10), 1000)

    # Sanitize process name
    safe_name = os.path.basename(name).replace("..", "").replace(".log", "")
    log_file = LOG_DIR / f"{safe_name}.log"

    if not log_file.exists():
        return jsonify(
            success=False,
            name=safe_name,
            error=f"Log file '{safe_name}.log' not found.",
            content=f"Log file '{safe_name}.log' does not exist yet. It will be generated when '{safe_name}' is started.",
            lines=0
        ), 404

    try:
        with open(log_file, "r", encoding="utf-8", errors="replace") as f:
            last_lines = collections.deque(f, maxlen=lines_count)
        return jsonify(
            success=True,
            name=safe_name,
            content="".join(last_lines),
            lines=len(last_lines)
        )
    except Exception as exc:
        return jsonify(success=False, name=safe_name, error=str(exc), content=""), 500


@app.route("/api/logs/list", methods=["GET"])
def api_logs_list():
    """List available log files."""
    files = sorted([f.stem for f in LOG_DIR.glob("*.log")])
    return jsonify(success=True, logs=files)


@app.route("/api/logs/debug", methods=["GET"])
def api_logs_debug():
    """Return lines from an in-memory debug ring buffer.

    name: esp32_net | api_calls | nav_debug
    lines: max lines to return (default 200)
    """
    name  = request.args.get("name", "nav_debug").strip()
    lines = min(int(request.args.get("lines", 200)), 600)
    if name not in _debug_rings:
        return jsonify(success=False, error=f"Unknown debug log '{name}'. "
                       f"Valid: {', '.join(_debug_rings)}"), 404
    with _debug_lock:
        entries = list(_debug_rings[name])[-lines:]
    if not entries:
        content = f"(no {name} entries yet)"
    else:
        # For esp32_net, prepend a live RTT summary
        if name == "esp32_net":
            rtts = []
            fails = 0
            for e in entries:
                if "RTT=" in e:
                    try:
                        rtts.append(int(e.split("RTT=")[1].split("ms")[0].strip()))
                    except Exception:
                        pass
                if "FAIL" in e:
                    fails += 1
            if rtts:
                header = (f"── ESP32 Network Stats (last {len(entries)} cmds) ──"
                          f"  min={min(rtts)}ms  avg={sum(rtts)//len(rtts)}ms"
                          f"  max={max(rtts)}ms  fails={fails}\n"
                          f"{'─'*60}\n")
            else:
                header = "── No ESP32 commands logged yet ──\n"
            content = header + "\n".join(entries)
        else:
            content = "\n".join(entries)
    return jsonify(success=True, name=name, content=content, lines=len(entries))


# ---------------- Nav2 Autonomous Navigation ----------------

@app.route("/api/nav2/start", methods=["POST"])
def nav2_start():
    order = ("rosbridge", "lidar", "transform", "odometry", "localization", "navigation", "bridge")

    with lock:
        # Nuke ALL stale ROS nodes before starting to prevent duplicate node accumulation
        nuclear_cleanup()
        # Also clear our tracked process table
        for name in list(processes.keys()):
            processes.pop(name, None)
            log_handles.pop(name, None)

        try:
            for name in order:
                start_process(name)
                if processes[name].poll() is not None:
                    raise RuntimeError(f"{name} exited during startup")
                threading.Event().wait(1.5)

            return jsonify(
                success=True,
                message="Autonomous navigation stack started successfully",
                processes=nav2_status(),
            )
        except Exception as exc:
            for name in reversed(order):
                stop_process(name)
            return jsonify(success=False, error=str(exc)), 500


@app.route("/api/nav2/stop", methods=["POST"])
def nav2_stop():
    with lock:
        for name in ("bridge", "navigation", "localization"):
            stop_process(name)
        nuclear_cleanup()
        for name in list(processes.keys()):
            processes.pop(name, None)
            log_handles.pop(name, None)

        return jsonify(
            success=True,
            message="Autonomous navigation stack stopped and all processes cleaned",
            processes=nav2_status(),
        )


@app.route("/api/cleanup", methods=["POST"])
def api_cleanup():
    """Hard-reset: kill ALL ROS processes, clear SHM, reset process table.
    Use this from the dashboard when duplicate nodes have accumulated."""
    with lock:
        nuclear_cleanup()
        for name in list(processes.keys()):
            processes.pop(name, None)
            log_handles.pop(name, None)
    return jsonify(success=True, message="All ROS processes killed and Fast DDS SHM cleared")


@app.route("/api/navigate", methods=["POST"])
def api_navigate():
    """Dispatch navigation goals to Nav2 via NavigateToPose action."""
    try:
        data = request.get_json() or {}
        x = float(data.get("x", 0.0))
        y = float(data.get("y", 0.0))
        yaw = float(data.get("yaw", 0.0))

        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        goal_msg = {
            "pose": {
                "header": {"frame_id": "map"},
                "pose": {
                    "position": {"x": x, "y": y, "z": 0.0},
                    "orientation": {"x": 0.0, "y": 0.0, "z": qz, "w": qw}
                }
            }
        }

        goal_yaml = json.dumps(goal_msg)
        safe_goal_arg = shlex.quote(goal_yaml)

        command = (
            f"source {ROS_SETUP} && source {WS_SETUP} && "
            f"ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose {safe_goal_arg}"
        )

        subprocess.Popen(
            ["bash", "-lc", command],
            cwd=str(PROJECT),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )

        return jsonify(success=True, message=f"Navigation goal dispatched to X: {x:.2f}, Y: {y:.2f}, Yaw: {yaw:.2f}")

    except Exception as exc:
        return jsonify(success=False, error=str(exc)), 500


@app.route("/api/navigate/cancel", methods=["POST"])
def api_navigate_cancel():
    """Halt navigation and stop motors."""
    send_esp32_cmd("S")

    stop_cmd = (
        f"source {ROS_SETUP} && "
        "ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0, y: 0, z: 0}, angular: {x: 0, y: 0, z: 0}}'"
    )
    return jsonify(success=True, message="Navigation cancelled")


@app.route("/api/initialpose", methods=["POST"])
def api_initialpose():
    """Publish an initial pose estimate to /initialpose for AMCL relocalization."""
    try:
        data = request.get_json() or {}
        x = float(data.get("x", 0.0))
        y = float(data.get("y", 0.0))
        yaw = float(data.get("yaw", 0.0))

        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        msg = {
            "header": {"frame_id": "map"},
            "pose": {
                "pose": {
                    "position": {"x": x, "y": y, "z": 0.0},
                    "orientation": {"x": 0.0, "y": 0.0, "z": qz, "w": qw}
                },
                "covariance": [
                    0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.06
                ]
            }
        }
        yaml_arg = shlex.quote(json.dumps(msg))
        cmd = f"source {ROS_SETUP} && ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped {yaml_arg}"
        subprocess.Popen(["bash", "-lc", cmd], start_new_session=True)
        return jsonify(success=True, message=f"Initial pose broadcast to X: {x:.2f}, Y: {y:.2f}")
    except Exception as exc:
        return jsonify(success=False, error=str(exc)), 500


# ---------------- ArUco Marker Detection ----------------

class ArucoMarkerDetector:
    """Detects ArUco markers and estimates their 3D position using the stereo calibration.

    Detection runs on the raw (un-flipped) frame so the calibration intrinsics apply
    directly; overlays are drawn afterwards on the flipped frame shown to the user.
    """

    DICT_NAME = os.environ.get("ARUCO_DICT", "DICT_4X4_50")
    MARKER_SIZE_M = float(os.environ.get("ARUCO_MARKER_CM", 10.0)) / 100.0
    # Saved by the dashboard's distance calibration; overrides ARUCO_MARKER_CM
    SETTINGS_FILE = PROJECT / "config" / "aruco.json"
    CALIB_FILE = PROJECT / "camera" / "calibration" / "stereo_params.npz"

    def __init__(self):
        self.available = False
        self.error = None
        self.calibrated_sensors = []
        self._detector = None
        self._dict = None
        self._params = None
        self._calib = {}          # sensor_id -> (K, D, calib_width)
        self._intrinsics_cache = {}

        if cv2 is None or np is None or not hasattr(cv2, "aruco"):
            self.error = "cv2.aruco not available (install opencv-contrib / python3-opencv)"
            return
        aruco = cv2.aruco
        try:
            dict_id = getattr(aruco, self.DICT_NAME)
            if hasattr(aruco, "ArucoDetector"):  # OpenCV >= 4.7
                self._dict = aruco.getPredefinedDictionary(dict_id)
                self._detector = aruco.ArucoDetector(self._dict, aruco.DetectorParameters())
            else:  # older OpenCV API
                self._dict = aruco.Dictionary_get(dict_id)
                self._params = aruco.DetectorParameters_create()
            self.available = True
        except Exception as exc:
            self.error = f"ArUco init failed: {exc}"
            return

        self._load_settings()
        self.set_marker_size_cm(self.MARKER_SIZE_M * 100.0, save=False)
        self._load_calibration()

    def _load_settings(self):
        try:
            if self.SETTINGS_FILE.exists():
                cm = float(json.loads(self.SETTINGS_FILE.read_text()).get("marker_cm", 0))
                if 0.5 <= cm <= 200:
                    self.MARKER_SIZE_M = cm / 100.0
        except Exception as exc:
            print(f"ArUco: could not read {self.SETTINGS_FILE} ({exc})")

    def set_marker_size_cm(self, cm: float, save: bool = True):
        """Set the physical side length of the marker's black square (cm)."""
        cm = float(cm)
        if not (0.5 <= cm <= 200):
            raise ValueError("marker size must be between 0.5 and 200 cm")
        half = cm / 200.0
        # Corner order required by SOLVEPNP_IPPE_SQUARE (matches ArUco corner order).
        # Assigned as a new array so the capture thread never sees a half-updated value.
        self._obj_points = np.array(
            [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
            dtype=np.float64,
        )
        self.MARKER_SIZE_M = cm / 100.0
        if save:
            self.SETTINGS_FILE.parent.mkdir(parents=True, exist_ok=True)
            self.SETTINGS_FILE.write_text(json.dumps({"marker_cm": round(cm, 3)}, indent=2))

    def _load_calibration(self):
        if not self.CALIB_FILE.exists():
            return
        try:
            data = np.load(self.CALIB_FILE)
            calib_w = float(data["image_size"][0])
            # Sensor 0 = left camera (K1/D1), sensor 1 = right camera (K2/D2)
            self._calib[0] = (data["K1"].astype(np.float64), data["D1"].astype(np.float64), calib_w)
            self._calib[1] = (data["K2"].astype(np.float64), data["D2"].astype(np.float64), calib_w)
            self.calibrated_sensors = [0, 1]
        except Exception as exc:
            print(f"ArUco: could not load calibration ({exc}); using approximate intrinsics.")

    def _intrinsics(self, sensor_id: int, width: int, height: int):
        key = (sensor_id, width, height)
        if key not in self._intrinsics_cache:
            if sensor_id in self._calib:
                K, D, calib_w = self._calib[sensor_id]
                scale = width / calib_w
                K = K.copy()
                K[0, 0] *= scale
                K[1, 1] *= scale
                K[0, 2] *= scale
                K[1, 2] *= scale
            else:
                # IMX219 ~62 deg horizontal FOV -> fx ~= 0.83 * width
                f = 0.83 * width
                K = np.array([[f, 0, width / 2.0], [0, f, height / 2.0], [0, 0, 1]], dtype=np.float64)
                D = np.zeros(5, dtype=np.float64)
            self._intrinsics_cache[key] = (K, D)
        return self._intrinsics_cache[key]

    def detect(self, frame, sensor_id: int, flip_mode: str):
        """Detect markers on the raw frame. Returns a list of detection dicts."""
        if not self.available:
            return []
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._dict, parameters=self._params)
        if ids is None or len(ids) == 0:
            return []

        h, w = frame.shape[:2]
        K, D = self._intrinsics(sensor_id, w, h)
        # Camera mounted upside down / mirrored: flip lateral sign so +x = right in the displayed view
        x_sign = -1.0 if flip_mode in ("180", "hflip") else 1.0

        detections = []
        for marker_corners, marker_id in zip(corners, ids.flatten()):
            pts = marker_corners.reshape(4, 2).astype(np.float64)
            entry = {"id": int(marker_id), "corners": pts}
            ok, _rvec, tvec = cv2.solvePnP(self._obj_points, pts, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                tx, ty, tz = (float(v) for v in tvec.flatten())
                lateral = x_sign * tx
                entry.update({
                    "distance_cm": round(math.sqrt(tx * tx + ty * ty + tz * tz) * 100.0, 1),
                    "forward_cm": round(tz * 100.0, 1),
                    "lateral_cm": round(lateral * 100.0, 1),
                    "bearing_deg": round(math.degrees(math.atan2(lateral, tz)), 1),
                })
            else:
                entry.update({"distance_cm": None, "forward_cm": None, "lateral_cm": None, "bearing_deg": None})
            detections.append(entry)
        detections.sort(key=lambda d: d["distance_cm"] if d["distance_cm"] is not None else 1e9)
        return detections

    @staticmethod
    def draw(frame, detections, flip_mode: str):
        """Draw marker outlines/labels on the already-flipped frame."""
        h, w = frame.shape[:2]
        for det in detections:
            pts = det["corners"].copy()
            if flip_mode == "180":
                pts[:, 0] = (w - 1) - pts[:, 0]
                pts[:, 1] = (h - 1) - pts[:, 1]
            elif flip_mode == "hflip":
                pts[:, 0] = (w - 1) - pts[:, 0]
            elif flip_mode == "vflip":
                pts[:, 1] = (h - 1) - pts[:, 1]
            poly = pts.astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(frame, [poly], True, (0, 255, 120), 2)
            cv2.circle(frame, tuple(int(v) for v in pts[0]), 4, (0, 0, 255), -1)

            label = f"ID {det['id']}"
            if det.get("distance_cm") is not None:
                label += f" | {det['distance_cm']:.0f} cm"
            x = int(max(5, min(pts[:, 0].min(), w - 150)))
            y = int(max(18, pts[:, 1].min() - 8))
            cv2.putText(frame, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(frame, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 120), 2, cv2.LINE_AA)


# ---------------- CSI Camera MJPEG Streaming ----------------

class CSICameraManager:
    """Lazy-loading Jetson CSI camera capture & MJPEG encoder."""

    def __init__(self):
        self.lock = threading.Lock()
        self.frame_cond = threading.Condition(self.lock)
        self.sensor_id = int(os.environ.get("CSI_SENSOR_ID", 0))
        # Default "180" because camera is mounted upside down; supports "180", "hflip", "vflip", "none"
        self.flip_mode = os.environ.get("CSI_FLIP_MODE", "180")
        self.cap = None
        self.running = False
        self.thread = None
        self.latest_jpeg = None
        self.frame_seq = 0
        self.last_frame_time = 0.0
        self.last_client_time = 0.0
        # Returns True while a mission / approach / dock needs the camera, so it
        # stays on even when the dashboard feed is switched off. Set below.
        self.keepalive = lambda: False
        self.active_clients = 0
        self.fps = 0.0
        self.error = None
        self.aruco = ArucoMarkerDetector()
        self.aruco_enabled = os.environ.get("ARUCO_ENABLED", "1") != "0"
        self.aruco_error = None
        self.detections = []

    @staticmethod
    def _csi_pipeline(sensor_id: int) -> str:
        return (
            f"nvarguscamerasrc sensor-id={sensor_id} ! "
            "video/x-raw(memory:NVMM),width=1280,height=720,framerate=30/1 ! "
            "nvvidconv ! "
            "video/x-raw,width=640,height=360,format=BGRx ! "
            "videoconvert ! "
            "video/x-raw,format=BGR ! "
            "appsink max-buffers=1 drop=true sync=false"
        )

    @staticmethod
    def _probe_cap(cap, timeout=3.0):
        """Return True if cap produces a real frame within timeout seconds.

        nvarguscamerasrc returns isOpened()=True even when nvargus-daemon is
        down, but cap.read() then blocks forever — this probe catches that.
        """
        result = [False]

        def _read():
            ret, frame = cap.read()
            result[0] = ret and frame is not None

        t = threading.Thread(target=_read, daemon=True)
        t.start()
        t.join(timeout=timeout)
        return result[0]

    def _open_capture(self, sensor_id: int):
        if cv2 is None:
            self.error = "OpenCV (cv2) is not installed in Python environment"
            return None

        # 1. Try Jetson GStreamer CSI pipeline (requires nvargus-daemon)
        cap = cv2.VideoCapture(self._csi_pipeline(sensor_id), cv2.CAP_GSTREAMER)
        if cap.isOpened() and self._probe_cap(cap, timeout=3.0):
            self.error = None
            return cap
        cap.release()

        # 2. Fallback to standard V4L2 device index
        cap = cv2.VideoCapture(sensor_id)
        if cap.isOpened() and self._probe_cap(cap, timeout=3.0):
            self.error = None
            return cap
        cap.release()

        self.error = f"Could not open CSI sensor {sensor_id} (check ribbon cable / nvargus-daemon)"
        return None

    def start(self, sensor_id=None):
        with self.lock:
            if sensor_id is not None and int(sensor_id) != self.sensor_id:
                self.sensor_id = int(sensor_id)
                self._stop_locked()

            if self.running and self.thread is not None and self.thread.is_alive():
                return True

            self.error = None
            self.running = True
            self.last_client_time = time.time()
            self.thread = threading.Thread(target=self._capture_loop, daemon=True)
            self.thread.start()
            return True

    def _stop_locked(self):
        self.running = False
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:
                pass
            self.cap = None
        self.latest_jpeg = None
        self.fps = 0.0
        self.detections = []
        self.frame_cond.notify_all()

    def stop(self):
        with self.lock:
            self._stop_locked()

    def set_flip_mode(self, mode: str):
        if mode in ("180", "hflip", "vflip", "none"):
            with self.lock:
                self.flip_mode = mode

    def set_aruco_enabled(self, enabled: bool):
        with self.lock:
            self.aruco_enabled = bool(enabled)
            if not self.aruco_enabled:
                self.detections = []

    def _capture_loop(self):
        cap = self._open_capture(self.sensor_id)
        if cap is None:
            with self.lock:
                self.running = False
                self.frame_cond.notify_all()
            return

        with self.lock:
            self.cap = cap

        fps_count = 0
        fps_start = time.time()

        while True:
            with self.lock:
                if not self.running:
                    break
                # Auto-release camera if no browser has watched for > 5 seconds
                if self.active_clients <= 0 and (time.time() - self.last_client_time) > 5.0 \
                        and not self.keepalive():
                    self._stop_locked()
                    break
                flip_mode = self.flip_mode
                aruco_enabled = self.aruco_enabled
                sensor_id = self.sensor_id

            ret, frame = cap.read()
            if not ret or frame is None:
                with self.lock:
                    self.error = f"Lost frames from CSI sensor {self.sensor_id}"
                time.sleep(0.05)
                continue

            # Resize if fallback V4L2 returned a larger frame
            h, w = frame.shape[:2]
            if w > 640:
                new_h = int(h * (640.0 / w))
                frame = cv2.resize(frame, (640, new_h), interpolation=cv2.INTER_AREA)

            # ArUco detection on the raw (un-flipped) frame so calibration applies.
            # Never let a detection error take down the video stream.
            detections = []
            if aruco_enabled:
                try:
                    detections = self.aruco.detect(frame, sensor_id, flip_mode)
                    aruco_error = None
                except Exception as exc:
                    aruco_error = f"ArUco detection error: {exc}"
            else:
                aruco_error = None

            # Apply orientation correction for upside-down / mirrored mount
            if flip_mode == "180":
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            elif flip_mode == "hflip":
                frame = cv2.flip(frame, 1)
            elif flip_mode == "vflip":
                frame = cv2.flip(frame, 0)

            if detections:
                try:
                    self.aruco.draw(frame, detections, flip_mode)
                except Exception as exc:
                    aruco_error = f"ArUco overlay error: {exc}"

            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            if ok:
                now = time.time()
                fps_count += 1
                elapsed = now - fps_start
                with self.lock:
                    if elapsed >= 1.0:
                        self.fps = round(fps_count / elapsed, 1)
                        fps_count = 0
                        fps_start = now
                    self.latest_jpeg = buf.tobytes()
                    self.detections = [
                        {k: v for k, v in d.items() if k != "corners"} for d in detections
                    ]
                    self.aruco_error = aruco_error
                    self.frame_seq += 1
                    self.last_frame_time = now
                    self.error = None
                    self.frame_cond.notify_all()

        try:
            cap.release()
        except Exception:
            pass

    def get_status(self):
        with self.lock:
            return {
                "available": cv2 is not None,
                "streaming": self.running and self.latest_jpeg is not None,
                "sensor_id": self.sensor_id,
                "flip_mode": self.flip_mode,
                "fps": self.fps,
                "clients": self.active_clients,
                "error": self.error,
                "aruco_available": self.aruco.available,
                "aruco_enabled": self.aruco_enabled,
                "aruco_dict": self.aruco.DICT_NAME,
                "aruco_marker_cm": round(self.aruco.MARKER_SIZE_M * 100.0, 2),
                "aruco_calibrated": self.sensor_id in self.aruco.calibrated_sensors,
                "aruco_error": self.aruco_error or self.aruco.error,
                "detections": list(self.detections),
            }


csi_camera = CSICameraManager()


@app.route("/api/camera/stream")
def api_camera_stream():
    """Stream live MJPEG video from the Jetson CSI camera."""
    if cv2 is None:
        return jsonify(success=False, error="OpenCV (cv2) not installed"), 503

    sensor_param = request.args.get("sensor")
    sensor_id = int(sensor_param) if sensor_param in ("0", "1") else None
    flip_param = request.args.get("flip")
    if flip_param in ("180", "hflip", "vflip", "none"):
        csi_camera.set_flip_mode(flip_param)

    csi_camera.start(sensor_id=sensor_id)

    # Wait briefly for the first frame (or immediate error)
    deadline = time.time() + 5.0
    with csi_camera.lock:
        while csi_camera.latest_jpeg is None and time.time() < deadline:
            if not csi_camera.running and csi_camera.error:
                return jsonify(success=False, error=csi_camera.error), 503
            csi_camera.frame_cond.wait(timeout=0.2)
        if csi_camera.latest_jpeg is None and csi_camera.error:
            return jsonify(success=False, error=csi_camera.error), 503

    def generate():
        with csi_camera.lock:
            csi_camera.active_clients += 1
            csi_camera.last_client_time = time.time()
        last_seq = -1
        try:
            while True:
                with csi_camera.lock:
                    if not csi_camera.running:
                        break
                    if csi_camera.frame_seq == last_seq:
                        csi_camera.frame_cond.wait(timeout=0.5)
                    if not csi_camera.running:
                        break
                    jpeg = csi_camera.latest_jpeg
                    seq = csi_camera.frame_seq
                    csi_camera.last_client_time = time.time()

                if jpeg is not None and seq != last_seq:
                    last_seq = seq
                    yield (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                        + jpeg
                        + b"\r\n"
                    )
        finally:
            with csi_camera.lock:
                csi_camera.active_clients = max(0, csi_camera.active_clients - 1)
                csi_camera.last_client_time = time.time()

    resp = Response(generate(), mimetype="multipart/x-mixed-replace; boundary=frame")
    resp.headers["Cache-Control"] = "no-cache, no-store, must-revalidate"
    resp.headers["Pragma"] = "no-cache"
    resp.headers["Expires"] = "0"
    resp.headers["X-Accel-Buffering"] = "no"
    return resp


@app.route("/api/camera/frame.jpg")
def api_camera_frame():
    """Single latest JPEG frame (fallback / snapshot)."""
    if cv2 is None:
        return jsonify(success=False, error="OpenCV (cv2) not installed"), 503
    csi_camera.start()
    with csi_camera.lock:
        csi_camera.last_client_time = time.time()
        jpeg = csi_camera.latest_jpeg
    if jpeg is None:
        return jsonify(success=False, error=csi_camera.error or "No frame yet"), 503
    resp = Response(jpeg, mimetype="image/jpeg")
    resp.headers["Cache-Control"] = "no-cache, no-store, must-revalidate"
    return resp


@app.route("/api/camera/aruco/calibrate", methods=["POST"])
def api_aruco_calibrate():
    """Fix ArUco distance scale.

    Body: {"actual_cm": 15}  -> uses the nearest marker currently in view
          {"marker_cm": 2.6} -> set the marker's black-square size directly
    PnP distance scales linearly with marker size, so
    new_size = old_size * actual / measured.
    """
    data = request.get_json() or {}
    aruco = csi_camera.aruco
    if not aruco.available:
        return jsonify(success=False, error=aruco.error or "ArUco not available"), 503
    old_cm = aruco.MARKER_SIZE_M * 100.0
    try:
        if "marker_cm" in data:
            new_cm = float(data["marker_cm"])
            measured = None
        else:
            actual = float(data.get("actual_cm", 0))
            if actual <= 0:
                return jsonify(success=False, error="actual_cm must be > 0"), 400
            with csi_camera.lock:
                dets = [d for d in csi_camera.detections if d.get("distance_cm")]
            if not dets:
                return jsonify(success=False, error="No marker in view - hold one in front of the camera"), 400
            measured = dets[0]["distance_cm"]
            new_cm = old_cm * actual / measured
        aruco.set_marker_size_cm(new_cm)
    except (TypeError, ValueError) as exc:
        return jsonify(success=False, error=str(exc)), 400
    return jsonify(
        success=True,
        old_marker_cm=round(old_cm, 2),
        marker_cm=round(new_cm, 2),
        measured_cm=measured,
        message=f"Marker size set to {new_cm:.2f} cm (was {old_cm:.2f} cm)",
    )


@app.route("/api/camera/status", methods=["GET"])
def api_camera_status():
    return jsonify(success=True, **csi_camera.get_status())


@app.route("/api/camera/select", methods=["POST"])
def api_camera_select():
    data = request.get_json() or {}
    action = data.get("action", "start")
    if action == "stop":
        csi_camera.stop()
        return jsonify(success=True, message="Camera stream stopped", **csi_camera.get_status())

    if "flip" in data:
        csi_camera.set_flip_mode(str(data["flip"]))

    if "aruco" in data:
        csi_camera.set_aruco_enabled(bool(data["aruco"]))

    if "sensor" in data:
        sensor = int(data["sensor"])
        if sensor not in (0, 1):
            return jsonify(success=False, error="sensor must be 0 or 1"), 400
        csi_camera.stop()
        time.sleep(0.2)
        csi_camera.start(sensor_id=sensor)

    return jsonify(success=True, **csi_camera.get_status())


# ---------------- ArUco Auto-Approach ----------------

class ArucoApproach:
    """Aligns the forklift to face the nearest ArUco marker then drives forward
    until it is within stop_cm of the marker.

    Phases:
      ALIGNING   – bearing outside threshold → rotate in place
      APPROACHING – bearing OK → drive forward (slow close to target)
      SEARCHING  – no detection → hold still, keep trying
      DONE       – within stop_cm → stopped
      STOPPED    – user/e-stop cancelled
      FAILED     – too many ESP32 comms errors
    """

    TICK_S            = 0.10   # control loop period
    STALE_FRAME_S     = 0.50   # treat older frames as "no detection"
    ALIGN_DEG         = 5.0    # bearing tolerance for final centering pass
    STEER_DEG         = 20.0   # below this: steer-while-driving; above: rotate in place
    ALIGN_SPEED       = 60     # max PWM for alignment / steering correction
    DRIVE_SPEED       = 90     # PWM for forward approach
    SLOW_SPEED        = 45     # PWM when < SLOW_CM from target (reduced: ESP32 RTT ~700ms means 45cm of uncontrolled travel between commands)
    SLOW_CM           = 60.0   # distance at which we slow down (raised to give more braking runway)
    SCAN_SPEED        = 45     # PWM for left-right search rotation
    SCAN_WAIT_S       = 1.5    # seconds of no detection before scanning
    SCAN_SWEEP_S      = 1.2    # seconds to rotate each direction
    SCAN_PAUSE_S      = 1.5    # seconds to hold still after each rotation (let camera detect)
    LIFT_SPEED        = 140    # PWM for auto-lift after reaching target
    LIFT_DURATION_S   = 5.0    # seconds to raise fork after docking
    FINAL_ALIGN_DEG   = 2.0    # bearing tolerance for final centering pass

    def __init__(self, camera):
        self.camera = camera
        self.lock = threading.Lock()
        self.thread = None
        self._stop_requested = False
        self.state       = "IDLE"
        self.message     = "Idle"
        self.stop_cm     = 11.0
        self.target_id   = None
        self.lift_action = "raise"
        self.last_det    = {}
        self.esp_errors  = 0

    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, stop_cm: float = 11.0, target_id: int = None,
              lift_action: str = "raise", drive_speed: int = None):
        with self.lock:
            if self.running():
                raise RuntimeError("Auto-approach already running")
            self.stop_cm     = float(stop_cm)
            self.target_id   = target_id
            self.lift_action = lift_action
            self._drive_speed = int(drive_speed) if drive_speed is not None else self.DRIVE_SPEED
            self._stop_requested = False
            self.esp_errors = 0
            self.last_det = {}
            self.state = "ALIGNING"
            self.message = "Starting…"
            self.camera.set_aruco_enabled(True)
            self.camera.start()
            self.thread = threading.Thread(target=self._loop, daemon=True)
            self.thread.start()

    def stop(self, reason: str = "Stopped by user"):
        was_running = self.running()
        with self.lock:
            self._stop_requested = True
            self.state = "STOPPED"
            self.message = reason
        if was_running:
            if self.thread and self.thread is not threading.current_thread():
                self.thread.join(timeout=1.5)
            send_esp32_drive(0, 0)

    def _loop(self):
        # Sweep sequence: right → center → left → center (one full sweep).
        # Repeated twice = 8 half-steps.  After both sweeps, stop with FAILED.
        SCAN_DIRS  = [1, -1, -1, 1,   1, -1, -1, 1]   # 2 × (R · L ·)
        SCAN_LABEL = ["→ right", "· center", "← left", "· center"] * 2

        search_elapsed   = 0.0
        scan_step        = 0
        scan_phase_start = None
        scan_pausing     = False   # True while holding still after a rotation
        scan_pause_start = None
        _prev_phase      = None   # for phase-transition debug logging

        def _log_phase(new_phase: str, detail: str = ""):
            nonlocal _prev_phase
            if new_phase != _prev_phase:
                _dlog("nav_debug", f"APPROACH PHASE  {_prev_phase} → {new_phase}  {detail}")
                _prev_phase = new_phase

        try:
            while True:
                tick_start = time.time()

                with self.lock:
                    if self._stop_requested:
                        break
                    stop_cm = self.stop_cm

                # Keep camera alive even when no browser stream is open
                with self.camera.lock:
                    self.camera.last_client_time = tick_start
                    fresh = (tick_start - self.camera.last_frame_time) <= self.STALE_FRAME_S
                    raw_dets = list(self.camera.detections) if fresh else []
                if not self.camera.running:
                    self.camera.start()

                # Filter by target marker ID if specified
                with self.lock:
                    tid = self.target_id
                detections = [d for d in raw_dets if tid is None or d.get("id") == tid]

                if not fresh or not detections:
                    search_elapsed += self.TICK_S

                    if search_elapsed >= self.SCAN_WAIT_S:
                        if scan_phase_start is None:
                            scan_phase_start = tick_start

                        if scan_pausing:
                            # Holding still — give camera time to detect
                            _approach_drive.send(0, 0)
                            pause_elapsed = tick_start - scan_pause_start
                            remaining_pause = self.SCAN_PAUSE_S - pause_elapsed
                            if remaining_pause <= 0:
                                # Pause done — advance to next direction
                                scan_step       += 1
                                scan_pausing     = False
                                scan_phase_start = tick_start
                                if scan_step >= len(SCAN_DIRS):
                                    _approach_drive.send(0, 0)
                                    with self.lock:
                                        self.state   = "FAILED"
                                        self.message = "Marker not found after 2 sweeps — stopped"
                                    break
                            sweep_num = min(scan_step // 4 + 1, 2)
                            msg = f"Sweep {sweep_num}/2 — looking… {max(0.0, remaining_pause):.1f}s"
                        else:
                            # Rotating phase
                            if tick_start - scan_phase_start >= self.SCAN_SWEEP_S:
                                # Rotation done — stop and hold
                                scan_pausing     = True
                                scan_pause_start = tick_start
                                _approach_drive.send(0, 0)
                                sweep_num = scan_step // 4 + 1
                                msg = f"Sweep {sweep_num}/2 — holding to detect…"
                            else:
                                if scan_step >= len(SCAN_DIRS):
                                    _approach_drive.send(0, 0)
                                    with self.lock:
                                        self.state   = "FAILED"
                                        self.message = "Marker not found after 2 sweeps — stopped"
                                    break
                                turn = self.SCAN_SPEED * SCAN_DIRS[scan_step]
                                _approach_drive.send(turn, -turn)
                                sweep_num = scan_step // 4 + 1
                                msg = f"Sweep {sweep_num}/2 {SCAN_LABEL[scan_step]}"
                    else:
                        _approach_drive.send(0, 0)
                        msg = f"No marker — scanning in {self.SCAN_WAIT_S - search_elapsed:.1f}s"

                    _log_phase("SEARCHING", msg)
                    with self.lock:
                        self.state = "SEARCHING"
                        self.message = msg
                    time.sleep(max(0.0, self.TICK_S - (time.time() - tick_start)))
                    continue

                # Marker found — reset search state for next loss
                search_elapsed   = 0.0
                scan_step        = 0
                scan_phase_start = None
                scan_pausing     = False
                scan_pause_start = None

                det = detections[0]  # nearest marker
                bearing   = float(det.get("bearing_deg") or 0.0)
                forward   = float(det.get("forward_cm")  or det.get("distance_cm") or 999.0)
                dist      = float(det.get("distance_cm") or 999.0)

                with self.lock:
                    self.last_det = det

                # ── Stop condition ───────────────────────────────────────────
                if forward <= stop_cm:
                    _log_phase("CENTERING", f"dist={forward:.0f}cm ≤ stop={stop_cm}cm  bearing={bearing:+.1f}°")
                    # Wait for the background thread to finish its current in-flight
                    # HTTP send (up to 2.5s) and confirm a stop.  This is the critical
                    # guard: without it, a rotation command from the last approach tick
                    # can arrive at the ESP32 *after* all subsequent 0.5s-timeout sync
                    # stops have already returned, causing the bot to rotate mid-lift.
                    _approach_drive.flush_stop(timeout=2.5)
                    send_esp32_drive(0, 0, timeout=2.0)   # confirmed stop, long timeout

                    # ── Final centering: rotate until bearing ≈ 0 ───────────
                    # Uses direct synchronous sends so no rotation command can be
                    # in-flight when the lift phase starts.
                    while True:
                        with self.lock:
                            if self._stop_requested:
                                break
                        with self.camera.lock:
                            fc_fresh = (time.time() - self.camera.last_frame_time) <= self.STALE_FRAME_S
                            fc_dets  = list(self.camera.detections) if fc_fresh else []
                        if not fc_dets:
                            send_esp32_drive(0, 0)
                            break
                        fc_bearing = float(fc_dets[0].get("bearing_deg") or 0.0)
                        if abs(fc_bearing) <= self.FINAL_ALIGN_DEG:
                            send_esp32_drive(0, 0)
                            break
                        if fc_bearing > 0:
                            send_esp32_drive(self.ALIGN_SPEED, -self.ALIGN_SPEED)
                        else:
                            send_esp32_drive(-self.ALIGN_SPEED, self.ALIGN_SPEED)
                        with self.lock:
                            self.state   = "CENTERING"
                            self.message = f"Final centre — {fc_bearing:+.1f}°"
                        time.sleep(self.TICK_S)

                    # Final confirmed stop with a long enough timeout to actually
                    # get an ACK back from the ESP32 (avg RTT ~700ms on hotspot).
                    send_esp32_drive(0, 0, timeout=2.0)
                    # Let motors physically settle before lifting
                    time.sleep(0.5)

                    # ── Raise or lower fork for LIFT_DURATION_S seconds ─────
                    with self.lock:
                        lift_cmd  = "UP"   if self.lift_action == "raise" else "DOWN"
                        lift_verb = "Raising" if lift_cmd == "UP" else "Lowering"
                        done_msg  = "fork raised" if lift_cmd == "UP" else "fork lowered"

                    _log_phase("LIFTING", f"{lift_verb} fork  dur={self.LIFT_DURATION_S}s")
                    lift_start = time.time()
                    while True:
                        with self.lock:
                            if self._stop_requested:
                                break
                        elapsed = time.time() - lift_start
                        if elapsed >= self.LIFT_DURATION_S:
                            break
                        send_esp32_cmd(lift_cmd, self.LIFT_SPEED)
                        remaining = self.LIFT_DURATION_S - elapsed
                        with self.lock:
                            self.state   = "LIFTING"
                            self.message = f"{lift_verb} fork — {remaining:.1f}s"
                        time.sleep(0.25)

                    send_esp32_cmd("LS")
                    with self.lock:
                        self.state   = "DONE"
                        self.message = f"Docked at {forward:.0f} cm — {done_msg}"
                    break

                # ── Drive toward marker (proportional steer-while-driving) ────
                # Large bearing → rotate in place (proportional speed, no overshoot)
                # Small / medium bearing → drive forward with differential steering
                # This prevents oscillation and keeps the marker in view.

                if abs(bearing) > self.STEER_DEG:
                    # Proportional rotation: full speed at 60°+, minimum 20 PWM
                    turn_pct   = min(1.0, abs(bearing) / 60.0)
                    turn_speed = max(20, int(self.ALIGN_SPEED * turn_pct))
                    if bearing > 0:
                        left, right = turn_speed, -turn_speed
                    else:
                        left, right = -turn_speed, turn_speed
                    ok = _approach_drive.send(left, right)
                    _log_phase("ALIGNING", f"bearing={bearing:+.1f}°  dist={forward:.0f}cm")
                    with self.lock:
                        self.state   = "ALIGNING"
                        self.message = f"Aligning — {bearing:+.1f}° (rotating)"
                else:
                    # Steer while driving: bearing > 0 → turn right (left faster)
                    fwd   = self.SLOW_SPEED if forward < self.SLOW_CM else self._drive_speed
                    steer = int(bearing * self.ALIGN_SPEED / self.STEER_DEG)
                    left  = max(-255, min(255, fwd + steer))
                    right = max(-255, min(255, fwd - steer))
                    ok = _approach_drive.send(left, right)
                    _log_phase("APPROACHING", f"dist={forward:.0f}cm  bearing={bearing:+.1f}°  fwd_pwm={fwd}")
                    with self.lock:
                        self.state   = "APPROACHING"
                        self.message = f"Approaching — {forward:.0f} cm, bearing {bearing:+.1f}°"

                # _approach_drive.send() returns last-known ok; track consecutive failures
                self.esp_errors = 0 if ok else self.esp_errors + 1
                if self.esp_errors >= 10:   # raised from 5: async means ok lags by one send
                    with self.lock:
                        self.state = "FAILED"
                        self.message = "ESP32 not responding — aborted"
                    break

                time.sleep(max(0.0, self.TICK_S - (time.time() - tick_start)))

        finally:
            # Cancel any pending async command, then send confirmed sync stop.
            _approach_drive.send(0, 0)   # update pending so next background send is a stop
            send_esp32_drive(0, 0)       # confirmed stop right now
            send_esp32_cmd("S")

    def status(self):
        with self.lock:
            return {
                "running":      self.running(),
                "state":        self.state,
                "message":      self.message,
                "stop_cm":      self.stop_cm,
                "target_id":    self.target_id,
                "lift_action":  self.lift_action,
                "drive_speed":  getattr(self, "_drive_speed", self.DRIVE_SPEED),
                "bearing_deg":  self.last_det.get("bearing_deg"),
                "forward_cm":   self.last_det.get("forward_cm"),
                "distance_cm":  self.last_det.get("distance_cm"),
                "marker_id":    self.last_det.get("id"),
            }


aruco_approach = ArucoApproach(csi_camera)


@app.route("/api/approach/start", methods=["POST"])
def api_approach_start():
    if not csi_camera.aruco.available:
        return jsonify(success=False, error=csi_camera.aruco.error or "ArUco not available"), 503
    data = request.get_json() or {}
    stop_cm   = float(data.get("stop_cm", 11.0))
    raw_id    = data.get("target_id")
    target_id = int(raw_id) if raw_id is not None else None
    try:
        aruco_approach.start(stop_cm=stop_cm, target_id=target_id)
    except RuntimeError as exc:
        return jsonify(success=False, error=str(exc)), 409
    return jsonify(success=True, **aruco_approach.status())


@app.route("/api/approach/stop", methods=["POST"])
def api_approach_stop():
    aruco_approach.stop("Stopped by user")
    return jsonify(success=True, **aruco_approach.status())


@app.route("/api/approach/status", methods=["GET"])
def api_approach_status():
    return jsonify(success=True, **aruco_approach.status())


# =============================================================================
# AUTO-DOCK PIPELINE  (Nav2 → ArUco approach chained serially)
# =============================================================================

class AutoDockPipeline:
    """Run Nav2 navigation then ArUco approach as one continuous pipeline.

    Phase flow:
      NAVIGATING  – ros2 action send_goal running; ArUco early-trigger watching
      APPROACHING – approach/align/centre/lift (delegated to ArucoApproach)
      DONE / FAILED / STOPPED – terminal states mirrored from ArucoApproach
    """

    ARUCO_EARLY_CM = 30.0   # start approach if ArUco seen within this range

    def __init__(self, camera, approach: ArucoApproach):
        self.camera   = camera
        self.approach = approach
        self.lock     = threading.Lock()
        self.thread   = None
        self._stop_requested = False
        self._nav_proc       = None
        self.state        = "IDLE"
        self.message      = "Idle"
        self.nav_goal     = {}
        self.stop_cm      = 11.0
        self.early_cm     = self.ARUCO_EARLY_CM
        self.target_id    = None   # None = any ArUco; int = specific marker only
        self.flip_heading = False  # flip AMCL yaw 180° before nav (same as Mission flip)

    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def set_flip(self, on: bool) -> None:
        with self.lock:
            self.flip_heading = bool(on)

    def status(self):
        with self.lock:
            return {
                "state":        self.state,
                "message":      self.message,
                "nav_goal":     self.nav_goal,
                "stop_cm":      self.stop_cm,
                "early_cm":     self.early_cm,
                "target_id":    self.target_id,
                "flip_heading": self.flip_heading,
                "running":      self.running(),
                "approach":     self.approach.status(),
            }

    def start(self, x: float, y: float, yaw: float,
              stop_cm: float = 11.0, early_cm: float = ARUCO_EARLY_CM,
              target_id: int = None):
        with self.lock:
            if self.running():
                raise RuntimeError("Auto-dock already running")
            self.nav_goal  = {"x": x, "y": y, "yaw": yaw}
            self.stop_cm   = float(stop_cm)
            self.early_cm  = float(early_cm)
            self.target_id = int(target_id) if target_id is not None else None
            self._stop_requested = False
            self.state   = "NAVIGATING"
            id_str = f"ID {self.target_id}" if self.target_id is not None else "any marker"
            self.message = f"Navigating to ({x:.2f}, {y:.2f}) — target {id_str}…"
            self.camera.set_aruco_enabled(True)
            self.camera.start()
            self.thread = threading.Thread(target=self._loop, daemon=True)
            self.thread.start()

    def _scan_for_marker(self, target_id: int = None, timeout_s: float = 15.0) -> bool:
        """Rotate slowly to find the target ArUco marker.
        target_id=None accepts any marker. Returns True when found."""
        scan_speed = ArucoApproach.SCAN_SPEED
        tick       = 0.10
        elapsed    = 0.0
        label = f"ID {target_id}" if target_id is not None else "any marker"
        with self.lock:
            self.message = f"Scanning for ArUco {label}…"
        while elapsed < timeout_s:
            with self.lock:
                if self._stop_requested:
                    break
            with self.camera.lock:
                fresh = (time.time() - self.camera.last_frame_time) <= 0.5
                dets  = list(self.camera.detections) if fresh else []
            if target_id is not None:
                hits = [d for d in dets if d.get("id") == target_id]
            else:
                hits = dets
            if hits:
                send_esp32_drive(0, 0)
                dist = hits[0].get("distance_cm") or 0
                with self.lock:
                    self.message = f"Found ArUco {label} at {dist:.0f} cm — starting approach"
                time.sleep(0.3)
                return True
            send_esp32_drive(scan_speed, -scan_speed)
            with self.lock:
                self.message = f"Scanning for ArUco {label}… {timeout_s - elapsed:.0f}s"
            time.sleep(tick)
            elapsed += tick
        send_esp32_drive(0, 0)
        return False

    def stop(self, reason: str = "Stopped by user"):
        was_running = self.running()
        with self.lock:
            self._stop_requested = True
            self.state   = "STOPPED"
            self.message = reason
        if was_running:
            proc = self._nav_proc
            if proc:
                MissionPipeline._kill_proc_group(proc)
            send_esp32_cmd("S")
            if self.approach.running():
                self.approach.stop(reason)

    def _loop(self):
        try:
            # Apply heading flip before navigation if the toggle is on.
            # Reads the live AMCL pose, rotates yaw 180°, and re-publishes
            # /initialpose so Nav2 plans from the correct orientation.
            with self.lock:
                do_flip = self.flip_heading
            if do_flip:
                with self.lock:
                    self.message = "Flipping map heading 180°…"
                pose = mission._current_amcl_pose()
                if pose is not None:
                    flipped_yaw = math.atan2(
                        math.sin(pose["yaw"] + math.pi),
                        math.cos(pose["yaw"] + math.pi),
                    )
                    _dlog("nav_debug",
                          f"AUTODOCK FLIP  ({pose['x']:.2f}, {pose['y']:.2f})  "
                          f"yaw {pose['yaw']:.2f} → {flipped_yaw:.2f}")
                    mission._publish_initial_pose(
                        {"x": pose["x"], "y": pose["y"], "yaw": flipped_yaw}
                    )
                else:
                    _dlog("nav_debug", "AUTODOCK FLIP skipped — could not read /amcl_pose")
                with self.lock:
                    self.message = "Map heading flipped — navigating…"

            nav = self.nav_goal
            qz  = math.sin(nav["yaw"] / 2.0)
            qw  = math.cos(nav["yaw"] / 2.0)
            goal_msg = {
                "pose": {
                    "header": {"frame_id": "map"},
                    "pose": {
                        "position":    {"x": nav["x"], "y": nav["y"], "z": 0.0},
                        "orientation": {"x": 0.0, "y": 0.0, "z": qz, "w": qw},
                    }
                }
            }
            command = (
                f"source {ROS_SETUP} && source {WS_SETUP} && "
                f"ros2 action send_goal /navigate_to_pose "
                f"nav2_msgs/action/NavigateToPose {shlex.quote(json.dumps(goal_msg))}"
            )
            proc = subprocess.Popen(
                ["bash", "-lc", command],
                cwd=str(PROJECT),
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            with self.lock:
                self._nav_proc = proc

            # ── Phase 1: Wait for nav complete or ArUco early trigger ────────
            # If target_id is set, only the specific marker triggers early exit.
            # If target_id is None, any detected marker triggers (old behaviour).
            with self.lock:
                tid = self.target_id
            id_label = f"ID {tid}" if tid is not None else "any marker"
            aruco_triggered = False

            while True:
                with self.lock:
                    if self._stop_requested:
                        MissionPipeline._kill_proc_group(proc)
                        return

                if proc.poll() is not None:         # Nav2 action completed
                    _dlog("nav_debug",
                          f"AUTODOCK NAV DONE  target={id_label} → scanning")
                    self._scan_for_marker(target_id=tid)
                    break

                # ArUco early-trigger: ID-filtered when target_id is set
                with self.camera.lock:
                    fresh = (time.time() - self.camera.last_frame_time) <= 0.5
                    dets  = list(self.camera.detections) if fresh else []
                if tid is not None:
                    candidates = [d for d in dets if d.get("id") == tid]
                else:
                    candidates = dets

                nearest_cm = 9999
                if candidates:
                    nearest_cm = candidates[0].get("distance_cm") or 9999
                    if nearest_cm < self.early_cm:
                        aruco_triggered = True
                        MissionPipeline._kill_proc_group(proc)
                        send_esp32_cmd("S")
                        _dlog("nav_debug",
                              f"AUTODOCK EARLY TRIGGER  {id_label}  "
                              f"{nearest_cm:.0f}cm < {self.early_cm:.0f}cm")
                        break

                with self.lock:
                    self.message = (
                        f"ArUco {id_label} at {nearest_cm:.0f} cm — switching to approach"
                        if aruco_triggered else
                        f"Navigating to ({nav['x']:.1f}, {nav['y']:.1f})… [{id_label}]"
                    )
                time.sleep(0.3)

            with self.lock:
                if self._stop_requested:
                    return

            # ── Phase 2: ArUco approach ──────────────────────────────────────
            with self.lock:
                self.state   = "APPROACHING"
                self.message = f"ArUco approach starting — {id_label}…"

            if self.approach.running():
                self.approach.stop("Auto-dock taking over")
                time.sleep(0.3)

            self.approach.start(stop_cm=self.stop_cm, target_id=tid)

            while self.approach.running():
                with self.lock:
                    if self._stop_requested:
                        self.approach.stop("Auto-dock cancelled")
                        return
                a = self.approach.status()
                with self.lock:
                    self.state   = a["state"]
                    self.message = a["message"]
                time.sleep(0.1)

            # Mirror final approach state
            a = self.approach.status()
            with self.lock:
                self.state   = a["state"]
                self.message = a["message"]

        except Exception as exc:
            with self.lock:
                self.state   = "FAILED"
                self.message = str(exc)


auto_dock = AutoDockPipeline(csi_camera, aruco_approach)


@app.route("/api/autodock/start", methods=["POST"])
def api_autodock_start():
    data      = request.get_json() or {}
    x         = float(data.get("x",        0.0))
    y         = float(data.get("y",        0.0))
    yaw       = float(data.get("yaw",      0.0))
    stop_cm   = float(data.get("stop_cm",  11.0))
    early_cm  = float(data.get("early_cm", AutoDockPipeline.ARUCO_EARLY_CM))
    raw_id    = data.get("target_id")
    target_id = int(raw_id) if raw_id is not None else None
    try:
        auto_dock.start(x, y, yaw, stop_cm=stop_cm, early_cm=early_cm,
                        target_id=target_id)
    except RuntimeError as exc:
        return jsonify(success=False, error=str(exc)), 409
    return jsonify(success=True, **auto_dock.status())


@app.route("/api/autodock/stop", methods=["POST"])
def api_autodock_stop():
    auto_dock.stop("Stopped by user")
    return jsonify(success=True, **auto_dock.status())


@app.route("/api/autodock/status", methods=["GET"])
def api_autodock_status():
    return jsonify(success=True, **auto_dock.status())


@app.route("/api/autodock/flip", methods=["POST"])
def api_autodock_flip():
    data = request.get_json() or {}
    auto_dock.set_flip(bool(data.get("flip_heading", False)))
    return jsonify(success=True, **auto_dock.status())


# =============================================================================
# MISSION PIPELINE  (pick-and-place: source → pickup → destination → drop)
# =============================================================================

class MissionPipeline:
    """Full pick-and-place: navigate to source → ArUco approach + raise →
    navigate to destination → ArUco approach + lower.

    Steps (reflected in `step_idx`):
      0  GO_TO_SOURCE
      1  PICKUP
      2  GO_TO_DEST
      3  DROP
      4  DONE  (terminal)
    """

    STEP_NAMES = ["GO_TO_SOURCE", "PICKUP", "GO_TO_DEST", "DROP"]
    ARUCO_EARLY_CM = 30.0

    def __init__(self, camera, approach: ArucoApproach):
        self.camera   = camera
        self.approach = approach
        self.lock     = threading.Lock()
        self.thread   = None
        self._stop_requested = False
        self._nav_proc       = None
        self.state     = "IDLE"
        self.message   = "Idle"
        self.step      = ""
        self.step_idx  = -1
        self.completed = []
        # Per-leg "map heading is 180° off" correction, toggled from the dashboard.
        # When on, the robot's AMCL heading is flipped right before that leg's nav.
        self.flip          = {"source": False, "dest": False}
        self._flipped_legs = set()

    def set_flip(self, leg: str, on: bool):
        if leg not in self.flip:
            raise ValueError(f"unknown leg {leg!r}")
        with self.lock:
            self.flip[leg] = bool(on)
        _dlog("nav_debug", f"NAV FLIP TOGGLE  {leg}={'ON' if on else 'OFF'}")

    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def status(self):
        with self.lock:
            return {
                "running":    self.running(),
                "state":      self.state,
                "message":    self.message,
                "step":       self.step,
                "step_idx":   self.step_idx,
                "completed":  list(self.completed),
                "flip":       dict(self.flip),
                "approach":   self.approach.status(),
            }

    def start(self, source_goal: dict, source_id: int,
              dest_goal: dict,   dest_id: int,
              stop_cm: float = 11.0,
              src_early_cm: float = ARUCO_EARLY_CM,
              dst_early_cm: float = ARUCO_EARLY_CM,
              drive_speed: int = 90):
        with self.lock:
            if self.running():
                raise RuntimeError("Mission already running")
            self._source_goal  = source_goal
            self._source_id    = int(source_id)
            self._dest_goal    = dest_goal
            self._dest_id      = int(dest_id)
            self._stop_cm      = float(stop_cm)
            self._src_early_cm = float(src_early_cm)
            self._dst_early_cm = float(dst_early_cm)
            self._drive_speed  = int(drive_speed)
            self._stop_requested = False
            self._nav_proc       = None          # clear ref from any previous mission
            self._flipped_legs   = set()
            self.step      = "GO_TO_SOURCE"
            self.step_idx  = 0
            self.completed = []
            self.state     = "RUNNING"
            self.message   = "Mission starting…"
            self.camera.set_aruco_enabled(True)
            self.camera.start()
            self.thread = threading.Thread(target=self._loop, daemon=True)
            self.thread.start()

    def resume(self):
        with self.lock:
            if self.running():
                raise RuntimeError("Mission already running")
            if self.state not in ("STOPPED", "FAILED"):
                raise RuntimeError("Nothing to resume")
            self._stop_requested = False
            self.state   = "RUNNING"
            self.message = "Resuming mission…"
            resume_from  = max(0, self.step_idx if self.step_idx >= 0 else 0)
        _dlog("nav_debug", f"MISSION RESUME  from step_idx={resume_from} ({self.STEP_NAMES[resume_from] if resume_from < len(self.STEP_NAMES) else '?'})")
        self.thread = threading.Thread(
            target=self._loop, kwargs={"start_from": resume_from}, daemon=True
        )
        self.thread.start()

    def stop(self, reason: str = "Stopped by user"):
        was_running = self.running()
        _dlog("nav_debug", f"MISSION STOP  reason={reason!r}")
        with self.lock:
            self._stop_requested = True
            self.state   = "STOPPED"
            self.message = reason
        if was_running:
            proc = self._nav_proc
            if proc:
                self._kill_proc_group(proc)
            send_esp32_cmd("S")
            if self.approach.running():
                self.approach.stop(reason)

    def _reset_nav2(self):
        """Cancel any active Nav2 goals and clear both costmaps.

        Called at the start of each fresh mission so leftover goals from a
        previous run (e.g. ones whose action-client subprocess was killed by an
        early-trigger) don't silently continue, and so accumulated sensor
        markings in the costmaps don't corrupt the new mission's path plan.
        """
        # Cancel all active goals on /navigate_to_pose.
        # Sending goal_id = all-zeros + stamp = {0,0} is the ROS2 convention for
        # "cancel every active goal on this action server".
        cancel_cmd = (
            f"source {ROS_SETUP} && source {WS_SETUP} && "
            f"ros2 service call /navigate_to_pose/_action/cancel_goal "
            f"action_msgs/srv/CancelGoal "
            f"'{{goal_info: {{goal_id: {{uuid: [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}},"
            f" stamp: {{sec: 0, nanosec: 0}}}}}}' 2>/dev/null || true"
        )
        # Clear accumulated obstacle markings from previous paths.
        clear_cmd = (
            f"source {ROS_SETUP} && source {WS_SETUP} && "
            f"ros2 service call /global_costmap/clear_entirely_global_costmap "
            f"nav2_msgs/srv/ClearEntireCostmap '{{}}' 2>/dev/null && "
            f"ros2 service call /local_costmap/clear_entirely_local_costmap "
            f"nav2_msgs/srv/ClearEntireCostmap '{{}}' 2>/dev/null || true"
        )
        for cmd, label in [(cancel_cmd, "cancel goals"), (clear_cmd, "clear costmaps")]:
            try:
                subprocess.run(["bash", "-lc", cmd],
                               timeout=6.0,
                               stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL)
            except subprocess.TimeoutExpired:
                _dlog("nav_debug", f"Nav2 reset: {label} timed out (non-fatal)")
        _dlog("nav_debug", "Nav2 reset: active goals cancelled + costmaps cleared")

    @staticmethod
    def _kill_proc_group(proc):
        """Kill the entire process group so ros2 child doesn't keep driving."""
        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGKILL)
        except (ProcessLookupError, OSError):
            try:
                proc.kill()
            except Exception:
                pass

    def _navigate(self, goal: dict, target_id: int, early_cm: float = None) -> bool:
        """Send nav goal subprocess; return True when goal reached / ArUco found."""
        if early_cm is None:
            early_cm = self._src_early_cm
        _dlog("nav_debug",
              f"NAV GOAL SENT  target_id={target_id}  "
              f"goal=({goal['x']:.2f}, {goal['y']:.2f}, yaw={goal['yaw']:.2f})  "
              f"early_trigger={early_cm:.0f}cm")
        qz = math.sin(goal["yaw"] / 2.0)
        qw = math.cos(goal["yaw"] / 2.0)
        goal_msg = {
            "pose": {
                "header": {"frame_id": "map"},
                "pose": {
                    "position":    {"x": goal["x"], "y": goal["y"], "z": 0.0},
                    "orientation": {"x": 0.0, "y": 0.0, "z": qz, "w": qw},
                }
            }
        }
        command = (
            f"source {ROS_SETUP} && source {WS_SETUP} && "
            f"ros2 action send_goal /navigate_to_pose "
            f"nav2_msgs/action/NavigateToPose {shlex.quote(json.dumps(goal_msg))}"
        )
        proc = subprocess.Popen(
            ["bash", "-lc", command],
            cwd=str(PROJECT),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,   # own process group → killpg cleans up ros2 child
        )
        with self.lock:
            self._nav_proc = proc

        nav_start = time.time()
        while True:
            with self.lock:
                if self._stop_requested:
                    self._kill_proc_group(proc)
                    return False
            if proc.poll() is not None:
                elapsed = time.time() - nav_start
                _dlog("nav_debug", f"NAV GOAL REACHED  target_id={target_id}  elapsed={elapsed:.1f}s → scanning for marker")
                # Nav goal reached — scan environment for target marker before approach
                self._scan_for_marker(target_id)
                return True
            # Early trigger: ArUco marker seen within range → skip remaining nav
            with self.camera.lock:
                fresh = (time.time() - self.camera.last_frame_time) <= 0.5
                dets  = list(self.camera.detections) if fresh else []
            matches = [d for d in dets if d.get("id") == target_id]
            if matches:
                dist = matches[0].get("distance_cm") or 9999
                if dist < early_cm:
                    elapsed = time.time() - nav_start
                    _dlog("nav_debug",
                          f"EARLY TRIGGER  id={target_id}  dist={dist:.0f}cm < {early_cm:.0f}cm  elapsed={elapsed:.1f}s → aborting nav")
                    self._kill_proc_group(proc)
                    send_esp32_cmd("S")
                    return True
            time.sleep(0.3)

    def _scan_for_marker(self, target_id: int, timeout_s: float = 15.0) -> bool:
        """Rotate slowly (up to full 360°) to find target ArUco in the environment.
        Stops as soon as the marker is detected. Returns True if found."""
        scan_speed = ArucoApproach.SCAN_SPEED   # 45 PWM — slow enough to detect
        tick       = 0.10
        elapsed    = 0.0

        with self.lock:
            self.message = f"Scanning for ArUco ID {target_id}…"

        while elapsed < timeout_s:
            with self.lock:
                if self._stop_requested:
                    break

            # Check camera for the target marker
            with self.camera.lock:
                fresh = (time.time() - self.camera.last_frame_time) <= 0.5
                dets  = list(self.camera.detections) if fresh else []
            matches = [d for d in dets if d.get("id") == target_id]

            if matches:
                send_esp32_drive(0, 0)
                dist = matches[0].get("distance_cm") or 0
                with self.lock:
                    self.message = f"Found ArUco ID {target_id} at {dist:.0f} cm — starting approach"
                time.sleep(0.3)   # let bot settle before approach
                return True

            # Rotate clockwise slowly
            send_esp32_drive(scan_speed, -scan_speed)
            with self.lock:
                remaining = timeout_s - elapsed
                self.message = f"Scanning environment… {remaining:.0f}s"

            time.sleep(tick)
            elapsed += tick

        send_esp32_drive(0, 0)
        return False

    def _relocalize_at_source(self):
        """Re-localize AMCL after the pickup approach maneuvers.

        The approach loop (search rotations, centering rotations, 11 cm drive-up
        to the shelf) makes RF2O/AMCL drift.  When GO_TO_DEST then starts, Nav2
        plans from that drifted position instead of the actual source location.

        Fix: publish /initialpose at the source XY with very high yaw covariance
        (σ ≈ π rad, i.e. effectively "any heading") so AMCL spreads its particles
        at the correct map position but lets the LIDAR scan determine the heading.
        This avoids the previous 180° flip problem: source_goal.yaw points *into*
        the approach corridor, but after approach the robot is facing the shelf
        (≈ 180° opposite), so locking the yaw was always wrong.
        """
        x   = self._source_goal["x"]
        y   = self._source_goal["y"]
        yaw = self._source_goal["yaw"]   # rough hint only; high cov lets AMCL ignore it
        qz  = math.sin(yaw / 2.0)
        qw  = math.cos(yaw / 2.0)
        msg = {
            "header": {"frame_id": "map"},
            "pose": {
                "pose": {
                    "position": {"x": x, "y": y, "z": 0.0},
                    "orientation": {"x": 0.0, "y": 0.0, "z": qz, "w": qw},
                },
                "covariance": [
                    0.25, 0.0, 0.0, 0.0, 0.0, 0.0,   # XY position covariance (σ≈0.5m)
                    0.0,  0.25, 0.0, 0.0, 0.0, 0.0,
                    0.0,  0.0,  0.0, 0.0, 0.0, 0.0,
                    0.0,  0.0,  0.0, 0.0, 0.0, 0.0,
                    0.0,  0.0,  0.0, 0.0, 0.0, 0.0,
                    0.0,  0.0,  0.0, 0.0, 0.0, 9.87,  # yaw covariance ≈ π² → all headings
                ],
            },
        }
        yaml_arg = shlex.quote(json.dumps(msg))
        cmd = (f"source {ROS_SETUP} && "
               f"ros2 topic pub --once /initialpose "
               f"geometry_msgs/msg/PoseWithCovarianceStamped {yaml_arg}")
        subprocess.Popen(["bash", "-lc", cmd], start_new_session=True,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        _dlog("nav_debug",
              f"POST-PICKUP RELOCALIZE  xy=({x:.2f}, {y:.2f})  "
              f"yaw_cov=π² (AMCL finds heading from LIDAR)  settling 2.5s")
        with self.lock:
            self.message = f"Re-localizing at source ({x:.2f}, {y:.2f})…"
        time.sleep(2.5)   # AMCL convergence time before GO_TO_DEST navigation

    def _current_amcl_pose(self, timeout_s: float = 6.0):
        """Latest AMCL pose as {x, y, yaw}, or None. /amcl_pose is transient-local,
        so this returns immediately even when the robot is standing still."""
        cmd = (f"source {ROS_SETUP} && "
               f"ros2 topic echo --once --qos-durability transient_local "
               f"--qos-reliability reliable /amcl_pose "
               f"geometry_msgs/msg/PoseWithCovarianceStamped")
        try:
            out = subprocess.run(["bash", "-lc", cmd], capture_output=True,
                                 text=True, timeout=timeout_s).stdout
            msg = yaml.safe_load(out.split("\n---")[0])
            p = msg["pose"]["pose"]
            q = p["orientation"]
            yaw = math.atan2(2.0 * (q["w"] * q["z"] + q["x"] * q["y"]),
                             1.0 - 2.0 * (q["y"] ** 2 + q["z"] ** 2))
            return {"x": float(p["position"]["x"]), "y": float(p["position"]["y"]), "yaw": yaw}
        except Exception as exc:
            _dlog("nav_debug", f"AMCL pose read failed: {exc}")
            return None

    def _flip_heading(self, leg: str) -> None:
        """Rotate the robot's map heading by 180° (same x, y) when the leg's
        toggle is on — fixes 'moves forward in reality, backward on the map'."""
        with self.lock:
            wanted = self.flip.get(leg) and leg not in self._flipped_legs
        if not wanted:
            return
        with self.lock:
            self.message = f"Flipping map heading 180° before {leg} leg…"
        pose = self._current_amcl_pose()
        if pose is None:
            with self.lock:
                self.message = "Heading flip skipped — could not read /amcl_pose"
            return
        yaw = pose["yaw"] + math.pi
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        self._flipped_legs.add(leg)
        _dlog("nav_debug",
              f"NAV FLIP  leg={leg}  ({pose['x']:.2f}, {pose['y']:.2f})  "
              f"yaw {pose['yaw']:.2f} → {yaw:.2f}")
        self._publish_initial_pose({"x": pose["x"], "y": pose["y"], "yaw": yaw})
        with self.lock:
            self.message = f"Map heading flipped 180° — navigating to {leg}…"

    def _publish_initial_pose(self, goal: dict):
        """Tell AMCL the robot's current location so Nav2 plans from the right spot."""
        x   = goal.get("x",   0.0)
        y   = goal.get("y",   0.0)
        yaw = goal.get("yaw", 0.0)
        qz  = math.sin(yaw / 2.0)
        qw  = math.cos(yaw / 2.0)
        msg = {
            "header": {"frame_id": "map"},
            "pose": {
                "pose": {
                    "position": {"x": x, "y": y, "z": 0.0},
                    "orientation": {"x": 0.0, "y": 0.0, "z": qz, "w": qw}
                },
                "covariance": [
                    0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.06
                ]
            }
        }
        yaml_arg = shlex.quote(json.dumps(msg))
        cmd = (f"source {ROS_SETUP} && "
               f"ros2 topic pub --once /initialpose "
               f"geometry_msgs/msg/PoseWithCovarianceStamped {yaml_arg}")
        subprocess.Popen(["bash", "-lc", cmd], start_new_session=True)
        _dlog("nav_debug", f"INITIAL POSE PUBLISHED  ({x:.2f}, {y:.2f})  yaw={yaw:.2f}  waiting 1.5s for AMCL")
        with self.lock:
            self.message = f"Pose reset at source ({x:.2f}, {y:.2f}) — planning to destination…"
        time.sleep(1.5)   # give AMCL time to relocalize before nav starts

    def _do_approach(self, target_id: int, lift_action: str) -> bool:
        """Run ArUco approach; return True on DONE, False on FAILED/STOPPED."""
        _dlog("nav_debug", f"APPROACH START  target_id={target_id}  lift={lift_action}  stop_cm={self._stop_cm}")
        if self.approach.running():
            self.approach.stop("Mission taking over")
            time.sleep(0.3)
        self.approach.start(
            stop_cm=self._stop_cm,
            target_id=target_id,
            lift_action=lift_action,
            drive_speed=self._drive_speed,
        )
        while self.approach.running():
            with self.lock:
                if self._stop_requested:
                    self.approach.stop("Mission aborted")
                    return False
            a = self.approach.status()
            with self.lock:
                self.message = a["message"]
            time.sleep(0.1)
        result = self.approach.status()["state"] == "DONE"
        _dlog("nav_debug", f"APPROACH END  target_id={target_id}  success={result}  state={self.approach.status()['state']}")
        return result

    def _loop(self, start_from: int = 0):
        try:
            # On a fresh start (not a resume), cancel any Nav2 goals left over
            # from previous missions and clear costmap obstacle accumulation.
            # Also confirm the robot is physically stopped before nav begins.
            if start_from == 0:
                send_esp32_cmd("S")
                send_esp32_drive(0, 0)
                _dlog("nav_debug", "MISSION START  resetting Nav2 state before first step")
                self._reset_nav2()

            steps = [
                ("GO_TO_SOURCE", 0, lambda: self._flip_heading("source") or
                                            self._navigate(self._source_goal, self._source_id, self._src_early_cm)),
                ("PICKUP",       1, lambda: self._do_approach(self._source_id, "raise")),
                # No AMCL reset here: AMCL + RF2O keep tracking through the pickup, and the
                # robot is NOT at the source goal pose after early-trigger/scan/approach.
                # Forcing /initialpose to the source goal (whose yaw can be ~180° off the
                # real heading) flipped the map pose so forward motion showed as backward.
                ("GO_TO_DEST",   2, lambda: self._flip_heading("dest") or
                                            self._navigate(self._dest_goal, self._dest_id, self._dst_early_cm)),
                ("DROP",         3, lambda: self._do_approach(self._dest_id,   "lower")),
            ]

            for step_name, idx, action in steps:
                if idx < start_from:
                    continue
                with self.lock:
                    if self._stop_requested:
                        return
                    self.step     = step_name
                    self.step_idx = idx
                    self.message  = f"Step {idx+1}/4: {step_name.replace('_', ' ').title()}…"

                _dlog("nav_debug", f"MISSION STEP  [{idx+1}/4]  {step_name}")
                step_t = time.time()
                if not action():
                    _dlog("nav_debug", f"MISSION STEP FAILED/STOPPED  {step_name}  after {time.time()-step_t:.1f}s")
                    return   # stopped or failed — stop() already set state

                _dlog("nav_debug", f"MISSION STEP DONE  {step_name}  took {time.time()-step_t:.1f}s")
                with self.lock:
                    self.completed.append(step_name)

                # After PICKUP: approach maneuvers drift AMCL.  Re-localize at
                # the source position before GO_TO_DEST so Nav2 plans from the
                # correct map location, not from wherever AMCL drifted to.
                # Also clear costmaps — the approach path leaves sensor markings
                # near the shelf that would make GO_TO_DEST plan around phantoms.
                if step_name == "PICKUP":
                    with self.lock:
                        if self._stop_requested:
                            return
                    self._relocalize_at_source()
                    for srv in ["/global_costmap/clear_entirely_global_costmap",
                                "/local_costmap/clear_entirely_local_costmap"]:
                        try:
                            cmd = (f"source {ROS_SETUP} && source {WS_SETUP} && "
                                   f"ros2 service call {srv} "
                                   f"nav2_msgs/srv/ClearEntireCostmap '{{}}' "
                                   f"2>/dev/null || true")
                            subprocess.run(["bash", "-lc", cmd], timeout=4.0,
                                           stdout=subprocess.DEVNULL,
                                           stderr=subprocess.DEVNULL)
                        except subprocess.TimeoutExpired:
                            _dlog("nav_debug", f"POST-PICKUP costmap clear timed out: {srv}")
                    _dlog("nav_debug", "POST-PICKUP costmaps cleared → GO_TO_DEST ready")

            with self.lock:
                self.step     = "DONE"
                self.step_idx = 4
                self.state    = "DONE"
                self.message  = "Mission complete — box delivered!"

        except Exception as exc:
            with self.lock:
                self.state   = "FAILED"
                self.message = str(exc)


mission = MissionPipeline(csi_camera, aruco_approach)
csi_camera.keepalive = lambda: (mission.running() or aruco_approach.running()
                                or auto_dock.running())


def _esp_keepalive_loop():
    """Ping the ESP32 every 3 s while idle.

    Mobile hotspots drop WiFi clients that go quiet for ~10-30 s (power
    saving).  Sending a /status request every 3 s keeps the association alive
    without interfering with any active pipeline.
    """
    while True:
        time.sleep(3)
        if mission.running() or aruco_approach.running() or auto_dock.running():
            continue   # pipelines are already sending traffic
        url = f"http://{esp32_config['ip']}:{esp32_config['port']}/status"
        try:
            req = urllib.request.Request(
                url, headers={"User-Agent": "JetsonDashboard/1.0"})
            with urllib.request.urlopen(req, timeout=1.0) as resp:
                esp32_config["online"] = True
                esp32_config["fail_streak"] = 0
                esp32_config["last_check"] = time.time()
        except Exception:
            esp32_config["fail_streak"] += 1
            if esp32_config["fail_streak"] >= 3:
                esp32_config["online"] = False
            esp32_config["last_check"] = time.time()


threading.Thread(target=_esp_keepalive_loop, daemon=True,
                 name="esp-keepalive").start()


@app.route("/api/mission/start", methods=["POST"])
def api_mission_start():
    data = request.get_json() or {}
    try:
        mission.start(
            source_goal = {
                "x":   float(data.get("source_x",   0.0)),
                "y":   float(data.get("source_y",   0.0)),
                "yaw": float(data.get("source_yaw", 0.0)),
            },
            source_id    = int(data.get("source_id",  0)),
            dest_goal    = {
                "x":   float(data.get("dest_x",   0.0)),
                "y":   float(data.get("dest_y",   0.0)),
                "yaw": float(data.get("dest_yaw", 0.0)),
            },
            dest_id      = int(data.get("dest_id",    1)),
            stop_cm      = float(data.get("stop_cm",      11.0)),
            src_early_cm = float(data.get("src_early_cm", MissionPipeline.ARUCO_EARLY_CM)),
            dst_early_cm = float(data.get("dst_early_cm", MissionPipeline.ARUCO_EARLY_CM)),
            drive_speed  = int(data.get("drive_speed",    90)),
        )
    except RuntimeError as exc:
        return jsonify(success=False, error=str(exc)), 409
    return jsonify(success=True, **mission.status())


@app.route("/api/mission/flip", methods=["POST"])
def api_mission_flip():
    """Toggle the per-leg 180° map-heading flip: {"source": bool} and/or {"dest": bool}.
    Can be changed while a mission runs; it applies when that leg starts."""
    data = request.get_json() or {}
    for leg in ("source", "dest"):
        if leg in data:
            mission.set_flip(leg, bool(data[leg]))
    return jsonify(success=True, **mission.status())


@app.route("/api/mission/stop", methods=["POST"])
def api_mission_stop():
    mission.stop("Stopped by user")
    return jsonify(success=True, **mission.status())


@app.route("/api/mission/resume", methods=["POST"])
def api_mission_resume():
    try:
        mission.resume()
    except RuntimeError as exc:
        return jsonify(success=False, error=str(exc)), 409
    return jsonify(success=True, **mission.status())


@app.route("/api/mission/status", methods=["GET"])
def api_mission_status():
    return jsonify(success=True, **mission.status())


# ═══════════════════════════════════════════════════════════════════════════════
# ARUCO MARKER REGISTRY  –  persistent positions + voice mission support
# ═══════════════════════════════════════════════════════════════════════════════

ARUCO_REGISTRY_FILE = PROJECT / "aruco_registry.json"
APPROACH_DIST_M   = 0.80    # metres in front of marker face → nav goal
VOICE_TRIGGER_CM  = 90.0    # ArUco early-trigger for voice-commanded missions


def _load_registry() -> dict:
    if ARUCO_REGISTRY_FILE.exists():
        try:
            return json.loads(ARUCO_REGISTRY_FILE.read_text())
        except Exception:
            pass
    return {}


def _save_registry(reg: dict) -> None:
    ARUCO_REGISTRY_FILE.write_text(json.dumps(reg, indent=2))


def _approach_pose(marker: dict) -> dict:
    """Nav goal 80 cm in front of the ArUco marker; robot faces the marker."""
    yaw = float(marker["yaw"])
    back = yaw + math.pi
    return {
        "x":   round(float(marker["x"]) + APPROACH_DIST_M * math.cos(yaw), 4),
        "y":   round(float(marker["y"]) + APPROACH_DIST_M * math.sin(yaw), 4),
        "yaw": round(math.atan2(math.sin(back), math.cos(back)),           4),
    }


@app.route("/api/aruco/registry", methods=["GET"])
def api_aruco_registry_get():
    reg = _load_registry()
    result = {mid: dict(m, approach=_approach_pose(m)) for mid, m in reg.items()}
    return jsonify(success=True, markers=result)


@app.route("/api/aruco/registry", methods=["POST"])
def api_aruco_registry_save():
    data = request.get_json() or {}
    mid  = str(data.get("id", "")).strip()
    if not mid:
        return jsonify(success=False, error="id required"), 400
    reg = _load_registry()
    reg[mid] = {
        "x":     float(data["x"]),
        "y":     float(data["y"]),
        "yaw":   float(data["yaw"]),
        "label": str(data.get("label", f"Marker {mid}")),
    }
    _save_registry(reg)
    result = {k: dict(v, approach=_approach_pose(v)) for k, v in reg.items()}
    return jsonify(success=True, markers=result)


@app.route("/api/aruco/registry/<marker_id>", methods=["DELETE"])
def api_aruco_registry_delete(marker_id):
    reg = _load_registry()
    reg.pop(str(marker_id), None)
    _save_registry(reg)
    result = {k: dict(v, approach=_approach_pose(v)) for k, v in reg.items()}
    return jsonify(success=True, markers=result)


# ── Voice command ID extraction ───────────────────────────────────────────────
# Chrome's speech engine usually writes small numbers as words ("from one to
# two") and often mishears them as homophones ("to"/"two", "for"/"four"), so the
# transcript is normalised to digits before the ID patterns are applied.
_UNITS = {
    "zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6,
    "seven": 7, "eight": 8, "nine": 9, "ten": 10, "eleven": 11, "twelve": 12,
    "thirteen": 13, "fourteen": 14, "fifteen": 15, "sixteen": 16,
    "seventeen": 17, "eighteen": 18, "nineteen": 19,
}
_TENS = {"twenty": 20, "thirty": 30, "forty": 40, "fifty": 50, "sixty": 60,
         "seventy": 70, "eighty": 80, "ninety": 90}
# Mishearings, only trusted right after a slot keyword ("from too" → "from 2").
_HOMOPHONES = {"won": 1, "to": 2, "too": 2, "tu": 2, "for": 4, "fore": 4,
               "free": 3, "tree": 3, "sex": 6, "ate": 8, "oh": 0, "nein": 9,
               "tin": 10, "then": 10}
_SLOT_KW = {"from", "to", "at", "source", "destination", "dest", "id",
            "marker", "number", "no", "station", "rack", "location", "point",
            "pick", "drop", "deliver", "place", "put", "on", "into", "in"}
# Filler words between a keyword and the number ("from marker 3", "to ID 5").
_FILLER = r'(?:(?:the|a|an|id|i\s?d|idea|marker|markers|aruco|arco|number|no|station|rack|location|position|point|parcel|item|box|crate|pallet|it|up)\s+)*'
_SRC_RE = [
    rf'\bsource\s+{_FILLER}(\d+)',
    rf'\bfrom\s+{_FILLER}(\d+)',
    rf'\b(?:pick|take|grab|get|collect|lift|fetch|move|bring|carry)\s+{_FILLER}(\d+)',
]
_DST_RE = [
    rf'\bdest(?:ination)?\s+{_FILLER}(\d+)',
    rf'\b(?:drop|deliver|place|put|leave|unload)\s+(?:(?:it|off|that)\s+)*(?:(?:at|to|on|in|into|onto)\s+)?{_FILLER}(\d+)',
    rf'\b(?:to|towards|into|onto)\s+{_FILLER}(\d+)',
]


_FILLER_WORDS = {"the", "a", "an", "id", "idea", "marker", "markers", "aruco",
                 "arco", "number", "no", "station", "rack", "location",
                 "position", "point", "parcel", "item", "box", "crate", "pallet"}


def _number_follows(toks, j) -> bool:
    """True if a number (possibly after filler words) comes next: then the
    current homophone is a real preposition ("drop to marker 8")."""
    while j < len(toks) and toks[j] in _FILLER_WORDS:
        j += 1
    return j < len(toks) and (toks[j].isdigit() or toks[j] in _UNITS or toks[j] in _TENS)


def _normalise_voice(text: str) -> str:
    t = text.lower().replace("#", " number ").replace("-", " ")
    t = re.sub(r"[^\w\s]", " ", t)
    toks = t.split()
    out = []
    i = 0
    while i < len(toks):
        w = toks[i]
        prev = out[-1] if out else ""
        if w in _TENS:
            val = _TENS[w]
            if i + 1 < len(toks) and _UNITS.get(toks[i + 1], 10) < 10:
                val += _UNITS[toks[i + 1]]
                i += 1
            out.append(str(val))
        elif w in _UNITS:
            out.append(str(_UNITS[w]))
        elif w in _HOMOPHONES and prev in _SLOT_KW and not _number_follows(toks, i + 1):
            out.append(str(_HOMOPHONES[w]))
        else:
            out.append(w)
        i += 1
    return " ".join(out)


def _extract_ids(text: str):
    t = _normalise_voice(text)
    src = next((int(m.group(1)) for p in _SRC_RE if (m := re.search(p, t))), None)
    dst = next((int(m.group(1)) for p in _DST_RE if (m := re.search(p, t))), None)
    nums = list(dict.fromkeys(int(n) for n in re.findall(r'\b\d+\b', t)))
    # Fallback: fill a missing slot with the other numbers in order of speech
    if src is None:
        src = next((n for n in nums if n != dst), None)
    if dst is None:
        dst = next((n for n in nums if n != src), None)
    return src, dst, t


def _resolve_voice(texts):
    """Try every recognition alternative; prefer one whose IDs are both registered."""
    reg = _load_registry()
    first = None
    for text in texts:
        if not text or not text.strip():
            continue
        src, dst, norm = _extract_ids(text)
        cand = dict(text=text, normalised=norm, source_id=src, dest_id=dst)
        if src is not None and dst is not None and src != dst \
                and str(src) in reg and str(dst) in reg:
            return cand, reg
        has_both = src is not None and dst is not None
        if first is None or (has_both and (first["source_id"] is None or first["dest_id"] is None)):
            first = cand
    return first, reg


@app.route("/api/voice/parse", methods=["POST"])
def api_voice_parse():
    data  = request.get_json() or {}
    texts = [str(data.get("text", ""))] + [str(a) for a in (data.get("alternatives") or [])]
    cand, reg = _resolve_voice(texts)
    if cand is None:
        return jsonify(success=False, error="Empty command")
    src_id, dst_id = cand["source_id"], cand["dest_id"]
    if src_id is None or dst_id is None:
        return jsonify(success=False,
                       error=f"Could not find source/destination IDs in “{cand['normalised']}” — "
                             f"try e.g. “pick from 3 and drop at 5”",
                       **cand)
    if src_id == dst_id:
        return jsonify(success=False,
                       error=f"Source and destination are both {src_id}", **cand)
    missing = [str(i) for i in (src_id, dst_id) if str(i) not in reg]
    if missing:
        known = ", ".join(sorted(reg, key=lambda k: int(k) if k.isdigit() else 1e9)) or "none"
        return jsonify(success=False,
                       error=f"Marker(s) {', '.join(missing)} not in registry "
                             f"(registered: {known}) — add them in the ArUco Registry section first",
                       **cand)
    return jsonify(
        success     = True,
        **cand,
        source_pose = _approach_pose(reg[str(src_id)]),
        dest_pose   = _approach_pose(reg[str(dst_id)]),
        trigger_cm  = VOICE_TRIGGER_CM,
    )


@app.route("/api/voice/mission", methods=["POST"])
def api_voice_mission():
    """Start a mission from already-parsed IDs (or parse a transcript if none given)."""
    data = request.get_json() or {}
    src_id, dst_id = data.get("source_id"), data.get("dest_id")
    if src_id is None or dst_id is None:
        src_id, dst_id, _ = _extract_ids(str(data.get("text", "")))
    if src_id is None or dst_id is None:
        return jsonify(success=False, error="Could not extract IDs from command"), 400
    src_id, dst_id = int(src_id), int(dst_id)
    reg     = _load_registry()
    missing = [str(i) for i in (src_id, dst_id) if str(i) not in reg]
    if missing:
        return jsonify(success=False,
                       error=f"Marker(s) {', '.join(missing)} not in registry"), 400
    src_pose = _approach_pose(reg[str(src_id)])
    dst_pose = _approach_pose(reg[str(dst_id)])
    try:
        mission.start(
            source_goal  = src_pose,
            source_id    = src_id,
            dest_goal    = dst_pose,
            dest_id      = dst_id,
            src_early_cm = VOICE_TRIGGER_CM,
            dst_early_cm = VOICE_TRIGGER_CM,
        )
    except RuntimeError as exc:
        return jsonify(success=False, error=str(exc)), 409
    return jsonify(success=True, source_id=src_id, dest_id=dst_id,
                   source_pose=src_pose, dest_pose=dst_pose,
                   **mission.status())


if __name__ == "__main__":
    try:
        start_process("rosbridge")
    except Exception as exc:
        print(f"Notice: rosbridge auto-start: {exc}")
    # A map_server left over from an earlier session may still serve an old
    # (e.g. pre-crop) map; make it serve the active one.
    push_active_map_to_ros()
    print("Forklift Robot Complete Control Center starting on port 8000...")
    app.run(host="0.0.0.0", port=8000, debug=False, threaded=True)