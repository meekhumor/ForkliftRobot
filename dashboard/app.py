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
from datetime import datetime
from pathlib import Path

import yaml
from PIL import Image
from flask import Flask, Response, jsonify, render_template, request

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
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

# ESP32 Motor Controller Configuration (communicates over phone hotspot)
esp32_config = {
    "ip": os.environ.get("ESP32_IP", "10.59.210.232"),
    "port": int(os.environ.get("ESP32_PORT", 80)),
    "online": False,
    "last_check": 0,
    "telemetry": {}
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

def send_esp32_cmd(action, speed=120, timeout=0.35):
    """Send manual movement / lift action to the ESP32."""
    url = f"http://{esp32_config['ip']}:{esp32_config['port']}/cmd?a={urllib.parse.quote(str(action))}&s={int(speed)}"
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "JetsonDashboard/1.0"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            esp32_config["online"] = True
            return True, resp.read().decode("utf-8", errors="ignore")
    except Exception as e:
        esp32_config["online"] = False
        return False, str(e)


def send_esp32_drive(left, right, timeout=0.35):
    """Send continuous left/right speed to the ESP32."""
    url = f"http://{esp32_config['ip']}:{esp32_config['port']}/drive?l={int(left)}&r={int(right)}"
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "JetsonDashboard/1.0"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            esp32_config["online"] = True
            return True, resp.read().decode("utf-8", errors="ignore")
    except Exception as e:
        esp32_config["online"] = False
        return False, str(e)


def poll_esp32_status(timeout=0.4):
    """Check ESP32 connection and retrieve telemetry."""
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
            esp32_config["telemetry"] = data
            return True
    except Exception:
        esp32_config["online"] = False
        return False


# ---------------- Web Routes ----------------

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


@app.route("/api/motor", methods=["GET", "POST"])
def api_motor():
    """Relay RC buttons / speed adjustments from the Jetson web UI to the ESP32."""
    action = request.args.get("a")
    speed = request.args.get("s", 120)
    left = request.args.get("l")
    right = request.args.get("r")

    if request.is_json:
        body = request.get_json()
        action = action or body.get("action") or body.get("a")
        speed = body.get("speed") or body.get("s") or speed
        left = left or body.get("left") or body.get("l")
        right = right or body.get("right") or body.get("r")

    if left is not None and right is not None:
        ok, msg = send_esp32_drive(left, right)
        return jsonify(success=ok, message=msg)

    if not action:
        return jsonify(success=False, error="Missing action 'a' or drive values 'l','r'"), 400

    ok, msg = send_esp32_cmd(action, speed)
    return jsonify(success=ok, message=msg)


@app.route("/api/estop", methods=["POST"])
def api_estop():
    """Emergency Stop: immediately halts all ESP32 motors and stops ROS movement."""
    # 1. Direct hardware stop on ESP32
    ok, msg = send_esp32_cmd("X")

    # 2. Publish zero cmd_vel in ROS
    stop_cmd = (
        f"source {ROS_SETUP} && "
        # timeout: --once waits forever for a subscriber if the ESP32 bridge isn't running
        "timeout 5 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0, y: 0, z: 0}, angular: {x: 0, y: 0, z: 0}}'"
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


@app.route("/api/maps/select", methods=["POST"])
def api_maps_select():
    data = request.get_json(silent=True) or {}
    name = data.get("name", "")
    try:
        active = set_active_map_name(name)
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
        # timeout: --once waits forever for a subscriber if the ESP32 bridge isn't running
        "timeout 5 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0, y: 0, z: 0}, angular: {x: 0, y: 0, z: 0}}'"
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
        cmd = f"source {ROS_SETUP} && timeout 10 ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped {yaml_arg}"
        subprocess.Popen(["bash", "-lc", cmd], start_new_session=True)
        return jsonify(success=True, message=f"Initial pose broadcast to X: {x:.2f}, Y: {y:.2f}")
    except Exception as exc:
        return jsonify(success=False, error=str(exc)), 500


# ---------------- CSI Camera MJPEG Streaming ----------------

class CSICameraManager:
    """Lazy-loading Jetson CSI camera capture, ArUco detector & MJPEG encoder."""

    MARKER_SIZE_CM = float(os.environ.get("ARUCO_MARKER_CM", 10.0))

    def __init__(self):
        self.lock = threading.Lock()
        self.frame_cond = threading.Condition(self.lock)
        self.sensor_id = int(os.environ.get("CSI_SENSOR_ID", 0))
        # Default "180" because camera is mounted upside down; supports "180", "hflip", "vflip", "none"
        self.flip_mode = os.environ.get("CSI_FLIP_MODE", "180")
        self.aruco_enabled = True
        self.cap = None
        self.running = False
        self.thread = None
        self.latest_jpeg = None
        self.frame_seq = 0
        self.last_frame_time = 0.0
        self.last_client_time = 0.0
        self.active_clients = 0
        self.fps = 0.0
        self.error = None
        self.detections = []
        self._last_logged_ids = None
        self._last_periodic_log = 0.0
        self.log_path = LOG_DIR / "camera.log"
        self.focal_px_640 = self._load_focal_length()
        self.aruco_dict, self.aruco_params, self.aruco_detector = self._init_aruco()

    def _log(self, level: str, msg: str):
        ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        line = f"[{ts}] [{level}] {msg}\n"
        try:
            with open(self.log_path, "a", encoding="utf-8") as f:
                f.write(line)
        except Exception:
            pass

    @staticmethod
    def _load_focal_length() -> float:
        calib_file = PROJECT / "camera" / "calibration" / "stereo_params.npz"
        if np is not None and calib_file.exists():
            try:
                data = np.load(calib_file)
                if "P1" in data:
                    # P1[0, 0] is calibrated at 1280px width; scale to 640px stream width
                    return float(data["P1"][0, 0]) * 0.5
            except Exception:
                pass
        return 550.0  # sensible default focal length in px at 640px width

    @staticmethod
    def _init_aruco():
        if cv2 is None or not hasattr(cv2, "aruco"):
            return None, None, None
        aruco = cv2.aruco
        try:
            if hasattr(aruco, "getPredefinedDictionary"):
                dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
                params = aruco.DetectorParameters()
                detector = aruco.ArucoDetector(dictionary, params) if hasattr(aruco, "ArucoDetector") else None
                return dictionary, params, detector
            dictionary = aruco.Dictionary_get(aruco.DICT_4X4_50)
            params = aruco.DetectorParameters_create()
            return dictionary, params, None
        except Exception:
            return None, None, None

    @staticmethod
    def _csi_pipeline(sensor_id: int) -> str:
        return (
            f"nvarguscamerasrc sensor-id={sensor_id} ! "
            "video/x-raw(memory:NVMM),width=1280,height=720,framerate=30/1 ! "
            "nvvidconv ! "
            "video/x-raw,format=BGRx ! "
            "videoconvert ! "
            "video/x-raw,format=BGR ! "
            "appsink drop=true max-buffers=1 sync=false"
        )

    def _open_capture(self, sensor_id: int):
        if cv2 is None:
            self.error = "OpenCV (cv2) is not installed in Python environment"
            self._log("ERROR", self.error)
            return None

        self._log("INFO", f"Opening CSI sensor {sensor_id} via GStreamer (nvarguscamerasrc, flip={self.flip_mode})...")
        # 1. Try Jetson GStreamer CSI pipeline (matches camera_test.py / aruco_test.py)
        cap = cv2.VideoCapture(self._csi_pipeline(sensor_id), cv2.CAP_GSTREAMER)
        if cap.isOpened():
            # nvarguscamerasrc can take 1-2s to initialize ISP and emit the first frame
            for _ in range(15):
                ret, test_frame = cap.read()
                if ret and test_frame is not None:
                    self.error = None
                    self._log("INFO", f"CSI sensor {sensor_id} opened successfully via GStreamer ({test_frame.shape[1]}x{test_frame.shape[0]}).")
                    return cap
                time.sleep(0.15)
            self._log("WARN", f"GStreamer opened sensor {sensor_id} but no frames arrived after warm-up.")
            cap.release()
        else:
            cap.release()
            # 2. Try V4L2 only if GStreamer itself failed to open (e.g., USB webcam)
            self._log("WARN", f"GStreamer failed to open sensor {sensor_id}, trying V4L2 fallback...")
            cap = cv2.VideoCapture(sensor_id)
            if cap.isOpened():
                ret, test_frame = cap.read()
                if ret and test_frame is not None:
                    self.error = None
                    self._log("INFO", f"Camera sensor {sensor_id} opened via V4L2 fallback.")
                    return cap
            cap.release()

        self.error = (
            f"No frames from CSI sensor {sensor_id}. "
            "Check CAM 0 vs CAM 1, ribbon cable, or run: sudo systemctl restart nvargus-daemon"
        )
        self._log("ERROR", self.error)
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
        was_running = self.running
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
        self._last_logged_ids = None
        self.frame_cond.notify_all()
        if was_running:
            self._log("INFO", f"Camera stream stopped (sensor {self.sensor_id}).")

    def stop(self):
        with self.lock:
            self._stop_locked()

    def set_flip_mode(self, mode: str):
        if mode in ("180", "hflip", "vflip", "none"):
            with self.lock:
                if self.flip_mode != mode:
                    self.flip_mode = mode
                    self._log("INFO", f"Camera orientation changed to '{mode}'.")

    def set_aruco_enabled(self, enabled: bool):
        with self.lock:
            self.aruco_enabled = bool(enabled)
            if not self.aruco_enabled:
                self.detections = []
            self._log("INFO", f"ArUco detection {'enabled' if self.aruco_enabled else 'disabled'}.")

    def _detect_aruco(self, frame):
        """Run ArUco DICT_4X4_50 detection and draw overlays on frame."""
        if self.aruco_dict is None:
            return []

        if self.aruco_detector is not None:
            corners, ids, _ = self.aruco_detector.detectMarkers(frame)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                frame, self.aruco_dict, parameters=self.aruco_params
            )

        detections = []
        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for marker_corners, marker_id_arr in zip(corners, ids):
                marker_id = int(marker_id_arr[0])
                pts = marker_corners[0]
                # Average side length in pixels for monocular distance estimate
                if np is not None:
                    d0 = float(np.linalg.norm(pts[0] - pts[1]))
                    d1 = float(np.linalg.norm(pts[1] - pts[2]))
                    d2 = float(np.linalg.norm(pts[2] - pts[3]))
                    d3 = float(np.linalg.norm(pts[3] - pts[0]))
                    px_size = max(1.0, (d0 + d1 + d2 + d3) / 4.0)
                else:
                    px_size = max(1.0, abs(float(pts[1][0] - pts[0][0])))

                distance_cm = round((self.MARKER_SIZE_CM * self.focal_px_640) / px_size, 1)
                cx = int(sum(float(p[0]) for p in pts) / 4.0)
                cy = int(min(float(p[1]) for p in pts)) - 10

                label = f"ID {marker_id} | {distance_cm:.1f} cm"
                cv2.putText(
                    frame,
                    label,
                    (max(5, cx - 50), max(22, cy)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (0, 255, 160),
                    2,
                )

                detections.append({
                    "id": marker_id,
                    "distance_cm": distance_cm,
                    "destination": f"Zone {marker_id}",
                    "status": "Detected",
                })
        return detections

    def _capture_loop(self):
        cap = self._open_capture(self.sensor_id)
        if cap is None:
            with self.lock:
                if self.thread is threading.current_thread():
                    self.running = False
                    self.frame_cond.notify_all()
            return

        with self.lock:
            if not self.running or self.thread is not threading.current_thread():
                cap.release()
                return
            self.cap = cap

        fps_count = 0
        fps_start = time.time()
        self._last_periodic_log = time.time()
        consecutive_failures = 0
        last_warn_log = 0.0

        while True:
            with self.lock:
                # Exit if stopped, or if a newer capture thread replaced this one
                if not self.running or self.thread is not threading.current_thread():
                    break
                # Auto-release camera if no browser has watched for > 5 seconds
                if self.active_clients <= 0 and (time.time() - self.last_client_time) > 5.0:
                    self._log("INFO", "No active viewers for 5s; releasing camera.")
                    self._stop_locked()
                    break
                flip_mode = self.flip_mode
                aruco_enabled = self.aruco_enabled

            ret, frame = cap.read()
            if not ret or frame is None:
                consecutive_failures += 1
                now = time.time()
                with self.lock:
                    self.error = f"Lost frames from CSI sensor {self.sensor_id}"
                if (now - last_warn_log) >= 2.0:
                    last_warn_log = now
                    self._log("WARN", f"Frame read failed on CSI sensor {self.sensor_id} (x{consecutive_failures}).")
                if consecutive_failures >= 20:
                    self._log("ERROR", f"Stopping CSI sensor {self.sensor_id} after 20 consecutive failed reads.")
                    with self.lock:
                        # Don't tear down a newer stream that replaced this thread
                        if self.thread is threading.current_thread():
                            self._stop_locked()
                    break
                time.sleep(0.05)
                continue
            consecutive_failures = 0

            # Apply orientation correction for upside-down / mirrored mount
            if flip_mode == "180":
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            elif flip_mode == "hflip":
                frame = cv2.flip(frame, 1)
            elif flip_mode == "vflip":
                frame = cv2.flip(frame, 0)

            # Resize if fallback V4L2 returned a larger frame
            h, w = frame.shape[:2]
            if w > 640:
                new_h = int(h * (640.0 / w))
                frame = cv2.resize(frame, (640, new_h), interpolation=cv2.INTER_AREA)

            detections = self._detect_aruco(frame) if aruco_enabled else []

            # Log ArUco detection changes
            detected_ids = tuple(sorted(d["id"] for d in detections))
            if detected_ids != self._last_logged_ids:
                self._last_logged_ids = detected_ids
                if detections:
                    summary = ", ".join(f"ID {d['id']} ({d['distance_cm']} cm)" for d in detections)
                    self._log("INFO", f"ArUco detected: {summary}")
                else:
                    self._log("INFO", "ArUco markers cleared from view.")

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
                    self.detections = detections
                    self.latest_jpeg = buf.tobytes()
                    self.frame_seq += 1
                    self.last_frame_time = now
                    self.error = None
                    self.frame_cond.notify_all()

                if (now - self._last_periodic_log) >= 5.0:
                    self._last_periodic_log = now
                    self._log(
                        "INFO",
                        f"Streaming CSI sensor {self.sensor_id} | {self.fps} FPS | flip={flip_mode} | markers={len(detections)}"
                    )

        try:
            cap.release()
        except Exception:
            pass

    def get_status(self):
        with self.lock:
            return {
                "available": cv2 is not None,
                "aruco_available": self.aruco_dict is not None,
                "aruco_enabled": self.aruco_enabled,
                "streaming": self.running and self.latest_jpeg is not None,
                "sensor_id": self.sensor_id,
                "flip_mode": self.flip_mode,
                "fps": self.fps,
                "clients": self.active_clients,
                "detections": list(self.detections),
                "error": self.error,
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
                    if csi_camera.frame_seq == last_seq or csi_camera.latest_jpeg is None:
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


if __name__ == "__main__":
    try:
        start_process("rosbridge")
    except Exception as exc:
        print(f"Notice: rosbridge auto-start: {exc}")
    print("Forklift Robot Complete Control Center starting on port 8000...")
    app.run(host="0.0.0.0", port=8000, debug=False, threaded=True)