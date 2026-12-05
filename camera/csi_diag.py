#!/usr/bin/env python3
"""
CSI camera diagnostic for the Jetson (headless, works over SSH).

Tests each sensor independently in two stages:
  1. Raw GStreamer (gst-launch-1.0 -> fakesink): is Argus delivering frames at all?
  2. OpenCV capture with the exact pipeline the dashboard uses: frame count, FPS,
     brightness, and a saved snapshot (camera/diag/sensor_<id>.jpg).

Each test runs in its own subprocess with a hard timeout, so a hung camera
can't freeze the script.

Usage:
    python3 camera/csi_diag.py              # test sensor 0 and 1
    python3 camera/csi_diag.py 0            # test only sensor 0
    python3 camera/csi_diag.py 1 --frames 120

Stop the dashboard (python3 dashboard/app.py) first - only one process can use a sensor.
"""

import argparse
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
SNAP_DIR = HERE / "diag"

CAPS_NVMM = "video/x-raw(memory:NVMM),width=1280,height=720,framerate=30/1"


def dashboard_pipeline(sensor_id: int) -> str:
    # Must match CSICameraManager._csi_pipeline in dashboard/app.py
    return (
        f"nvarguscamerasrc sensor-id={sensor_id} ! "
        f"{CAPS_NVMM} ! "
        "nvvidconv ! "
        "video/x-raw,format=BGRx ! "
        "videoconvert ! "
        "video/x-raw,format=BGR ! "
        "appsink drop=true max-buffers=1 sync=false"
    )


# Known failure signatures -> human hint
ERROR_HINTS = [
    (r"waitCsiFrameStart|Timeout!!", "No data on CSI lanes: reseat/replace ribbon cable or camera module (power off first)."),
    (r"NvBufSurfaceFromFd Failed", "Argus produced no valid buffer (usually follows a CSI timeout - check cable)."),
    (r"No cameras available|Invalid camera device specified", "Sensor not detected at this ID: wrong port or not connected."),
    (r"Failed to create CaptureSession|Device or resource busy", "Sensor busy: another process (dashboard? camera_test.py?) is using it."),
    (r"Connecting to nvargus-daemon failed|Failed socket read", "nvargus-daemon not running: sudo systemctl restart nvargus-daemon"),
]


def hints_for(text: str):
    return [hint for pat, hint in ERROR_HINTS if re.search(pat, text)]


# ---------------------------------------------------------------- preflight

def preflight():
    print("=== Preflight ===")
    try:
        state = subprocess.run(
            ["systemctl", "is-active", "nvargus-daemon"],
            capture_output=True, text=True, timeout=5,
        ).stdout.strip()
    except Exception as exc:
        state = f"unknown ({exc})"
    print(f"nvargus-daemon: {state}")
    if state != "active":
        print("  -> run: sudo systemctl restart nvargus-daemon")

    try:
        users = subprocess.run(
            ["pgrep", "-af", r"dashboard/app.py|camera_test.py|nvarguscamerasrc|stereo_view.py|depth_test.py"],
            capture_output=True, text=True, timeout=5,
        ).stdout.strip().splitlines()
    except Exception:
        users = []
    users = [u for u in users if str(os.getpid()) not in u.split()[0] and "csi_diag.py" not in u]
    if users:
        print("WARNING: other processes may be holding the camera:")
        for u in users:
            print(f"  {u}")
        print("  -> stop them first, or results will show 'busy'.")
    else:
        print("No other camera users found.")

    devs = sorted(str(p) for p in Path("/dev").glob("video*"))
    print(f"/dev/video*: {', '.join(devs) if devs else 'none'}")
    print()


# ---------------------------------------------------------------- stage 1: gst-launch

def test_gst(sensor_id: int, frames: int, timeout: float):
    cmd = [
        "gst-launch-1.0", "-q",
        "nvarguscamerasrc", f"sensor-id={sensor_id}", f"num-buffers={frames}", "!",
        CAPS_NVMM, "!", "nvvidconv", "!", "video/x-raw,format=BGRx", "!", "fakesink",
    ]
    t0 = time.time()
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        out = proc.stdout + proc.stderr
        elapsed = time.time() - t0
        ok = proc.returncode == 0 and "Error generated" not in out and "ERROR" not in out
        return {"ok": ok, "elapsed": elapsed, "output": out, "timed_out": False}
    except FileNotFoundError:
        return {"ok": False, "elapsed": 0, "output": "gst-launch-1.0 not found", "timed_out": False}
    except subprocess.TimeoutExpired as exc:
        out = (exc.stdout or b"").decode(errors="replace") + (exc.stderr or b"").decode(errors="replace")
        return {"ok": False, "elapsed": timeout, "output": out, "timed_out": True}


# ---------------------------------------------------------------- stage 2: OpenCV (worker subprocess)

def opencv_worker(sensor_id: int, frames: int):
    """Runs inside a child process; prints one JSON line with results."""
    result = {"opened": False, "frames": 0, "fps": 0.0, "first_frame_s": None,
              "shape": None, "brightness": None, "snapshot": None, "error": None}
    try:
        import cv2
    except ImportError:
        result["error"] = "OpenCV (cv2) not installed"
        print(json.dumps(result))
        return

    if not re.search(r"GStreamer:\s+YES", cv2.getBuildInformation()):
        result["error"] = "This OpenCV build has no GStreamer support (pip opencv-python?). Use the system python3-opencv."
        print(json.dumps(result))
        return

    t0 = time.time()
    cap = cv2.VideoCapture(dashboard_pipeline(sensor_id), cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        result["error"] = "cv2.VideoCapture could not open the GStreamer pipeline"
        print(json.dumps(result))
        return
    result["opened"] = True

    last = None
    start = None
    for _ in range(frames):
        ret, frame = cap.read()
        if not ret or frame is None:
            break
        if start is None:
            start = time.time()
            result["first_frame_s"] = round(start - t0, 2)
        last = frame
        result["frames"] += 1
    cap.release()

    if result["frames"] > 1 and start is not None:
        result["fps"] = round((result["frames"] - 1) / max(1e-6, time.time() - start), 1)
    if last is not None:
        result["shape"] = f"{last.shape[1]}x{last.shape[0]}"
        result["brightness"] = round(float(last.mean()), 1)
        SNAP_DIR.mkdir(parents=True, exist_ok=True)
        snap = SNAP_DIR / f"sensor_{sensor_id}.jpg"
        cv2.imwrite(str(snap), last)
        result["snapshot"] = str(snap)
    elif result["error"] is None:
        result["error"] = "Pipeline opened but no frames were read"
    print(json.dumps(result))


def test_opencv(sensor_id: int, frames: int, timeout: float):
    cmd = [sys.executable, str(Path(__file__).resolve()), "--worker", str(sensor_id), "--frames", str(frames)]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return {"opened": None, "frames": 0, "error": f"Timed out after {timeout:.0f}s (capture hung - no frames from Argus)"}
    for line in reversed(proc.stdout.strip().splitlines()):
        try:
            return json.loads(line)
        except json.JSONDecodeError:
            continue
    return {"opened": None, "frames": 0, "error": f"Worker crashed (exit {proc.returncode}): {proc.stderr.strip()[-300:]}"}


# ---------------------------------------------------------------- main

def run_sensor(sensor_id: int, frames: int, timeout: float, skip_opencv: bool):
    print(f"=== Sensor {sensor_id} ===")

    print(f"[1/2] GStreamer raw capture ({frames} frames)...", flush=True)
    gst = test_gst(sensor_id, frames, timeout)
    if gst["ok"]:
        print(f"  PASS  ({gst['elapsed']:.1f}s)")
    else:
        why = "timed out" if gst["timed_out"] else "failed"
        print(f"  FAIL  ({why})")
        errs = [l for l in gst["output"].splitlines() if re.search(r"error|fail|timeout|not found", l, re.I)]
        for l in errs[:6]:
            print(f"    {l.strip()}")
        for h in hints_for(gst["output"]):
            print(f"  -> {h}")
    time.sleep(1.0)  # let Argus release the sensor

    cv = None
    if not skip_opencv:
        print(f"[2/2] OpenCV capture, dashboard pipeline ({frames} frames)...", flush=True)
        cv = test_opencv(sensor_id, frames, timeout + 5)
        if cv.get("frames", 0) > 0:
            print(f"  PASS  {cv['frames']} frames | {cv['fps']} FPS | {cv['shape']} | "
                  f"first frame after {cv['first_frame_s']}s | brightness {cv['brightness']}/255")
            if cv["brightness"] is not None and cv["brightness"] < 8:
                print("  -> Image is almost black: lens cap on, or very dark scene.")
            print(f"  snapshot: {cv['snapshot']}")
        else:
            print(f"  FAIL  {cv.get('error')}")
        time.sleep(1.0)
    print()
    return gst["ok"], (cv or {}).get("frames", 0) > 0 if cv is not None else None


def main():
    ap = argparse.ArgumentParser(description="Jetson CSI camera diagnostic")
    ap.add_argument("sensors", nargs="*", type=int, default=[0, 1], help="sensor IDs to test (default: 0 1)")
    ap.add_argument("--frames", type=int, default=60, help="frames to capture per test (default 60)")
    ap.add_argument("--timeout", type=float, default=20, help="seconds before a test is declared hung (default 20)")
    ap.add_argument("--gst-only", action="store_true", help="skip the OpenCV stage")
    ap.add_argument("--worker", type=int, help=argparse.SUPPRESS)
    args = ap.parse_args()

    if args.worker is not None:
        opencv_worker(args.worker, args.frames)
        return

    preflight()
    summary = {}
    for s in args.sensors:
        summary[s] = run_sensor(s, args.frames, args.timeout, args.gst_only)

    print("=== Summary ===")
    for s, (gst_ok, cv_ok) in summary.items():
        cv_txt = "skipped" if cv_ok is None else ("PASS" if cv_ok else "FAIL")
        print(f"Sensor {s}: GStreamer {'PASS' if gst_ok else 'FAIL'} | OpenCV {cv_txt}")

    results = [g for g, _ in summary.values()]
    if len(summary) > 1 and any(results) and not all(results):
        print("\nOne sensor works and the other doesn't -> swap cables/modules between ports "
              "(power off first) to see if the fault follows the cable, the module, or the port.")
    elif not any(results):
        print("\nNo sensor delivered frames. Check: sudo journalctl -u nvargus-daemon -b | tail -40")
        print("and: sudo dmesg | grep -iE 'imx219|nvcsi|vi5|capture'")

    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
