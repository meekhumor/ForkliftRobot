#!/usr/bin/env python3
"""
Standalone test for autonomous ArUco pallet alignment (runs on the Jetson).

Opens the CSI camera directly, detects ArUco markers and drives the ESP32 using
the SAME detector + controller the dashboard uses:
  - dashboard/app.py          -> ArucoMarkerDetector (distance from calibration)
  - dashboard/pallet_align.py -> PalletAligner (rotate -> approach -> stop)

STOP THE DASHBOARD FIRST (only one process can use the camera).

Safety:
  - Start with --dry-run (prints commands, motors never move).
  - First real runs: wheels off the ground, low --max-speed.
  - Ctrl+C stops the motors. The ESP32 also stops by itself if commands stop
    arriving for 500 ms (e.g. this script crashes or Wi-Fi drops).

Examples:
  python3 camera/aruco_align_test.py --dry-run
  python3 camera/aruco_align_test.py --target-cm 20 --max-speed 100
  python3 camera/aruco_align_test.py --marker-id 3 --target-cm 15 --sensor 1
"""

import argparse
import csv
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "dashboard"))

import cv2  # noqa: E402

import app as dash  # noqa: E402  (ArucoMarkerDetector, ESP32 helpers, camera pipeline)
from pallet_align import AlignConfig, PalletAligner  # noqa: E402

SEND_INTERVAL_S = 0.1   # ESP32 watchdog is 500 ms; send at 10 Hz
STALE_FRAME_S = 0.5


def parse_args():
    ap = argparse.ArgumentParser(description="ArUco pallet alignment test")
    ap.add_argument("--sensor", type=int, default=int(os.environ.get("CSI_SENSOR_ID", 1)),
                    help="CSI sensor id (default 1; CAM 0 currently has a hardware fault)")
    ap.add_argument("--flip", default=os.environ.get("CSI_FLIP_MODE", "180"),
                    choices=["180", "hflip", "vflip", "none"], help="camera mount orientation (default 180)")
    ap.add_argument("--target-cm", type=float, default=20.0, help="stop distance from marker (default 20)")
    ap.add_argument("--dist-tol-cm", type=float, default=2.0)
    ap.add_argument("--bearing-tol-deg", type=float, default=3.0)
    ap.add_argument("--marker-id", type=int, default=None, help="only track this ID (default: nearest)")
    ap.add_argument("--max-speed", type=int, default=110, help="PWM cap 0-255 (default 110)")
    ap.add_argument("--min-speed", type=int, default=70, help="lowest PWM that moves the robot (default 70)")
    ap.add_argument("--turn-max", type=int, default=100)
    ap.add_argument("--turn-min", type=int, default=70)
    ap.add_argument("--timeout", type=float, default=60.0, help="overall time limit in seconds")
    ap.add_argument("--esp-ip", default=dash.esp32_config["ip"], help=f"ESP32 IP (default {dash.esp32_config['ip']})")
    ap.add_argument("--dry-run", action="store_true", help="never send motor commands")
    ap.add_argument("--no-countdown", action="store_true")
    ap.add_argument("--log", default=None, help="write per-tick CSV log to this file")
    return ap.parse_args()


def open_camera(sensor_id):
    pipeline = dash.CSICameraManager._csi_pipeline(sensor_id)
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        raise SystemExit(f"Could not open CSI sensor {sensor_id}. Is the dashboard still running?")
    for _ in range(20):  # Argus warm-up
        ok, frame = cap.read()
        if ok and frame is not None:
            return cap
        time.sleep(0.1)
    cap.release()
    raise SystemExit(f"Sensor {sensor_id} opened but gave no frames (run camera/csi_diag.py).")


def flip(frame, mode):
    if mode == "180":
        return cv2.rotate(frame, cv2.ROTATE_180)
    if mode == "hflip":
        return cv2.flip(frame, 1)
    if mode == "vflip":
        return cv2.flip(frame, 0)
    return frame


def stop_motors(dry_run):
    if dry_run:
        return
    for _ in range(3):
        dash.send_esp32_drive(0, 0)
        dash.send_esp32_cmd("S")
        time.sleep(0.05)


def main():
    args = parse_args()
    dash.esp32_config["ip"] = args.esp_ip

    config = AlignConfig(
        target_cm=args.target_cm, dist_tol_cm=args.dist_tol_cm, bearing_tol_deg=args.bearing_tol_deg,
        marker_id=args.marker_id, max_speed=args.max_speed, min_speed=args.min_speed,
        turn_max=args.turn_max, turn_min=args.turn_min, timeout_s=args.timeout,
    )
    config.validate()

    detector = dash.ArucoMarkerDetector()
    if not detector.available:
        raise SystemExit(f"ArUco unavailable: {detector.error}")
    print(f"ArUco {detector.DICT_NAME} | marker {detector.MARKER_SIZE_M * 100:.2f} cm | "
          f"calibrated sensors {detector.calibrated_sensors}")

    if not args.dry_run:
        ok, msg = dash.send_esp32_cmd("PING")
        if not ok:
            raise SystemExit(f"ESP32 at {args.esp_ip} not reachable: {msg}")
        print(f"ESP32 {args.esp_ip}: online")

    print(f"Opening CSI sensor {args.sensor} (flip={args.flip})...")
    cap = open_camera(args.sensor)

    mode = "DRY RUN - motors will NOT move" if args.dry_run else "LIVE - motors WILL move"
    print(f"\n{mode}. Target {args.target_cm} cm, max speed {args.max_speed}. Ctrl+C to stop.")
    if not args.dry_run and not args.no_countdown:
        for i in (3, 2, 1):
            print(f"  starting in {i}...", flush=True)
            time.sleep(1)

    log_file = open(args.log, "w", newline="") if args.log else None
    log = csv.writer(log_file) if log_file else None
    if log:
        log.writerow(["t", "state", "left", "right", "id", "forward_cm", "lateral_cm", "bearing_deg", "message"])

    aligner = PalletAligner(config)
    last_send = 0.0
    last_frame_time = time.time()
    detections = []
    last_frame = None
    result = None
    try:
        while not aligner.finished:
            ok, frame = cap.read()
            now = time.time()
            if ok and frame is not None:
                last_frame_time = now
                h, w = frame.shape[:2]
                if w > 640:
                    frame = cv2.resize(frame, (640, int(h * 640.0 / w)), interpolation=cv2.INTER_AREA)
                detections = detector.detect(frame, args.sensor, args.flip)
                last_frame = (frame, detections)
            elif now - last_frame_time > STALE_FRAME_S:
                detections = []  # camera stalled -> treat as no marker (controller stops)

            if now - last_send < SEND_INTERVAL_S:
                continue
            last_send = now

            result = aligner.update(detections, now)
            if not args.dry_run:
                sent, _ = dash.send_esp32_drive(result.left, result.right)
                if not sent:
                    print("  ! ESP32 did not acknowledge drive command")

            t = result.target or {}
            fwd = f"{t['forward_cm']:6.1f}cm" if t.get("forward_cm") is not None else "    --  "
            brg = f"{t['bearing_deg']:+6.1f}°" if t.get("bearing_deg") is not None else "   --  "
            print(f"[{result.elapsed_s:5.1f}s] {result.state:<11} L={result.left:+4d} R={result.right:+4d} "
                  f"fwd={fwd} bearing={brg} | {result.message}", flush=True)
            if log:
                log.writerow([result.elapsed_s, result.state, result.left, result.right, t.get("id"),
                              t.get("forward_cm"), t.get("lateral_cm"), t.get("bearing_deg"), result.message])
    except KeyboardInterrupt:
        result = aligner.stop("Ctrl+C")
        print("\nCtrl+C - stopping motors.")
    finally:
        stop_motors(args.dry_run)
        cap.release()
        if log_file:
            log_file.close()

    if last_frame is not None:
        frame, dets = last_frame
        frame = flip(frame, args.flip)
        if dets:
            detector.draw(frame, dets, args.flip)
        out = REPO / "camera" / "diag" / "align_final.jpg"
        out.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out), frame)
        print(f"Final frame: {out}")

    print(f"\nResult: {result.state if result else 'n/a'} - {result.message if result else ''}")
    sys.exit(0 if result and result.state == "DONE" else 1)


if __name__ == "__main__":
    main()
