#!/usr/bin/env python3
"""Quick CSI camera test — run on the Jetson to diagnose connection issues."""

import sys
import time

try:
    import cv2
except ImportError:
    sys.exit("ERROR: cv2 not installed")


def gst_pipeline(sensor_id):
    return (
        f"nvarguscamerasrc sensor-id={sensor_id} ! "
        "video/x-raw(memory:NVMM),width=1280,height=720,framerate=30/1 ! "
        "nvvidconv ! "
        "video/x-raw,width=640,height=360,format=BGRx ! "
        "videoconvert ! "
        "video/x-raw,format=BGR ! "
        "appsink max-buffers=1 drop=true sync=false"
    )


def test_sensor(sensor_id, timeout=8):
    print(f"\n--- Testing sensor {sensor_id} ---")

    # 1. GStreamer (nvarguscamerasrc)
    print(f"  [1] GStreamer pipeline...", end=" ", flush=True)
    cap = cv2.VideoCapture(gst_pipeline(sensor_id), cv2.CAP_GSTREAMER)
    if cap.isOpened():
        deadline = time.time() + timeout
        frame_count = 0
        while time.time() < deadline:
            ret, frame = cap.read()
            if ret and frame is not None:
                frame_count += 1
                if frame_count == 1:
                    print(f"OPEN  ({frame.shape[1]}x{frame.shape[0]})", flush=True)
                    print(f"  [1] Reading frames...", end=" ", flush=True)
            if frame_count >= 10:
                break
        cap.release()
        if frame_count >= 10:
            print(f"OK  ({frame_count} frames)", flush=True)
            return True
        elif frame_count > 0:
            print(f"PARTIAL  ({frame_count} frames only)", flush=True)
            return True
        else:
            print("OPENED but no frames", flush=True)
    else:
        cap.release()
        print("FAILED  (nvarguscamerasrc could not open — check nvargus-daemon or ribbon cable)", flush=True)

    # 2. V4L2 fallback
    print(f"  [2] V4L2 device /dev/video{sensor_id}...", end=" ", flush=True)
    cap = cv2.VideoCapture(sensor_id)
    if cap.isOpened():
        ret, frame = cap.read()
        cap.release()
        if ret and frame is not None:
            print(f"OK  ({frame.shape[1]}x{frame.shape[0]})", flush=True)
            return True
        print("OPENED but no frames", flush=True)
    else:
        cap.release()
        print("FAILED", flush=True)

    return False


def main():
    sensors = [int(a) for a in sys.argv[1:] if a.isdigit()] or [0, 1]

    print("=" * 50)
    print("CSI Camera Test")
    print(f"OpenCV: {cv2.__version__}")
    print(f"Testing sensors: {sensors}")
    print("=" * 50)

    results = {}
    for s in sensors:
        results[s] = test_sensor(s)

    print("\n=== Summary ===")
    for s, ok in results.items():
        status = "PASS" if ok else "FAIL"
        print(f"  Sensor {s}: {status}")

    if not any(results.values()):
        print("\nTroubleshooting:")
        print("  sudo systemctl restart nvargus-daemon")
        print("  ls /dev/video*  # check V4L2 devices")
        print("  dmesg | grep -i 'imx219\\|camera\\|csi' | tail -20")


if __name__ == "__main__":
    main()
