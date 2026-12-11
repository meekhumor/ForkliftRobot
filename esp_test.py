#!/usr/bin/env python3
"""
ESP32 connectivity test — run on the Jetson to rule out hardware issues.

Usage:
    python3 esp_test.py                      # uses default IP 10.59.210.232
    python3 esp_test.py 192.168.x.x          # custom IP
    python3 esp_test.py --continuous         # keep pinging every 2s until Ctrl+C

What it checks:
  1. ICMP ping (is the IP reachable at network level?)
  2. HTTP /status (is the ESP web server responding?)
  3. HTTP /cmd?a=PING (does the ESP handle commands?)
  4. 20-ping burst (measures RTT min/avg/max/loss)
  5. Motor safety check: sends drive(0,0) — confirms no accidental movement
"""

import sys
import os
import time
import json
import subprocess
import urllib.request
import urllib.error

ESP_IP   = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else "10.59.210.232"
ESP_PORT = 80
CONTINUOUS = "--continuous" in sys.argv
TIMEOUT  = 1.5   # seconds per HTTP request

BASE_URL = f"http://{ESP_IP}:{ESP_PORT}"


def color(code, text):
    return f"\033[{code}m{text}\033[0m"

OK   = color("32;1", "OK")
FAIL = color("31;1", "FAIL")
WARN = color("33;1", "WARN")


# ── 1. ICMP ping ──────────────────────────────────────────────────────────────
def icmp_ping(count=4):
    print(f"\n{'─'*55}")
    print(f"[1] ICMP ping  →  {ESP_IP}  ({count} packets)")
    print(f"{'─'*55}")
    try:
        result = subprocess.run(
            ["ping", "-c", str(count), "-W", "1", ESP_IP],
            capture_output=True, text=True, timeout=count + 3
        )
        lines = result.stdout.strip().splitlines()
        for line in lines[-3:]:
            print("   ", line)
        if result.returncode == 0:
            print(f"   ICMP: {OK}")
            return True
        else:
            print(f"   ICMP: {FAIL} — host unreachable at network level")
            print("   → Check: hotspot on? ESP powered? correct IP?")
            return False
    except Exception as e:
        print(f"   ICMP: {FAIL} — {e}")
        return False


# ── 2. HTTP /status ───────────────────────────────────────────────────────────
def http_status():
    print(f"\n{'─'*55}")
    print(f"[2] HTTP /status")
    print(f"{'─'*55}")
    t0 = time.time()
    try:
        req = urllib.request.Request(
            f"{BASE_URL}/status",
            headers={"User-Agent": "ESP32-Test/1.0"}
        )
        with urllib.request.urlopen(req, timeout=TIMEOUT) as resp:
            rtt = int((time.time() - t0) * 1000)
            body = resp.read().decode("utf-8", errors="ignore")
            data = json.loads(body)
            print(f"   RTT      : {rtt} ms")
            print(f"   status   : {data.get('status', '?')}")
            print(f"   ip       : {data.get('ip', '?')}")
            print(f"   rssi     : {data.get('rssi', '?')} dBm", end="")
            rssi = data.get("rssi", 0)
            if rssi >= -60:
                print(f"  ← {OK} strong")
            elif rssi >= -75:
                print(f"  ← {WARN} fair")
            else:
                print(f"  ← {WARN} weak (may cause timeouts)")
            print(f"   uptime   : {data.get('uptime_ms', 0) // 1000} s")
            print(f"   HTTP /status: {OK}")
            return True, data
    except urllib.error.URLError as e:
        rtt = int((time.time() - t0) * 1000)
        print(f"   RTT: {rtt} ms  →  {FAIL}  {e.reason}")
        if "timed out" in str(e):
            print("   → ESP is on the network but web server not responding")
            print("     (possible: ESP crashed, still booting, or wrong port)")
        elif "No route" in str(e) or "113" in str(e):
            print("   → No route to host — ESP left the network or IP changed")
        return False, {}
    except Exception as e:
        print(f"   {FAIL} — {e}")
        return False, {}


# ── 3. HTTP /cmd?a=PING ───────────────────────────────────────────────────────
def http_ping_cmd():
    print(f"\n{'─'*55}")
    print(f"[3] HTTP /cmd?a=PING  (command handler test, no motor movement)")
    print(f"{'─'*55}")
    t0 = time.time()
    try:
        req = urllib.request.Request(
            f"{BASE_URL}/cmd?a=PING&s=0",
            headers={"User-Agent": "ESP32-Test/1.0"}
        )
        with urllib.request.urlopen(req, timeout=TIMEOUT) as resp:
            rtt = int((time.time() - t0) * 1000)
            body = resp.read().decode("utf-8", errors="ignore").strip()
            print(f"   RTT      : {rtt} ms")
            print(f"   response : {body!r}")
            print(f"   CMD PING : {OK if body == 'OK' else WARN}")
            return True
    except Exception as e:
        rtt = int((time.time() - t0) * 1000)
        print(f"   {FAIL} ({rtt} ms) — {e}")
        return False


# ── 4. 20-ping burst ──────────────────────────────────────────────────────────
def rtt_burst(n=20):
    print(f"\n{'─'*55}")
    print(f"[4] RTT burst — {n} requests to /status")
    print(f"{'─'*55}")
    rtts, fails = [], 0
    for i in range(n):
        t0 = time.time()
        try:
            req = urllib.request.Request(
                f"{BASE_URL}/status",
                headers={"User-Agent": "ESP32-Test/1.0"}
            )
            with urllib.request.urlopen(req, timeout=TIMEOUT):
                rtt = int((time.time() - t0) * 1000)
                rtts.append(rtt)
                bar = "█" * min(40, rtt // 20)
                print(f"   #{i+1:>2} {rtt:>5} ms  {bar}")
        except Exception as e:
            rtt = int((time.time() - t0) * 1000)
            fails += 1
            print(f"   #{i+1:>2} {rtt:>5} ms  {color('31', 'FAIL')}  {e}")
        time.sleep(0.1)

    print()
    if rtts:
        print(f"   min={min(rtts)} ms  avg={sum(rtts)//len(rtts)} ms  max={max(rtts)} ms")
    loss_pct = fails / n * 100
    color_loss = "32" if loss_pct == 0 else ("33" if loss_pct < 20 else "31")
    print(f"   packet loss: {color(color_loss, f'{loss_pct:.0f}%')}  ({fails}/{n} failed)")
    if loss_pct > 20:
        print(f"   {WARN} high loss — WiFi signal weak or hotspot dropping idle packets")
    elif loss_pct > 0:
        print(f"   {WARN} some loss — transient jitter (normal on mobile hotspot)")
    else:
        print(f"   {OK} no loss")
    return fails, rtts


# ── 5. Safe drive(0,0) confirm ────────────────────────────────────────────────
def safe_stop_test():
    print(f"\n{'─'*55}")
    print(f"[5] Drive stop command — /drive?l=0&r=0 (no motor movement)")
    print(f"{'─'*55}")
    t0 = time.time()
    try:
        req = urllib.request.Request(
            f"{BASE_URL}/drive?l=0&r=0",
            headers={"User-Agent": "ESP32-Test/1.0"}
        )
        with urllib.request.urlopen(req, timeout=TIMEOUT) as resp:
            rtt = int((time.time() - t0) * 1000)
            body = resp.read().decode("utf-8", errors="ignore").strip()
            print(f"   RTT: {rtt} ms  response: {body!r}  →  {OK if body == 'OK' else WARN}")
            return True
    except Exception as e:
        rtt = int((time.time() - t0) * 1000)
        print(f"   {FAIL} ({rtt} ms) — {e}")
        return False


# ── Continuous mode ───────────────────────────────────────────────────────────
def continuous_ping():
    print(f"\nContinuous ping to {BASE_URL}/status  (Ctrl+C to stop)\n")
    seq = 0
    while True:
        seq += 1
        t0 = time.time()
        ts = time.strftime("%H:%M:%S")
        try:
            req = urllib.request.Request(
                f"{BASE_URL}/status",
                headers={"User-Agent": "ESP32-Test/1.0"}
            )
            with urllib.request.urlopen(req, timeout=TIMEOUT) as resp:
                rtt = int((time.time() - t0) * 1000)
                data = json.loads(resp.read().decode("utf-8", errors="ignore"))
                rssi = data.get("rssi", "?")
                print(f"[{ts}] #{seq:>4}  {rtt:>5} ms  RSSI={rssi} dBm  {OK}")
        except Exception as e:
            rtt = int((time.time() - t0) * 1000)
            print(f"[{ts}] #{seq:>4}  {rtt:>5} ms  {FAIL}  {e}")
        time.sleep(2)


# ── Main ──────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    print(color("36;1", f"\n{'='*55}"))
    print(color("36;1", f"  ESP32 Connectivity Test"))
    print(color("36;1", f"  Target: {ESP_IP}:{ESP_PORT}"))
    print(color("36;1", f"{'='*55}"))

    if CONTINUOUS:
        try:
            continuous_ping()
        except KeyboardInterrupt:
            print("\nStopped.")
        sys.exit(0)

    icmp_ok  = icmp_ping()
    http_ok, telemetry = http_status()
    cmd_ok   = http_ping_cmd() if http_ok else False
    fails, rtts = rtt_burst(20) if http_ok else (20, [])
    stop_ok  = safe_stop_test() if http_ok else False

    # ── Summary ───────────────────────────────────────────────────────────────
    print(f"\n{'='*55}")
    print("  SUMMARY")
    print(f"{'='*55}")
    print(f"  ICMP ping      : {OK if icmp_ok  else FAIL}")
    print(f"  HTTP /status   : {OK if http_ok  else FAIL}")
    print(f"  CMD PING       : {OK if cmd_ok   else FAIL}")
    print(f"  Drive stop     : {OK if stop_ok  else FAIL}")
    if rtts:
        loss = fails / 20 * 100
        avg  = sum(rtts) // len(rtts)
        print(f"  RTT avg/loss   : {avg} ms / {loss:.0f}%  ", end="")
        print(OK if loss == 0 and avg < 300 else WARN)

    if not icmp_ok:
        print(f"\n  {FAIL} ICMP failed — hardware/network issue:")
        print("    • Is the ESP32 powered on?")
        print("    • Is the hotspot enabled?")
        print("    • Is the ESP32 connected to THIS hotspot?")
        print(f"    • Is the IP correct? (current: {ESP_IP})")
        print("    • Check ESP32 serial monitor for its actual IP")
    elif not http_ok:
        print(f"\n  {WARN} ICMP ok but HTTP failed:")
        print("    • ESP32 is on the network but web server not responding")
        print("    • May still be booting (wait 10s and retry)")
        print("    • Or firmware crashed — power cycle the ESP32")
    elif fails > 4:
        print(f"\n  {WARN} High packet loss ({fails}/20):")
        print("    • WiFi signal weak — move ESP closer to phone")
        print("    • Phone hotspot power saving — keep screen on")
        print("    • Other WiFi interference on 2.4 GHz")
    else:
        print(f"\n  {OK} ESP32 looks healthy")

    print()
