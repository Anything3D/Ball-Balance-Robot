#!/usr/bin/env python3
"""
Wireless Wi-Fi OTA Firmware Uploader for the ESP32-P4 Ball Balance Robot.
Uses 4 KB chunked HTTP streaming so the ESP32-C6 SDIO link never overflows.

Usage:
    python ota_flash.py [robot_ip_or_host] [path_to_bin]

Defaults:
    robot_ip_or_host = esp-web.local
    path_to_bin      = build/simple_video_server.bin
"""
import sys
import os
import json
import time
import http.client
import urllib.request


def main():
    host = sys.argv[1] if len(sys.argv) > 1 else "esp-web.local"
    bin_path = sys.argv[2] if len(sys.argv) > 2 else os.path.join("build", "simple_video_server.bin")

    if not os.path.isfile(bin_path):
        print(f"ERROR: Firmware binary not found: {bin_path}")
        sys.exit(1)

    host_clean = host.replace("http://", "").replace("https://", "").rstrip("/")
    base = f"http://{host_clean}"

    # 1. Check current running OTA partition
    try:
        before = json.loads(urllib.request.urlopen(f"{base}/api/ota", timeout=5).read().decode())
        print(f"Current running slot : {before.get('partition')} ({before.get('state')}) | Built {before.get('date')} {before.get('time')}")
    except Exception as e:
        print(f"WARNING: Could not query {base}/api/ota ({e}). Proceeding...")

    data = open(bin_path, "rb").read()
    total = len(data)
    print(f"Starting Wi-Fi OTA ({total:,} bytes) -> {base} ...")

    conn = http.client.HTTPConnection(host_clean, timeout=20)
    conn.request("POST", f"/api/ota/begin?size={total}")
    r = conn.getresponse()
    res = json.loads(r.read().decode())
    if r.status != 200 or not res.get("ok"):
        print("OTA begin failed:", res)
        sys.exit(1)

    chunk_size = int(res.get("chunk_size", 1024))
    target_slot = res.get("partition", "next")
    print(f"Target partition     : {target_slot} (chunk_size={chunk_size} B)")

    sent = 0
    last_pct = -1
    t0 = time.time()
    while sent < total:
        chunk = data[sent : sent + chunk_size]
        conn.request("POST", "/api/ota/chunk", body=chunk, headers={"Content-Type": "application/octet-stream"})
        r = conn.getresponse()
        body = r.read().decode()
        if r.status != 200:
            print(f"\nOTA chunk failed at {sent}/{total}: {r.status} {body}")
            sys.exit(1)
        sent += len(chunk)
        pct = (sent * 100) // total
        if pct >= last_pct + 10 or sent == total:
            last_pct = pct
            print(f"  Progress: {pct:3d}% ({sent:,} / {total:,} bytes)", flush=True)

    conn.request("POST", "/api/ota/end")
    r = conn.getresponse()
    end_res = json.loads(r.read().decode())
    conn.close()
    elapsed = time.time() - t0
    print(f"OTA upload complete in {elapsed:.1f}s:", end_res)
    if not end_res.get("ok"):
        sys.exit(1)

    # 3. Wait for reboot and confirm new partition booted healthy
    print("Waiting for robot to reboot into new partition...")
    time.sleep(3.5)
    for _ in range(30):
        try:
            after = json.loads(urllib.request.urlopen(f"{base}/api/ota", timeout=3).read().decode())
            print(f"Rebooted! Now running: {after.get('partition')} ({after.get('state')}) | Built {after.get('date')} {after.get('time')}")
            return
        except Exception:
            time.sleep(0.7)

    print("WARNING: Robot did not respond within timeout after reboot.")
    sys.exit(1)


if __name__ == "__main__":
    main()
