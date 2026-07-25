#!/usr/bin/env python3
# Minimal UDP listener for ESP32_Gripper_Sensor.
# Run on the host whose IP is set as UDP_DEST in the sketch.
# Usage: python3 udp_listener.py [port]

import json
import socket
import sys

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 5555

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("", PORT))
print(f"Listening on UDP :{PORT}")

while True:
    data, addr = sock.recvfrom(2048)
    try:
        pkt = json.loads(data.decode())
        t = pkt["t"]
        r, p, y = pkt["rpy"]
        a_g = pkt["a_g"]
        w_dps = pkt["w_dps"]
    except Exception as e:
        # covers bad UTF-8, bad JSON, and packets missing expected fields
        print("parse error:", e, data[:80])
        continue

    flags = []
    if pkt.get("coll"):  flags.append("COLL")
    if pkt.get("ff"):    flags.append("FF")
    if pkt.get("tilt"):  flags.append("TILT")
    if pkt.get("estop"): flags.append("ESTOP")
    tag = " ".join(flags) if flags else "ok"

    print(f"t={t:>8}  rpy=({r:+6.1f},{p:+6.1f},{y:+6.1f})  "
          f"|a|={a_g:.2f}g  w={w_dps:5.0f}dps  [{tag}]")
