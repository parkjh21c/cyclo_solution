#!/usr/bin/env python3
"""Offline check: does the live left wrist rim (wrist_left) see the cup at the approach pose?

Read-only bag analysis, publishes nothing. For every wrist_left message: left TCP pose from TF,
the latest saved wrist_left_init cup, and the rim offset. Visits = runs of messages with the TCP
near the saved cup. Usage (inside the demo container):
  python3 wrist_rim_at_approach.py /root/head_cup_handover --out /root/wrist_rim_approach
"""
import argparse
import collections
import csv
import os

import numpy as np
import rosbag2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer

WRIST = "/perception/wrist_cup"
CUP_HEIGHT = 0.135


def reader(path, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next():
        topic, data, _ = r.read_next()
        yield topic, deserialize_message(data, get_message(types[topic]))


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def tcp_at(tf, frame, tcp, t):
    tr = tf.lookup_transform(frame, tcp, Time(nanoseconds=int(t * 1e9)))
    p = tr.transform.translation
    return np.array([p.x, p.y, p.z])


def main():
    p = argparse.ArgumentParser()
    p.add_argument("bag")
    p.add_argument("--out", default="/root/wrist_rim_approach")
    p.add_argument("--frame", default="base_link")
    p.add_argument("--tcp", default="gripper_l_tcp")
    p.add_argument("--near_xy", type=float, default=0.08, help="m; TCP-to-saved-cup xy for a visit")
    p.add_argument("--near_z", type=float, default=0.15, help="m; TCP height above rim for a visit")
    p.add_argument("--still", type=float, default=0.003, help="m; TCP travel in 0.2 s = stationary")
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)

    tf = Buffer(cache_time=Duration(seconds=3600))
    live, init, t0 = [], [], None
    for topic, msg in reader(args.bag, ["/tf", "/tf_static", WRIST]):
        if topic == "/tf_static":
            for t in msg.transforms:
                tf.set_transform_static(t, "bag")
        elif topic == "/tf":
            for t in msg.transforms:
                tf.set_transform(t, "bag")
                t0 = stamp_s(t.header) if t0 is None else t0
        elif msg.source == "wrist_left_init" and msg.valid:
            b = msg.body_position
            init.append((stamp_s(msg.header), np.array([b.x, b.y, b.z + CUP_HEIGHT / 2])))
        elif msg.source == "wrist_left":
            live.append(msg)
    if not init or not live:
        raise SystemExit(f"Need wrist_left_init ({len(init)}) and wrist_left ({len(live)}) messages")
    it = np.array([i[0] for i in init])
    print(f"wrist_left messages {len(live)}, wrist_left_init valid {len(init)}")

    rows = []
    for msg in live:
        t = stamp_s(msg.header)
        k = int(np.searchsorted(it, t, side="right")) - 1
        if k < 0:
            continue
        saved = init[k][1]  # Rim center of the latest saved cup.
        try:
            tcp = tcp_at(tf, args.frame, args.tcp, t)
            moved = float(np.linalg.norm(tcp - tcp_at(tf, args.frame, args.tcp, t - 0.2)))
        except Exception:  # TF gap at this stamp.
            continue
        rim = msg.body_position
        rim = np.array([rim.x, rim.y, rim.z])
        rows.append({
            "t": round(t - t0, 3), "valid": int(msg.valid),
            "code": msg.detail.split(":")[0] if msg.detail else ("VALID" if msg.valid else ""),
            "detail": msg.detail,
            "tcp_xy_to_saved_mm": round(float(np.linalg.norm(tcp[:2] - saved[:2])) * 1000, 1),
            "tcp_above_rim_mm": round(float(tcp[2] - saved[2]) * 1000, 1),
            "tcp_moved_mm": round(moved * 1000, 1),
            "rim_xy_to_saved_mm": round(float(np.linalg.norm(rim[:2] - saved[:2])) * 1000, 1)
            if msg.valid else "",
            "rim_dz_mm": round(float(rim[2] - saved[2]) * 1000, 1) if msg.valid else "",
            "tcp_xy_to_rim_mm": round(float(np.linalg.norm(tcp[:2] - rim[:2])) * 1000, 1)
            if msg.valid else "",
            "error_mm": round(msg.position_error * 1000, 1) if msg.valid else "",
            "arc_deg": round(msg.confidence * 360, 0) if msg.valid else "",
            "saved_age_s": round(t - init[k][0], 1),
        })
    with open(os.path.join(args.out, "wrist_left.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    # Visits: consecutive messages with the TCP over the saved cup.
    near = [r["tcp_xy_to_saved_mm"] <= args.near_xy * 1000 and
            -20 <= r["tcp_above_rim_mm"] <= args.near_z * 1000 for r in rows]
    visits, cur = [], []
    for r, n in zip(rows, near):
        if n and cur and r["t"] - cur[-1]["t"] > 1.0:
            visits.append(cur)
            cur = []
        if n:
            cur.append(r)
        elif cur:
            visits.append(cur)
            cur = []
    if cur:
        visits.append(cur)
    print(f"visits (TCP xy <= {args.near_xy * 1000:.0f} mm and <= {args.near_z * 1000:.0f} mm "
          f"above saved rim): {len(visits)}")
    for v in visits:
        still = [r for r in v if r["tcp_moved_mm"] <= args.still * 1000]
        valid = [r for r in v if r["valid"]]
        vs = [r for r in still if r["valid"]]
        codes = collections.Counter(r["code"] for r in v)
        print(f"- {v[0]['t']:.1f}-{v[-1]['t']:.1f} s: msgs {len(v)}, stationary {len(still)}, "
              f"valid {len(valid)} (stationary {len(vs)})")
        print(f"  TCP above rim {min(r['tcp_above_rim_mm'] for r in v):.0f}.."
              f"{max(r['tcp_above_rim_mm'] for r in v):.0f} mm, TCP xy to saved "
              f"{min(r['tcp_xy_to_saved_mm'] for r in v):.0f}.."
              f"{max(r['tcp_xy_to_saved_mm'] for r in v):.0f} mm, saved age {v[0]['saved_age_s']} s")
        if still:
            first = still[0]["t"]
            ok = next((r["t"] for r in still if r["valid"]), None)
            print(f"  first stationary {first:.1f} s, first valid after it: "
                  f"{'none' if ok is None else f'{ok - first:.2f} s'}")
        if valid:
            d = np.array([r["rim_xy_to_saved_mm"] for r in valid], dtype=float)
            dz = np.array([r["rim_dz_mm"] for r in valid], dtype=float)
            print(f"  rim xy vs saved: median {np.median(d):.1f} max {d.max():.1f} mm, "
                  f"dz median {np.median(dz):.1f} mm")
        print("  codes:", dict(codes.most_common(6)))
    print("wrote", os.path.join(args.out, "wrist_left.csv"))


if __name__ == "__main__":
    main()
