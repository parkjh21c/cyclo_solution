#!/usr/bin/env python3
"""Offline head-depth cup presence check from a bag (read-only, publishes nothing).

ROI = the cup silhouette at the first valid wrist_left_init position, projected into head depth.
Per depth frame: fraction of ROI pixels that differ from the reference depth (cup moved?) and
that are nearer than the reference (occluded?). Wrist rim positions give the ground truth.
Usage (inside the demo container):
  python3 head_cup_roi_check.py /root/head_cup_shift --out /root/head_cup_roi
"""
import argparse
import csv
import os
import time

import cv2
import numpy as np
import rosbag2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer

DEPTH = "/zed/zed_node/depth/depth_registered"
INFO = "/zed/zed_node/rgb/camera_info"
WRIST = "/perception/wrist_cup"
CUP_HEIGHT = 0.135
CUP_RADIUS = 0.0425  # Rim outer radius.


def reader(path, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next():
        topic, data, stamp = r.read_next()
        yield topic, deserialize_message(data, get_message(types[topic])), stamp


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def depth_image(msg):
    if msg.encoding == "32FC1":
        row = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)
        return row[:, :msg.width].astype(np.float32)
    if msg.encoding == "16UC1":
        row = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)
        return row[:, :msg.width].astype(np.float32) / 1000.0
    raise ValueError("Unsupported depth encoding " + msg.encoding)


def cup_mask(center, transform, K, shape):
    # Cylinder surface points (rim z = body z + h/2) -> camera -> filled convex hull.
    a = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    zs = np.linspace(center[2] - CUP_HEIGHT / 2, center[2] + CUP_HEIGHT / 2, 12)
    pts = np.array([[center[0] + CUP_RADIUS * np.cos(t), center[1] + CUP_RADIUS * np.sin(t), z]
                    for z in zs for t in a])
    R = quat_matrix(transform.transform.rotation)
    tr = transform.transform.translation
    cam = pts @ R.T + np.array([tr.x, tr.y, tr.z])
    if np.any(cam[:, 2] <= 0.05):
        raise ValueError("Cup is behind or too close to the head camera")
    uv = np.stack([K[0, 0] * cam[:, 0] / cam[:, 2] + K[0, 2],
                   K[1, 1] * cam[:, 1] / cam[:, 2] + K[1, 2]], 1)
    mask = np.zeros(shape, np.uint8)
    cv2.fillConvexPoly(mask, cv2.convexHull(uv.astype(np.int32)), 1)
    mask = cv2.erode(mask, np.ones((5, 5), np.uint8))  # Skip silhouette edge noise.
    return mask.astype(bool), uv


def colored(depth, near=0.4, far=1.6):
    d = np.nan_to_num(depth, nan=far, posinf=far, neginf=far)
    d = np.clip((d - near) / (far - near), 0, 1)
    return cv2.applyColorMap((255 * (1 - d)).astype(np.uint8), cv2.COLORMAP_JET)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("bag")
    p.add_argument("--out", default="/root/head_cup_roi")
    p.add_argument("--frame", default="base_link")
    p.add_argument("--ref_seconds", type=float, default=2.0, help="reference depth window")
    p.add_argument("--diff", type=float, default=0.015, help="m; changed pixel threshold")
    p.add_argument("--near", type=float, default=0.03, help="m; nearer = occluded threshold")
    p.add_argument("--snap_seconds", type=float, default=5.0, help="snapshot period; 0 = every frame")
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)

    # Pass 1: TF, camera info, wrist rim observations.
    tf = Buffer(cache_time=Duration(seconds=600))
    info, wrist = None, []
    for topic, msg, _ in reader(args.bag, ["/tf", "/tf_static", INFO, WRIST]):
        if topic in ("/tf", "/tf_static"):
            for t in msg.transforms:
                if topic == "/tf_static":
                    tf.set_transform_static(t, "bag")
                else:
                    tf.set_transform(t, "bag")
        elif topic == INFO and info is None:
            info = msg
        elif topic == WRIST and msg.source == "wrist_left_init" and msg.valid:
            b = msg.body_position
            wrist.append((stamp_s(msg.header), np.array([b.x, b.y, b.z])))
    if info is None or not wrist:
        raise SystemExit("Missing camera_info or valid wrist_left_init observations")
    K = np.array(info.k).reshape(3, 3)
    wt = np.array([w[0] for w in wrist])
    ref_cup = wrist[0][1]
    print(f"wrist_left_init valid: {len(wrist)}, first cup {np.round(ref_cup, 4)} (base_link)")

    # Pass 2: depth frames against the reference ROI.
    rows, ref_stack, mask, ref, frame_id, t0 = [], [], None, None, None, None
    head_ref, head_rot, head_max = None, None, 0.0
    best, next_snap = {}, 0.0
    for _, msg, _ in reader(args.bag, [DEPTH]):
        t = stamp_s(msg.header)
        t0 = t if t0 is None else t0
        start = time.perf_counter()
        depth = depth_image(msg)
        if (msg.width, msg.height) != (info.width, info.height) and mask is None:
            K = K.copy()  # Depth resolution differs from camera_info: scale intrinsics.
            K[0, :] *= msg.width / info.width
            K[1, :] *= msg.height / info.height
        try:
            tr = tf.lookup_transform(msg.header.frame_id, args.frame, Time(nanoseconds=int(t * 1e9)))
        except Exception as error:  # TF gap at this stamp.
            print(f"t={t - t0:.2f} TF skip: {error}")
            continue
        pos = np.array([tr.transform.translation.x, tr.transform.translation.y,
                        tr.transform.translation.z])
        rot = quat_matrix(tr.transform.rotation)
        head_ref = pos if head_ref is None else head_ref
        head_rot = rot if head_rot is None else head_rot
        head_mm = float(np.linalg.norm(pos - head_ref)) * 1000
        cos = (np.trace(rot @ head_rot.T) - 1) / 2
        head_deg = float(np.degrees(np.arccos(np.clip(cos, -1, 1))))
        head_max = max(head_max, head_mm / 1000)
        if mask is None:
            mask, uv = cup_mask(ref_cup, tr, K, depth.shape)
            frame_id = msg.header.frame_id
            print(f"depth {msg.width}x{msg.height} {msg.encoding} frame {frame_id}, "
                  f"ROI {int(mask.sum())} px")
        if t - t0 <= args.ref_seconds:
            ref_stack.append(depth[mask])
            if t - t0 + 0.1 > args.ref_seconds or ref is None:
                ref = np.nanmedian(np.stack(ref_stack), axis=0)
            ref_full = depth.copy()
        roi = depth[mask]
        ok = np.isfinite(roi) & np.isfinite(ref)
        n = max(int(ok.sum()), 1)
        diff = roi[ok] - ref[ok]
        changed = float(np.mean(np.abs(diff) > args.diff)) if ok.any() else float("nan")
        nearer = float(np.sum(diff < -args.near)) / n
        ms = (time.perf_counter() - start) * 1000
        i = int(np.searchsorted(wt, t, side="right")) - 1
        shift = float(np.linalg.norm(wrist[i][1][:2] - ref_cup[:2])) * 1000 if i >= 0 else float("nan")
        age = t - wt[i] if i >= 0 else float("nan")
        rows.append([round(t - t0, 3), round(shift, 1), round(age, 2), round(changed, 4),
                     round(nearer, 4), round(float(ok.mean()), 3), round(ms, 2),
                     round(head_mm, 1), round(head_deg, 2)])
        if t - t0 >= next_snap:  # Periodic snapshot with the fixed ROI outline.
            snap = colored(depth)
            cv2.drawContours(snap, [cv2.convexHull(uv.astype(np.int32))], -1, (255, 255, 255), 2)
            cv2.putText(snap, f"t={t - t0:.0f}s head {head_deg:.1f}deg ch {changed:.2f} nr {nearer:.2f}",
                        (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
            cv2.imwrite(os.path.join(args.out, f"snap_{int(t - t0):03d}.png"), snap)
            next_snap += args.snap_seconds
        key = "home" if shift < 5 else "shifted"
        if np.isfinite(changed) and changed >= best.get(key, (-1,))[0]:
            best[key] = (changed, depth.copy(), t - t0)

    with open(os.path.join(args.out, "roi_frames.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "wrist_shift_mm", "wrist_age_s", "changed", "nearer", "valid", "ms",
                    "head_mm", "head_deg"])
        w.writerows(rows)
    a = np.array(rows, dtype=float)
    print(f"frames {len(a)}, head camera max translation {head_max * 1000:.1f} mm")
    print(f"metric time per frame (decode+compare): mean {np.nanmean(a[:, 6]):.2f} ms, "
          f"max {np.nanmax(a[:, 6]):.2f} ms")
    for name, sel in (("home  (<5 mm)", a[:, 1] < 5), ("shift (>=5 mm)", a[:, 1] >= 5)):
        if sel.any():
            c, nr, v = a[sel, 3], a[sel, 4], a[sel, 5]
            print(f"{name}: n {sel.sum()}, changed mean {np.nanmean(c):.3f} "
                  f"p95 {np.nanpercentile(c, 95):.3f} max {np.nanmax(c):.3f} / min {np.nanmin(c):.3f}, "
                  f"nearer max {np.nanmax(nr):.3f}, valid min {np.nanmin(v):.3f}")
    print("wrist shift levels (mm):", sorted({int(round(s)) for s in a[:, 1] if np.isfinite(s)}))

    contour = [cv2.convexHull(uv.astype(np.int32))]
    for name, image in [("ref", ref_full)] + [(k, v[1]) for k, v in best.items()]:
        img = colored(image)
        cv2.drawContours(img, contour, -1, (255, 255, 255), 2)
        cv2.imwrite(os.path.join(args.out, f"roi_{name}.png"), img)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
