#!/usr/bin/env python3
"""
Parses world_university.sdf into:
  1. floor_map.png + floor_map.yaml  (0.25 m static occupancy map, ROS convention)
  2. cctv_cameras.yaml               (all ceiling camera poses, FOV, and topics)
"""
import math
import os
import xml.etree.ElementTree as ET
import cv2
import numpy as np
import yaml

SDF_PATH = os.path.expanduser(
    "~/guide_robot_ws/src/stm_amr_world/worlds/world_university.sdf"
)
OUT_DIR = os.path.expanduser("~/guide_robot_ws/benchmarks")
RES = 0.25          # meters per pixel
PAD_M = 2.0         # border padding around building
SKIP_MODELS = {"floor", "ground_plane", "sun", "guide_bot"}


def parse_pose(elem):
    p = elem.find("pose") if elem is not None else None
    if p is None or not p.text:
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    vals = [float(v) for v in p.text.strip().split()]
    return vals + [0.0] * (6 - len(vals))


def compose_xy_yaw(p_parent, p_child):
    px, py, pz, pr, pp, pyaw = p_parent
    cx, cy, cz, cr, cp, cyaw = p_child
    c, s = math.cos(pyaw), math.sin(pyaw)
    wx = px + c * cx - s * cy
    wy = py + s * cx + c * cy
    wz = pz + cz
    return [wx, wy, wz, pr + cr, pp + cp, pyaw + cyaw]


def box_corners(cx, cy, sx, sy, yaw):
    hx, hy = sx * 0.5, sy * 0.5
    c, s = math.cos(yaw), math.sin(yaw)
    local = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    return [(cx + c * lx - s * ly, cy + s * lx + c * ly) for lx, ly in local]


def main():
    tree = ET.parse(SDF_PATH)
    root = tree.getroot()
    world = root.find("world")

    boxes = []     # (cx, cy, sx, sy, yaw)
    cameras = {}   # name -> {pose, topic, width, height, hfov}

    for model in world.findall("model"):
        m_name = model.attrib.get("name", "")
        if m_name.lower() in SKIP_MODELS or "person" in m_name.lower() or "actor" in m_name.lower():
            continue
        m_pose = parse_pose(model)

        for link in model.findall("link"):
            l_pose = compose_xy_yaw(m_pose, parse_pose(link))

            # 1. Extract robot-height collision obstacles (skip floor decals & ceiling beams)
            for col in link.findall("collision"):
                c_pose = compose_xy_yaw(l_pose, parse_pose(col))
                geom = col.find("geometry")
                if geom is None:
                    continue
                box = geom.find("box")
                cyl = geom.find("cylinder")
                if box is not None:
                    sx, sy, sz = [float(v) for v in box.find("size").text.split()]
                elif cyl is not None:
                    r = float(cyl.find("radius").text)
                    sz = float(cyl.find("length").text)
                    sx = sy = 2.0 * r
                else:
                    continue

                z_min = c_pose[2] - sz * 0.5
                z_max = c_pose[2] + sz * 0.5
                # Keep only obstacles intersecting robot height [0.05 m .. 1.20 m]
                if z_max > 0.05 and z_min < 1.20 and max(sx, sy) < 120.0:
                    boxes.append((c_pose[0], c_pose[1], sx, sy, c_pose[5]))

            # 2. Extract CCTV camera sensors
            for sensor in link.findall("sensor"):
                if sensor.attrib.get("type") != "camera":
                    continue
                s_pose = compose_xy_yaw(l_pose, parse_pose(sensor))
                topic_el = sensor.find("topic")
                cam_el = sensor.find("camera")
                img_el = cam_el.find("image") if cam_el is not None else None
                fov_el = cam_el.find("horizontal_fov") if cam_el is not None else None
                cam_key = m_name if m_name else sensor.attrib.get("name", "cctv")
                cameras[cam_key] = {
                    "pose": [round(v, 4) for v in s_pose],
                    "topic": topic_el.text.strip() if topic_el is not None else f"/{cam_key}/image",
                    "width": int(img_el.find("width").text) if img_el is not None else 640,
                    "height": int(img_el.find("height").text) if img_el is not None else 480,
                    "hfov": round(float(fov_el.text), 4) if fov_el is not None else 1.3963,
                }

    # Compute world bounds from all obstacle corners
    all_pts = [pt for b in boxes for pt in box_corners(*b)]
    xs = [p[0] for p in all_pts]
    ys = [p[1] for p in all_pts]
    origin_x = math.floor(min(xs) - PAD_M)
    origin_y = math.floor(min(ys) - PAD_M)
    max_x = math.ceil(max(xs) + PAD_M)
    max_y = math.ceil(max(ys) + PAD_M)

    nx = int(round((max_x - origin_x) / RES))
    ny = int(round((max_y - origin_y) / RES))

    # 255 = free (white), 0 = occupied (black); row 0 is max_y (top) for standard PNG view
    img = np.full((ny, nx), 255, dtype=np.uint8)
    for b in boxes:
        corners = box_corners(*b)
        poly = np.array([
            [int(round((x - origin_x) / RES)), ny - 1 - int(round((y - origin_y) / RES))]
            for x, y in corners
        ], dtype=np.int32)
        cv2.fillConvexPoly(img, poly, 0)

    map_png = os.path.join(OUT_DIR, "floor_map.png")
    map_yaml = os.path.join(OUT_DIR, "floor_map.yaml")
    cam_yaml = os.path.join(OUT_DIR, "cctv_cameras.yaml")

    cv2.imwrite(map_png, img)
    with open(map_yaml, "w") as f:
        yaml.safe_dump({
            "image": "floor_map.png",
            "resolution": RES,
            "origin": [float(origin_x), float(origin_y), 0.0],
            "width_cells": nx,
            "height_cells": ny,
            "robot_radius": 0.24,
            "soft_halo": 0.45,
        }, f, sort_keys=False)

    with open(cam_yaml, "w") as f:
        yaml.safe_dump({"cameras": cameras}, f, sort_keys=False)

    print(f"Saved {map_png} ({nx}x{ny} cells @ {RES}m, origin=({origin_x}, {origin_y}))")
    print(f"Parsed {len(boxes)} obstacle boxes and {len(cameras)} CCTV cameras -> {cam_yaml}")


if __name__ == "__main__":
    main()
