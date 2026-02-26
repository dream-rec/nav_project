#!/usr/bin/env python3
"""
Fix rotated map for Nav2 costmap (Nav2 static layer does NOT support non-zero map yaw).

If the map yaml origin yaw is ~pi, this tool will:
- Rotate the PGM image by 180 degrees
- Update origin to yaw=0 and shift origin by map width/height
- Write a new yaml + image (suffix _yaw0)

Usage:
  python3 fix_map_yaw.py /path/to/map.yaml
"""
import math
import os
import sys
from pathlib import Path

import yaml
from PIL import Image


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: python3 fix_map_yaw.py /path/to/map.yaml")
        return 1

    yaml_path = Path(sys.argv[1]).expanduser().resolve()
    if not yaml_path.exists():
        print(f"YAML not found: {yaml_path}")
        return 1

    with yaml_path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    origin = data.get("origin", [0.0, 0.0, 0.0])
    if len(origin) < 3:
        origin = [origin[0], origin[1], 0.0]

    ox, oy, oyaw = float(origin[0]), float(origin[1]), float(origin[2])
    res = float(data.get("resolution", 0.05))

    # Only handle yaw close to pi (180 deg)
    if not (abs(abs(oyaw) - math.pi) < 0.01):
        print("This tool only handles yaw ≈ pi (180°). Current yaw:", oyaw)
        return 2

    image_rel = data.get("image", "")
    if not image_rel:
        print("YAML has no image field")
        return 3

    image_path = (yaml_path.parent / image_rel).resolve()
    if not image_path.exists():
        print(f"Image not found: {image_path}")
        return 4

    img = Image.open(image_path)
    width, height = img.size

    # Rotate 180° (no size change)
    img_rot = img.rotate(180, expand=False)

    # New origin (remove yaw by shifting to opposite corner)
    map_width_m = width * res
    map_height_m = height * res
    new_origin = [ox - map_width_m, oy - map_height_m, 0.0]

    # Output paths
    new_image_path = image_path.with_name(image_path.stem + "_yaw0" + image_path.suffix)
    new_yaml_path = yaml_path.with_name(yaml_path.stem + "_yaw0" + yaml_path.suffix)

    img_rot.save(new_image_path)

    data["image"] = new_image_path.name
    data["origin"] = [round(new_origin[0], 3), round(new_origin[1], 3), 0.0]

    with new_yaml_path.open("w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, sort_keys=False)

    print("Done.")
    print("New image:", new_image_path)
    print("New yaml:", new_yaml_path)
    print("New origin:", data["origin"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
