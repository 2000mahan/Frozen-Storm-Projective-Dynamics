#!/usr/bin/env python3

import argparse
import colorsys
import math
import os

import numpy as np
from PIL import Image, ImageDraw


def load_obj(path, max_faces):
    vertices = []
    triangles = []
    groups = []
    current_group = 0

    with open(path, "r", encoding="utf-8") as source:
        for line in source:
            fields = line.split()
            if not fields:
                continue
            if fields[0] == "v" and len(fields) >= 4:
                vertices.append((float(fields[1]), float(fields[2]), float(fields[3])))
            elif fields[0] == "usemtl" and len(fields) >= 2:
                try:
                    current_group = int(fields[1].split("_")[-1])
                except ValueError:
                    current_group += 1
            elif fields[0] == "f" and len(fields) >= 4:
                indices = []
                for field in fields[1:]:
                    indices.append(int(field.split("/")[0]) - 1)
                for index in range(1, len(indices) - 1):
                    triangles.append((indices[0], indices[index], indices[index + 1]))
                    groups.append(current_group)

    vertices = np.asarray(vertices, dtype=np.float64)
    triangles = np.asarray(triangles, dtype=np.int64)
    groups = np.asarray(groups, dtype=np.int64)
    if len(triangles) > max_faces:
        selected = np.linspace(0, len(triangles) - 1, max_faces, dtype=np.int64)
        triangles = triangles[selected]
        groups = groups[selected]
    return vertices, triangles, groups


def palette(group_ids):
    result = {}
    for group in sorted(set(int(value) for value in group_ids)):
        hue = (0.09 + 0.67 * ((group * 0.61803398875) % 1.0)) % 1.0
        red, green, blue = colorsys.hsv_to_rgb(hue, 0.58, 0.95)
        result[group] = np.array((red, green, blue), dtype=np.float64)
    return result


def apply_preview_wind(vertices, triangles, groups, time):
    animated = vertices.copy()
    layer_settings = {
        1: (0.52, 1.35, True),
        2: (0.52, 1.35, True),
        3: (0.52, 1.35, True),
        4: (0.52, 1.35, True),
        5: (0.52, 1.35, True),
        9: (0.42, 0.55, False),
        13: (1.00, 0.00, False),
        15: (0.28, 2.10, False),
        17: (0.28, 2.10, False),
    }
    for group, (response, phase_offset, is_hair) in layer_settings.items():
        vertex_indices = np.unique(triangles[groups == group])
        if len(vertex_indices) == 0:
            continue
        rest = vertices[vertex_indices]
        lower = rest.min(axis=0)
        upper = rest.max(axis=0)
        width = max(float(upper[0] - lower[0]), 1e-8)
        layer_height = max(float(upper[1] - lower[1]), 1e-8)
        for local_index, vertex_index in enumerate(vertex_indices):
            point = rest[local_index]
            u = np.clip((point[0] - lower[0]) / width, 0.0, 1.0)
            v = np.clip((upper[1] - point[1]) / layer_height, 0.0, 1.0)
            hanging = v ** 1.15 if is_hair else v * v
            phase = 2.0 * time + 5.0 * u + 3.0 * v + phase_offset
            wave = math.sin(phase) + 0.35 * math.sin(2.2 * phase + 0.8)
            animated[vertex_index, 0] = point[0] + hanging * response * (0.10 * wave + 0.04 * math.sin(time + 2.0 * v))
            animated[vertex_index, 1] = point[1] - hanging * response * 0.045 * (0.5 + 0.5 * math.sin(phase))
            animated[vertex_index, 2] = point[2] - 0.045 * hanging + hanging * response * (0.16 + 0.12 * u) * wave
    return animated


def render(vertices, triangles, groups, frame, output_path, width, height):
    lower = vertices.min(axis=0)
    upper = vertices.max(axis=0)
    center = (lower + upper) * 0.5
    extent = upper - lower
    radius = max(float(extent.max()), 1.0) * 2.4

    angle = 2.0 * math.pi * frame / 12.0
    camera = center + np.array((radius * math.sin(angle), radius * 0.20, radius * math.cos(angle)))
    forward = center - camera
    forward /= np.linalg.norm(forward)
    world_up = np.array((0.0, 1.0, 0.0))
    right = np.cross(forward, world_up)
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    up /= np.linalg.norm(up)

    relative = vertices - center
    projected_x = relative @ right
    projected_y = relative @ up
    projected_depth = relative @ forward
    pixels_per_unit = 0.84 * min(width, height) / max(float(extent.max()), 1e-8)
    points = np.column_stack((width * 0.5 + pixels_per_unit * projected_x,
                              height * 0.52 - pixels_per_unit * projected_y))

    image = Image.new("RGB", (width, height), (10, 16, 27))
    draw = ImageDraw.Draw(image)
    colors = palette(groups)

    depth_order = np.argsort(-np.mean(projected_depth[triangles], axis=1))
    light = np.array((-0.35, 0.85, -0.45), dtype=np.float64)
    light /= np.linalg.norm(light)

    for triangle_index in depth_order:
        indices = triangles[triangle_index]
        triangle = vertices[indices]
        normal = np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])
        norm = np.linalg.norm(normal)
        brightness = 0.58 if norm <= 1e-12 else 0.58 + 0.42 * abs(float(np.dot(normal / norm, light)))
        color = tuple(int(max(0, min(255, value * brightness * 255.0)))
                      for value in colors[int(groups[triangle_index])])
        polygon = [tuple(int(value) for value in points[index]) for index in indices]
        draw.polygon(polygon, fill=color)

    draw.rectangle((10, 10, width - 10, height - 10), outline=(105, 130, 165), width=2)
    draw.text((18, 18), f"Elsa diagnostic  frame {frame + 1}/12", fill=(225, 235, 250))
    draw.text((18, height - 34),
              f"parts={len(set(int(value) for value in groups))}  faces={len(triangles)}",
              fill=(165, 185, 210))
    image.save(output_path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("obj")
    parser.add_argument("output_directory")
    parser.add_argument("--max-faces", type=int, default=35000)
    parser.add_argument("--wind", action="store_true")
    args = parser.parse_args()

    vertices, triangles, groups = load_obj(args.obj, args.max_faces)
    if len(vertices) == 0 or len(triangles) == 0:
        raise SystemExit("OBJ did not contain renderable geometry")
    os.makedirs(args.output_directory, exist_ok=True)
    for frame in range(12):
        frame_vertices = apply_preview_wind(vertices, triangles, groups, frame * 0.18) if args.wind else vertices
        render(frame_vertices, triangles, groups, frame,
               os.path.join(args.output_directory, f"frame_{frame:03d}.png"),
               width=360, height=480)


if __name__ == "__main__":
    main()
