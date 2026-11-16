#!/usr/bin/env python3

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

try:
    from PIL import Image
except ImportError:
    Image = None


def read_pcd(path):
    header = {}
    with path.open("rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise ValueError(f"PCD header has no DATA entry: {path}")
            text = line.decode("ascii").strip()
            if not text or text.startswith("#"):
                continue
            parts = text.split()
            header[parts[0].upper()] = parts[1:]
            if parts[0].upper() == "DATA":
                break

        fields = header.get("FIELDS", [])
        if not {"x", "y", "z"}.issubset(fields):
            raise ValueError(f"PCD must contain x/y/z fields: {path}")

        field_sizes = [int(value) for value in header["SIZE"]]
        field_types = header["TYPE"]
        field_counts = [int(value) for value in header.get("COUNT", ["1"] * len(fields))]
        point_count = int(header.get("POINTS", header["WIDTH"])[0])
        data_type = header["DATA"][0].lower()

        if data_type == "ascii":
            values = np.loadtxt(stream, dtype=np.float64, ndmin=2)
            starts = np.cumsum([0] + field_counts[:-1])
            points = values[:, [starts[fields.index("x")], starts[fields.index("y")], starts[fields.index("z")]]]
        elif data_type == "binary":
            descriptions = []
            for name, size, kind, count in zip(field_sizes, field_sizes, field_types, field_counts):
                del name
                dtype_kind = {"F": "f", "I": "i", "U": "u"}.get(kind)
                if dtype_kind is None:
                    raise ValueError(f"Unsupported PCD field type {kind}: {path}")
                dtype_code = f"<{dtype_kind}{size}"
                descriptions.append((fields[len(descriptions)], dtype_code, count) if count > 1 else (fields[len(descriptions)], dtype_code))
            structured_type = np.dtype(descriptions)
            payload = stream.read()
            values = np.frombuffer(payload, dtype=structured_type, count=point_count)
            points = np.column_stack([values["x"], values["y"], values["z"]]).astype(np.float64)
        else:
            raise ValueError(f"Unsupported PCD DATA mode {data_type}: {path}")

    if len(points) != point_count:
        raise ValueError(f"PCD point count mismatch in {path}: header={point_count}, data={len(points)}")
    points = points[np.isfinite(points).all(axis=1)]
    if not len(points):
        raise ValueError(f"PCD has no finite x/y/z points: {path}")
    return points


def write_pcd(path, points, timestamp):
    path.parent.mkdir(parents=True, exist_ok=True)
    header = (
        "# .PCD v0.7 - Point Cloud Data file\n"
        f"# timestamp {timestamp:.17g}\n"
        "VERSION 0.7\n"
        "FIELDS x y z timestamp\n"
        "SIZE 4 4 4 8\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {len(points)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\n"
        "DATA binary\n"
    )
    with path.open("wb") as stream:
        stream.write(header.encode("ascii"))
        xyz = np.asarray(points, dtype="<f4")
        records = np.empty(
            len(xyz),
            dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("timestamp", "<f8")],
        )
        records["x"] = xyz[:, 0]
        records["y"] = xyz[:, 1]
        records["z"] = xyz[:, 2]
        records["timestamp"] = timestamp
        stream.write(records.tobytes())


def bounding_box(points):
    if not len(points):
        return None
    minimum = points.min(axis=0)
    maximum = points.max(axis=0)
    return {
        "min": [float(value) for value in minimum],
        "max": [float(value) for value in maximum],
        "size": [float(value) for value in maximum - minimum],
    }


def voxelize(points, voxel_size):
    coordinates = np.floor(points / voxel_size).astype(np.int64)
    unique_coordinates, inverse, counts = np.unique(
        coordinates, axis=0, return_inverse=True, return_counts=True
    )
    centroids = np.zeros((len(unique_coordinates), 3), dtype=np.float64)
    np.add.at(centroids, inverse, points)
    centroids /= counts[:, None]
    return unique_coordinates, inverse, counts, centroids


def presence_by_file(inverse, cloud_sizes, voxel_count):
    presence = np.zeros(voxel_count, dtype=np.int32)
    start = 0
    for cloud_size in cloud_sizes:
        file_voxels = np.unique(inverse[start:start + cloud_size])
        presence[file_voxels] += 1
        start += cloud_size
    return presence


def neighbor_counts(coordinates, voxel_size, radius):
    if not len(coordinates):
        return np.zeros(0, dtype=np.int32)
    max_step = int(math.ceil(radius / voxel_size))
    normalized_radius = radius / voxel_size + 1e-9
    offsets = [
        (dx, dy, dz)
        for dx in range(-max_step, max_step + 1)
        for dy in range(-max_step, max_step + 1)
        for dz in range(-max_step, max_step + 1)
        if (dx != 0 or dy != 0 or dz != 0) and math.sqrt(dx * dx + dy * dy + dz * dz) <= normalized_radius
    ]

    minimum = coordinates.min(axis=0)
    shifted = coordinates - minimum
    span = shifted.max(axis=0) + 2
    base = int(span.max())
    if base * base * base >= np.iinfo(np.int64).max:
        raise ValueError("Voxel coordinate range is too large for neighbor lookup")

    def encode(values):
        return values[:, 0] + values[:, 1] * base + values[:, 2] * base * base

    sorted_keys = np.sort(encode(shifted))
    counts = np.zeros(len(coordinates), dtype=np.int32)
    for dx, dy, dz in offsets:
        neighbor = shifted + np.array([dx, dy, dz], dtype=np.int64)
        valid = (neighbor >= 0).all(axis=1) & (neighbor < span).all(axis=1)
        if not np.any(valid):
            continue
        keys = encode(neighbor[valid])
        positions = np.searchsorted(sorted_keys, keys)
        found = positions < len(sorted_keys)
        found[found] &= sorted_keys[positions[found]] == keys[found]
        counts[np.flatnonzero(valid)[found]] += 1
    return counts


def write_xy_preview(path, points, requested_resolution, max_dimension=2000):
    if Image is None or not len(points):
        return {"written": False, "reason": "Pillow is not installed" if Image is None else "no points"}
    minimum = points[:, :2].min(axis=0)
    maximum = points[:, :2].max(axis=0)
    span = np.maximum(maximum - minimum, requested_resolution)
    resolution = max(float(requested_resolution), float(span.max()) / max_dimension)
    width = max(1, int(math.ceil(span[0] / resolution)) + 1)
    height = max(1, int(math.ceil(span[1] / resolution)) + 1)
    image_array = np.full((height, width), 255, dtype=np.uint8)
    indices = np.floor((points[:, :2] - minimum) / resolution).astype(np.int64)
    indices[:, 0] = np.clip(indices[:, 0], 0, width - 1)
    indices[:, 1] = np.clip(indices[:, 1], 0, height - 1)
    image_array[height - 1 - indices[:, 1], indices[:, 0]] = 0
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(image_array, mode="L").save(path)
    return {
        "written": True,
        "resolution": resolution,
        "width": width,
        "height": height,
        "origin": [float(minimum[0]), float(minimum[1])],
    }


def quantiles(values):
    if not len(values):
        return {}
    result = np.percentile(values, [0, 25, 50, 75, 100])
    return {name: float(value) for name, value in zip(["min", "p25", "p50", "p75", "max"], result)}


def format_bbox(value):
    if value is None:
        return "none"
    return "min=" + ", ".join(f"{item:.3f}" for item in value["min"]) + "; max=" + ", ".join(f"{item:.3f}" for item in value["max"])


def write_report(path, report):
    path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    summary = report["summary"]
    parameters = report["parameters"]
    caveat = report["dynamic_filter_note"]
    markdown = [
        "# PCD 预处理前后对比报告",
        "",
        f"- 输入文件数：`{summary['input_files']}`",
        f"- 动态点过滤状态：{caveat}",
        "",
        "## 参数",
        "",
        "| 参数 | 值 |",
        "|---|---:|",
        f"| 体素尺寸 | {parameters['voxel_size']:.3f} m |",
        f"| 邻域半径 | {parameters['neighbor_radius']:.3f} m |",
        f"| 最少邻居体素 | {parameters['min_neighbors']} |",
        f"| 最少出现次数 | {parameters['min_presence']} |",
        "",
        "## 数量对比",
        "",
        "| 指标 | 处理前 | 处理后 |",
        "|---|---:|---:|",
        f"| 有限点数 | {summary['input_points']:,} | {summary['output_points']:,} |",
        f"| 体素数 | {summary['input_voxels']:,} | {summary['output_voxels']:,} |",
        f"| 跨段动态候选体素 | - | {summary['dynamic_candidate_voxels']:,} |",
        f"| 离散候选体素 | - | {summary['isolated_candidate_voxels']:,} |",
        f"| 点数保留率 | 100.00% | {summary['point_retention_percent']:.2f}% |",
        "",
        "## 空间范围",
        "",
        f"- 处理前：`{format_bbox(report['before_bbox'])}`",
        f"- 处理后：`{format_bbox(report['after_bbox'])}`",
        "",
        "## 输出文件",
        "",
        f"- 过滤后点云：`{report['outputs']['filtered_pcd']}`",
        f"- 前视图：`{report['outputs']['before_preview']}`",
        f"- 后视图：`{report['outputs']['after_preview']}`",
        f"- JSON：`{path}`",
        "",
        f"说明：输出 PCD 带有 `timestamp` 字段，值为本次地图快照生成时间 `{report['output_timestamp']:.6f}`（绝对秒）；它不是原始逐点观测时间。单个已经合并的 PCD 仍不能仅凭一个文件严格识别动态物体。",
    ]
    path.with_suffix(".md").write_text("\n".join(markdown) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description="过滤 PCD 中的跨时间动态候选点和局部离散点，并生成前后对比报告")
    parser.add_argument("inputs", type=Path, nargs="+", help="同一坐标系下的一个或多个 XYZ PCD")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--voxel-size", type=float, default=0.10)
    parser.add_argument("--neighbor-radius", type=float, default=0.20)
    parser.add_argument("--min-neighbors", type=int, default=2)
    parser.add_argument("--min-presence", type=int, default=2)
    parser.add_argument("--preserve-points", action="store_true", help="保留通过体素筛选的原始点，不输出体素质心")
    parser.add_argument("--timestamp", type=float, default=None, help="输出地图快照的绝对秒时间戳；默认使用当前时间")
    args = parser.parse_args()
    output_timestamp = time.time() if args.timestamp is None else args.timestamp

    if args.voxel_size <= 0 or args.neighbor_radius <= 0:
        parser.error("voxel-size and neighbor-radius must be positive")
    if args.min_neighbors < 0 or args.min_presence < 1:
        parser.error("min-neighbors must be >= 0 and min-presence must be >= 1")
    if len(args.inputs) > 1 and args.min_presence > len(args.inputs):
        parser.error("min-presence cannot exceed the number of input PCD files")

    clouds = [read_pcd(path) for path in args.inputs]
    all_points = np.concatenate(clouds, axis=0)
    cloud_sizes = [len(cloud) for cloud in clouds]
    coordinates, inverse, counts, centroids = voxelize(all_points, args.voxel_size)
    presence = presence_by_file(inverse, cloud_sizes, len(coordinates))
    persistence_mask = presence >= args.min_presence if len(clouds) > 1 else np.ones(len(coordinates), dtype=bool)
    persistent_coordinates = coordinates[persistence_mask]
    persistent_centroids = centroids[persistence_mask]
    persistent_counts = counts[persistence_mask]
    local_neighbors = neighbor_counts(persistent_coordinates, args.voxel_size, args.neighbor_radius)
    density_mask = local_neighbors >= args.min_neighbors
    kept_coordinates = persistent_coordinates[density_mask]
    del kept_coordinates
    kept_voxel_indices = np.flatnonzero(persistence_mask)[density_mask]

    if args.preserve_points:
        keep_point_mask = np.isin(inverse, kept_voxel_indices)
        filtered_points = all_points[keep_point_mask]
    else:
        filtered_points = centroids[kept_voxel_indices]

    args.output_dir.mkdir(parents=True, exist_ok=True)
    filtered_path = args.output_dir / "filtered.pcd"
    before_preview_path = args.output_dir / "before_xy.pgm"
    after_preview_path = args.output_dir / "after_xy.pgm"
    report_path = args.output_dir / "report.json"
    write_pcd(filtered_path, filtered_points, output_timestamp)
    before_preview = write_xy_preview(before_preview_path, all_points, args.voxel_size)
    after_preview = write_xy_preview(after_preview_path, filtered_points, args.voxel_size)

    dynamic_candidate_mask = ~persistence_mask if len(clouds) > 1 else np.zeros(len(coordinates), dtype=bool)
    isolated_candidate_mask = persistence_mask.copy()
    persistent_indices = np.flatnonzero(persistence_mask)
    isolated_candidate_mask[persistent_indices] = ~density_mask
    dynamic_point_count = int(counts[dynamic_candidate_mask].sum())
    isolated_point_count = int(counts[isolated_candidate_mask].sum())
    report = {
        "inputs": [str(path) for path in args.inputs],
        "outputs": {
            "filtered_pcd": str(filtered_path),
            "before_preview": str(before_preview_path),
            "after_preview": str(after_preview_path),
            "report_json": str(report_path),
        },
        "parameters": {
            "voxel_size": args.voxel_size,
            "neighbor_radius": args.neighbor_radius,
            "min_neighbors": args.min_neighbors,
            "min_presence": args.min_presence,
            "preserve_points": args.preserve_points,
        },
        "summary": {
            "input_files": len(clouds),
            "input_points": int(len(all_points)),
            "output_points": int(len(filtered_points)),
            "input_voxels": int(len(coordinates)),
            "persistent_voxels": int(len(persistent_coordinates)),
            "output_voxels": int(len(kept_voxel_indices)),
            "dynamic_candidate_voxels": int(dynamic_candidate_mask.sum()),
            "dynamic_candidate_points": dynamic_point_count,
            "isolated_candidate_voxels": int(isolated_candidate_mask.sum()),
            "isolated_candidate_points": isolated_point_count,
            "point_retention_percent": float(100.0 * len(filtered_points) / max(len(all_points), 1)),
            "neighbor_quantiles": quantiles(local_neighbors),
        },
        "before_bbox": bounding_box(all_points),
        "after_bbox": bounding_box(filtered_points),
        "output_timestamp": output_timestamp,
        "previews": {"before": before_preview, "after": after_preview},
        "dynamic_filter_note": (
            "enabled across multiple input PCD files"
            if len(clouds) > 1
            else "not available: a single merged PCD has no temporal observations"
        ),
    }
    write_report(report_path, report)

    print(f"Input files: {len(clouds)}")
    print(f"Input points: {len(all_points):,}; input voxels: {len(coordinates):,}")
    print(f"Dynamic candidates: {int(dynamic_candidate_mask.sum()):,} voxels / {dynamic_point_count:,} points")
    print(f"Isolated candidates: {int(isolated_candidate_mask.sum()):,} voxels / {isolated_point_count:,} points")
    print(f"Output points: {len(filtered_points):,}; retention: {report['summary']['point_retention_percent']:.2f}%")
    print(f"Filtered PCD: {filtered_path}")
    print(f"Report: {report_path} and {report_path.with_suffix('.md')}")
    if len(clouds) == 1:
        print("WARNING: dynamic filtering requires multiple time-separated PCD inputs")


if __name__ == "__main__":
    main()
