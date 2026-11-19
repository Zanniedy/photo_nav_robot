#!/usr/bin/env python3
"""Export offline XFeat tracks for vio_replay; never opens hardware or downloads models."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np
import yaml


def mutual_matches(previous, current, minimum_similarity=0.82):
    if len(previous) == 0 or len(current) == 0:
        return np.empty((0, 2), dtype=np.int64)
    similarities = previous @ current.T
    forward = similarities.argmax(axis=1)
    backward = similarities.argmax(axis=0)
    indices = np.arange(len(previous))
    valid = (backward[forward] == indices) & (similarities[indices, forward] > minimum_similarity)
    return np.column_stack((indices[valid], forward[valid]))


def geometric_matches(previous_pixels, current_pixels, matches, camera, distortion, threshold):
    if len(matches) < 8:
        return np.empty((0, 2), dtype=np.int64)
    previous = cv2.undistortPoints(previous_pixels[matches[:, 0], None], camera, distortion, P=camera)
    current = cv2.undistortPoints(current_pixels[matches[:, 1], None], camera, distortion, P=camera)
    fundamental, mask = cv2.findFundamentalMat(previous, current, cv2.FM_RANSAC, threshold, 0.99)
    if fundamental is None or mask is None:
        return np.empty((0, 2), dtype=np.int64)
    return matches[mask.ravel().astype(bool)]


def assign_tracks(previous_ids, previous_ages, matches, count, next_identifier):
    identifiers = np.arange(next_identifier, next_identifier + count, dtype=np.int64)
    ages = np.ones(count, dtype=np.int64)
    if len(matches):
        identifiers[matches[:, 1]] = previous_ids[matches[:, 0]]
        ages[matches[:, 1]] = previous_ages[matches[:, 0]] + 1
    return identifiers, ages, next_identifier + count


def klt_tracks(previous_image, image, pixels, identifiers, ages, camera, distortion, threshold):
    if previous_image is None or len(pixels) == 0:
        return np.empty((0, 2), np.float32), np.empty(0, np.int64), np.empty(0, np.int64), 0
    settings = dict(winSize=(21, 21), maxLevel=3,
                    criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 30, 0.01))
    current, forward, _ = cv2.calcOpticalFlowPyrLK(previous_image, image, pixels, None, **settings)
    returned, backward, _ = cv2.calcOpticalFlowPyrLK(image, previous_image, current, None, **settings)
    height, width = image.shape
    valid = forward.ravel().astype(bool) & backward.ravel().astype(bool)
    valid &= np.linalg.norm(pixels - returned, axis=1) <= 1.0
    valid &= (current[:, 0] >= 0) & (current[:, 0] < width) & (current[:, 1] >= 0) & (current[:, 1] < height)
    selected = np.flatnonzero(valid)
    proposed_count = len(selected)
    if len(selected) >= 8:
        proposed = np.column_stack((selected, selected))
        selected = geometric_matches(pixels, current, proposed, camera, distortion, threshold)[:, 0]
    return current[selected], identifiers[selected], ages[selected] + 1, proposed_count


def replenish_tracks(pixels, identifiers, ages, candidates, next_identifier, image_shape, maximum):
    height, width = image_shape
    per_cell = max(1, (maximum + 63) // 64)
    occupancy = np.zeros((8, 8), dtype=np.int64)
    retained = list(pixels)
    retained_ids = list(identifiers)
    retained_ages = list(ages)
    for pixel in pixels:
        occupancy[min(int(pixel[1] * 8 / height), 7), min(int(pixel[0] * 8 / width), 7)] += 1
    for candidate in candidates:
        if len(retained) >= maximum:
            break
        column, row = min(int(candidate[0] * 8 / width), 7), min(int(candidate[1] * 8 / height), 7)
        if occupancy[row, column] >= per_cell:
            continue
        if retained and np.min(np.sum((np.asarray(retained) - candidate) ** 2, axis=1)) < 15 ** 2:
            continue
        retained.append(candidate)
        retained_ids.append(next_identifier)
        retained_ages.append(1)
        next_identifier += 1
        occupancy[row, column] += 1
    return (np.asarray(retained, dtype=np.float32).reshape(-1, 2), np.asarray(retained_ids, dtype=np.int64),
            np.asarray(retained_ages, dtype=np.int64), next_identifier)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    parser.add_argument("--repo", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parents[1] / "config/fusion_odom.yaml")
    parser.add_argument("--top-k", type=int, default=192)
    parser.add_argument("--tracking", choices=("descriptor", "klt"), default="descriptor")
    parser.add_argument("--detector-candidates", type=int, default=1024)
    parser.add_argument("--frame-skip", type=int, default=1)
    parser.add_argument("--max-frames", type=int)
    parser.add_argument("--threads", type=int, default=1)
    parser.add_argument("--min-similarity", type=float, default=0.82)
    parser.add_argument("--ransac-px", type=float, default=1.5)
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()
    if min(args.top_k, args.frame_skip, args.threads, args.detector_candidates) < 1 or (args.max_frames is not None and args.max_frames < 1):
        parser.error("counts must be positive")
    if not 0 <= args.min_similarity <= 1 or args.ransac_px <= 0:
        parser.error("invalid matching threshold")
    args.data = args.data.expanduser().resolve()
    args.repo = args.repo.expanduser().resolve()
    args.output = args.output.expanduser().resolve()
    config = yaml.safe_load(args.config.expanduser().read_text())["fusion_odom"]["ros__parameters"]
    camera_path = Path(config["camera_info"]).expanduser()
    calibration = yaml.safe_load(camera_path.read_text())
    camera = np.array(calibration["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
    distortion = np.array(calibration["distortion_coefficients"]["data"], dtype=np.float64)
    weights = args.repo / "weights/xfeat.pt"
    if not weights.is_file() or not (args.repo / "modules/xfeat.py").is_file():
        parser.error("--repo must contain the official XFeat code and weights/xfeat.pt")
    with (args.data / "frames.csv").open() as stream:
        frames = list(csv.DictReader(stream))[::args.frame_skip]
    if args.max_frames is not None:
        frames = frames[:args.max_frames]
    if not frames:
        parser.error("no input frames")

    import torch

    torch.set_num_threads(args.threads)
    torch.set_num_interop_threads(1)
    torch.manual_seed(args.seed)
    cv2.setNumThreads(1)
    cv2.setRNGSeed(args.seed)
    sys.path.insert(0, str(args.repo))
    from modules.xfeat import XFeat

    model = XFeat(weights=None, top_k=args.top_k)
    model.dev = torch.device("cpu")
    model.net.to(model.dev)
    model.net.load_state_dict(torch.load(weights, map_location="cpu", weights_only=True))
    model.eval()
    first_image = cv2.imread(str(args.data / "frames" / f"{int(frames[0]['index']):06d}.jpg"), cv2.IMREAD_GRAYSCALE)
    if first_image is None:
        parser.error("cannot read first image")
    for _ in range(3):
        model.detectAndCompute(first_image)

    args.output.mkdir(parents=True, exist_ok=False)
    tracks_directory = args.output / "tracks"
    tracks_directory.mkdir()
    revision = subprocess.check_output(["git", "-C", str(args.repo), "rev-parse", "HEAD"], text=True).strip()
    metadata = {
        "source": "https://github.com/verlab/accelerated_features",
        "revision": revision,
        "weights_sha256": hashlib.sha256(weights.read_bytes()).hexdigest(),
        "adapter_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "device": "cpu", "torch": torch.__version__, "opencv": cv2.__version__,
        "numpy": np.__version__, "parameters": {key: str(value) if isinstance(value, Path) else value for key, value in vars(args).items()},
        "camera_info": str(camera_path), "camera_sha256": hashlib.sha256(camera_path.read_bytes()).hexdigest(),
        "configuration": config,
        "method": ("XFeat sparse descriptors + mutual cosine matching + undistorted fundamental-matrix RANSAC"
                   if args.tracking == "descriptor" else "XFeat replenishment + KLT forward/backward + geometric filtering; 8x8 grid, 15px separation"),
        "timing": "CPU extraction, matching, geometry and identity maintenance; excludes decoding and CSV writing; 3 warmup passes",
    }
    (args.output / "metadata.json").write_text(json.dumps(metadata, indent=2, ensure_ascii=False) + "\n")
    previous_pixels = np.empty((0, 2), dtype=np.float32)
    previous_descriptors = np.empty((0, 64), dtype=np.float32)
    previous_ids = np.empty(0, dtype=np.int64)
    previous_ages = np.empty(0, dtype=np.int64)
    previous_image = None
    next_identifier = 0
    elapsed_times = []
    with (args.output / "frontend.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["frame", "t", "points", "candidate_matches", "tracked", "median_age", "extract_ms", "frontend_ms"])
        for ordinal, frame in enumerate(frames):
            frame_index = int(frame["index"])
            image = cv2.imread(str(args.data / "frames" / f"{frame_index:06d}.jpg"), cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise ValueError(f"unreadable frame {frame_index}")
            if image.shape != (calibration["image_height"], calibration["image_width"]):
                raise ValueError("image dimensions differ from calibration")
            started = time.perf_counter()
            if args.tracking == "descriptor":
                result = model.detectAndCompute(image)[0]
                pixels = result["keypoints"].cpu().numpy().astype(np.float32)
                descriptors = result["descriptors"].cpu().numpy()
                extract_ms = (time.perf_counter() - started) * 1000
                proposed = mutual_matches(previous_descriptors, descriptors, args.min_similarity)
                accepted = geometric_matches(previous_pixels, pixels, proposed, camera, distortion, args.ransac_px)
                identifiers, ages, next_identifier = assign_tracks(previous_ids, previous_ages, accepted, len(pixels), next_identifier)
                proposed_count, accepted_count = len(proposed), len(accepted)
                previous_descriptors = descriptors
            else:
                pixels, identifiers, ages, proposed_count = klt_tracks(
                    previous_image, image, previous_pixels, previous_ids, previous_ages, camera, distortion, args.ransac_px)
                accepted_count = len(pixels)
                extract_ms = 0.0
                if len(pixels) < 0.8 * args.top_k:
                    extract_started = time.perf_counter()
                    candidates = model.detectAndCompute(image, top_k=args.detector_candidates)[0]["keypoints"].cpu().numpy()
                    extract_ms = (time.perf_counter() - extract_started) * 1000
                    pixels, identifiers, ages, next_identifier = replenish_tracks(
                        pixels, identifiers, ages, candidates, next_identifier, image.shape, args.top_k)
            frontend_ms = (time.perf_counter() - started) * 1000
            elapsed_times.append(frontend_ms)
            with (tracks_directory / f"{frame_index:06d}.csv").open("w", newline="") as track_stream:
                track_writer = csv.writer(track_stream)
                track_writer.writerow(["id", "x", "y", "age"])
                track_writer.writerows((int(identifier), f"{pixel[0]:.6f}", f"{pixel[1]:.6f}", int(age))
                                      for identifier, pixel, age in zip(identifiers, pixels, ages))
            writer.writerow([frame_index, frame["t"], len(pixels), proposed_count, accepted_count,
                             float(np.median(ages)) if len(ages) else 0,
                             extract_ms, frontend_ms])
            previous_pixels, previous_image = pixels, image
            previous_ids, previous_ages = identifiers, ages
            if ordinal % 200 == 0:
                print(f"{ordinal + 1}/{len(frames)} points={len(pixels)} tracked={accepted_count} frontend_ms={frontend_ms:.1f}", flush=True)
    print(f"Completed {len(frames)} frames; frontend median={np.median(elapsed_times):.1f} ms, p95={np.percentile(elapsed_times, 95):.1f} ms")


if __name__ == "__main__":
    main()
