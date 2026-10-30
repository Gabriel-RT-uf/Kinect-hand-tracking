"""Arco hand-landmark sidecar v17 (experimental).

Input (stdin): little-endian uint32 frame_id, uint32 payload_length, BGRX 640x480x4.
Output (stdout): frame_id;hand_count;primary_inference_ms;used_zoom;hand...
Each hand record in v17 begins with source_frame_id, then label;score;21*(x;y;z).
The C# client remains backward-compatible with the earlier 65-field hand records.

The full-frame tracker is the critical path. Crop refinement and reacquisition run on
one worker thread and are consumed only when fresh and geometrically plausible. A short
TTL and the per-hand source_frame_id preserve association with the corresponding Kinect
Depth snapshot; cached landmarks are not falsely labelled as if captured in the current frame.
"""
from __future__ import annotations

import os
import queue
import struct
import sys
import threading
import time
import traceback

WIDTH, HEIGHT, CHANNELS = 640, 480, 4
EXPECTED_BYTES = WIDTH * HEIGHT * CHANNELS
ZOOM_TTL_S = 0.15
MAX_CONSECUTIVE_FRAME_ERRORS = 20


def _read_complexity(name: str, default: int) -> int:
    try:
        value = int(os.environ.get(name, str(default)))
        return value if value in (0, 1) else default
    except (TypeError, ValueError):
        return default


MODEL_COMPLEXITY = _read_complexity("ARCO_MEDIAPIPE_COMPLEXITY", 1)
# The asynchronous worker runs beside the primary graph. Use the lighter model by default
# to limit CPU contention, while allowing A/B tests through an environment variable.
ZOOM_MODEL_COMPLEXITY = _read_complexity("ARCO_MEDIAPIPE_ZOOM_COMPLEXITY", 0)
ASYNC_ZOOM_ENABLED = os.environ.get("ARCO_ASYNC_ZOOM", "1").strip().lower() not in ("0", "false", "off", "no")


def read_exact(stream, size: int):
    chunks = []
    left = size
    while left:
        chunk = stream.read(left)
        if not chunk:
            return None
        chunks.append(chunk)
        left -= len(chunk)
    return b"".join(chunks)


def make_record(landmarks, label: str, score: float, source_frame_id: int, crop=None):
    points = []
    for lm in landmarks.landmark:
        if crop is None:
            x, y, z = float(lm.x), float(lm.y), float(lm.z)
        else:
            x0, y0, crop_w, crop_h = crop
            x = (x0 + float(lm.x) * crop_w) / WIDTH
            y = (y0 + float(lm.y) * crop_h) / HEIGHT
            # MediaPipe relative Z follows image-width scale; undo the crop width scale.
            z = float(lm.z) * (crop_w / float(WIDTH))
        points.append((x, y, z))
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return {
        "source_frame_id": int(source_frame_id),
        "label": label,
        "score": float(score),
        "points": points,
        "bbox": (min(xs), min(ys), max(xs), max(ys)),
    }


def classify_label(handedness_list, index: int):
    if index < len(handedness_list) and handedness_list[index].classification:
        item = handedness_list[index].classification[0]
        return item.label, float(item.score)
    return "Unknown", 0.0


def bbox_center(box):
    return ((box[0] + box[2]) * 0.5, (box[1] + box[3]) * 0.5)


def bbox_area(box):
    return max(0.0, box[2] - box[0]) * max(0.0, box[3] - box[1])


def select_memory_record(records, last_bbox):
    if not records:
        return None
    if last_bbox is None:
        return max(records, key=lambda record: bbox_area(record["bbox"]))
    old_x, old_y = bbox_center(last_bbox)
    return min(
        records,
        key=lambda record: (bbox_center(record["bbox"])[0] - old_x) ** 2
        + (bbox_center(record["bbox"])[1] - old_y) ** 2,
    )


def crop_around_last_hand(rgb, last_bbox, miss_streak):
    x0n, y0n, x1n, y1n = last_bbox
    cx = (x0n + x1n) * 0.5 * WIDTH
    cy = (y0n + y1n) * 0.5 * HEIGHT
    bbox_w = max(0.0, x1n - x0n) * WIDTH
    bbox_h = max(0.0, y1n - y0n) * HEIGHT
    base_side = max(144.0, bbox_w * 2.2, bbox_h * 2.35)
    expansion = 1.0 + min(max(miss_streak, 0), 5) * 0.13
    side = int(min(440.0, max(144.0, base_side * expansion)))
    side = min(side, HEIGHT, WIDTH)
    left = max(0, min(WIDTH - side, int(round(cx - side * 0.5))))
    top = max(0, min(HEIGHT - side, int(round(cy - side * 0.5))))
    crop = rgb[top:top + side, left:left + side, :]
    if crop.shape[0] < 96 or crop.shape[1] < 96:
        return None, None
    return crop, (left, top, side, side)


class ZoomWorker:
    """Serializes all secondary inference on a single reusable graph."""

    def __init__(self, hands_api, complexity: int):
        self._stop = threading.Event()
        self._jobs = queue.Queue(maxsize=1)
        self._lock = threading.Lock()
        self._latest_refined = None
        self._latest_recovered = None
        self._tracker = hands_api.Hands(
            static_image_mode=True,
            max_num_hands=1,
            model_complexity=complexity,
            min_detection_confidence=0.42,
            min_tracking_confidence=0.42,
        )
        self._thread = threading.Thread(target=self._run, name="Arco zoom worker", daemon=True)
        self._thread.start()

    def submit_refine(self, crop_image, crop_info, frame_id: int):
        self._submit((crop_image.copy(), crop_info, int(frame_id), "refine"))

    def submit_recover(self, crop_image, crop_info, frame_id: int, mode: str = "local"):
        # mode is local re-acquisition around the previous hand, or a global sweep tile.
        self._submit((crop_image.copy(), crop_info, int(frame_id), mode))

    def take_latest_refined(self):
        with self._lock:
            result = self._latest_refined
            self._latest_refined = None
            return result

    def take_latest_recovered(self):
        with self._lock:
            result = self._latest_recovered
            self._latest_recovered = None
            return result

    def _submit(self, job):
        if self._stop.is_set():
            return
        try:
            self._jobs.put_nowait(job)
        except queue.Full:
            # Do not let recovery work create a backlog; the primary detector keeps running.
            pass

    def _run(self):
        while not self._stop.is_set():
            try:
                job = self._jobs.get(timeout=0.1)
            except queue.Empty:
                continue
            if job is None:
                self._jobs.task_done()
                break
            crop_image, crop_info, source_frame_id, job_mode = job
            try:
                result = self._tracker.process(crop_image)
                hands = result.multi_hand_landmarks or []
                labels = result.multi_handedness or []
                if hands:
                    label, score = classify_label(labels, 0)
                    record = make_record(hands[0], label, score, source_frame_id, crop_info)
                    completed_at = time.monotonic()
                    with self._lock:
                        if job_mode == "refine":
                            self._latest_refined = (record, completed_at)
                        else:
                            self._latest_recovered = (record, completed_at, job_mode)
            except Exception as exc:
                print("AI_ZOOM_ERROR: " + repr(exc), file=sys.stderr, flush=True)
            finally:
                self._jobs.task_done()

    def close(self):
        self._stop.set()
        try:
            self._jobs.put_nowait(None)
        except queue.Full:
            pass
        try:
            self._thread.join(timeout=2.0)
        except Exception:
            pass
        # Do not close the MediaPipe graph concurrently with a still-running worker.
        if not self._thread.is_alive():
            try:
                self._tracker.close()
            except Exception:
                pass


def _nearby(a, b, max_distance: float) -> bool:
    ax, ay = bbox_center(a)
    bx, by = bbox_center(b)
    return ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5 <= max_distance


def main():
    tracker = None
    zoom_worker = None
    try:
        import numpy as np
        import mediapipe as mp
    except Exception as exc:
        print("AI_START_ERROR: " + repr(exc), file=sys.stderr, flush=True)
        raise

    last_bbox = None
    last_seen_time = 0.0
    miss_streak = 0
    sweep_index = 0
    sweep_tiles = [(0, 0, 360, 270), (280, 0, 360, 270),
                   (0, 210, 360, 270), (280, 210, 360, 270)]

    try:
        hands_api = mp.solutions.hands
        tracker = hands_api.Hands(
            static_image_mode=False,
            max_num_hands=2,
            model_complexity=MODEL_COMPLEXITY,
            min_detection_confidence=0.50,
            min_tracking_confidence=0.52,
        )
        if ASYNC_ZOOM_ENABLED:
            zoom_worker = ZoomWorker(hands_api, ZOOM_MODEL_COMPLEXITY)

        print("READY MediaPipe " + str(mp.__version__), file=sys.stderr, flush=True)
        print("AI_CONFIG: complexity=" + str(MODEL_COMPLEXITY) + ";zoom_complexity="
              + (str(ZOOM_MODEL_COMPLEXITY) if ASYNC_ZOOM_ENABLED else "disabled"),
              file=sys.stderr, flush=True)

        src = sys.stdin.buffer
        dst = sys.stdout
        consecutive_frame_errors = 0

        while True:
            header = read_exact(src, 8)
            if header is None:
                break
            frame_id, length = struct.unpack("<II", header)
            if length != EXPECTED_BYTES:
                print("Bad frame length: " + str(length), file=sys.stderr, flush=True)
                break
            payload = read_exact(src, length)
            if payload is None:
                break

            start_time = time.perf_counter()
            bgra = np.frombuffer(payload, dtype=np.uint8).reshape((HEIGHT, WIDTH, CHANNELS))
            # Kinect Bgr32/BGRX -> MediaPipe RGB, contiguous memory for the graph.
            rgb = np.ascontiguousarray(bgra[:, :, 2::-1])
            try:
                result = tracker.process(rgb)
                detected = result.multi_hand_landmarks or []
                handed = result.multi_handedness or []
                consecutive_frame_errors = 0
            except Exception as exc:
                consecutive_frame_errors += 1
                print("AI_FRAME_ERROR: " + repr(exc), file=sys.stderr, flush=True)
                if consecutive_frame_errors >= MAX_CONSECUTIVE_FRAME_ERRORS:
                    print("AI_START_ERROR: persistent primary tracker failures; exiting for controlled restart",
                          file=sys.stderr, flush=True)
                    raise
                detected, handed = [], []

            records = []
            for idx, hand_lms in enumerate(detected[:2]):
                label, score = classify_label(handed, idx)
                records.append(make_record(hand_lms, label, score, frame_id))

            used_zoom = False
            now = time.monotonic()
            recent_bbox = last_bbox if now - last_seen_time <= 1.6 else None
            memory_record = select_memory_record(records, recent_bbox) if records else None

            # Consume a cached refinement once; never wait for it on the primary path.
            if records and memory_record is not None and zoom_worker is not None:
                memory_height = max(0.0, memory_record["bbox"][3] - memory_record["bbox"][1])
                if memory_height < 0.14:
                    refined_package = zoom_worker.take_latest_refined()
                    if refined_package is not None:
                        refined, refined_time = refined_package
                        if now - refined_time <= ZOOM_TTL_S and _nearby(
                                memory_record["bbox"], refined["bbox"], 0.14):
                            try:
                                record_index = records.index(memory_record)
                                records[record_index] = refined
                                memory_record = refined
                                used_zoom = True
                            except ValueError:
                                pass
                    # Limit background refinement submissions. The main path never waits for it.
                    if frame_id % 5 == 0:
                        crop_image, crop_info = crop_around_last_hand(rgb, memory_record["bbox"], 0)
                        if crop_image is not None:
                            zoom_worker.submit_refine(crop_image, crop_info, frame_id)

            # If the primary detector misses, consume a fresh recovery result from the worker.
            # A global sweep is also allowed to acquire the first hand when no prior bbox exists.
            if not records and zoom_worker is not None:
                recovered_package = zoom_worker.take_latest_recovered()
                if recovered_package is not None:
                    recovered, recovered_time, recovery_mode = recovered_package
                    fresh = now - recovered_time <= ZOOM_TTL_S
                    if recovery_mode == "sweep":
                        accepted = fresh and (last_bbox is None or now - last_seen_time > 1.35)
                    else:
                        accepted = (fresh and last_bbox is not None and
                                    now - last_seen_time <= 1.35 and
                                    _nearby(last_bbox, recovered["bbox"], 0.24))
                    if accepted:
                        records = [recovered]
                        memory_record = recovered
                        used_zoom = True
                        miss_streak = 0

            if records:
                if memory_record is None:
                    memory_record = select_memory_record(records, recent_bbox)
                last_bbox = memory_record["bbox"]
                last_seen_time = now
                miss_streak = 0
            else:
                miss_streak += 1
                if zoom_worker is not None:
                    if (last_bbox is not None and now - last_seen_time <= 1.35
                            and miss_streak <= 18
                            and (miss_streak == 1 or miss_streak % 3 == 0)):
                        crop_image, crop_info = crop_around_last_hand(rgb, last_bbox, miss_streak)
                        if crop_image is not None:
                            zoom_worker.submit_recover(crop_image, crop_info, frame_id)

                    if miss_streak % 4 == 0 and (last_bbox is None or now - last_seen_time > 1.35):
                        tx, ty, tw, th = sweep_tiles[sweep_index % len(sweep_tiles)]
                        sweep_index = (sweep_index + 1) % len(sweep_tiles)
                        tile = np.ascontiguousarray(rgb[ty:ty + th, tx:tx + tw, :])
                        if tile.shape[0] >= 96 and tile.shape[1] >= 96:
                            zoom_worker.submit_recover(tile, (tx, ty, tw, th), frame_id, mode="sweep")
                if now - last_seen_time > 1.6:
                    last_bbox = None

            inference_ms = (time.perf_counter() - start_time) * 1000.0
            count = min(2, len(records))
            output = [str(frame_id), str(count), format(inference_ms, ".2f"), "1" if used_zoom else "0"]
            for record in records[:2]:
                output.append(str(record["source_frame_id"]))
                output.extend([record["label"], format(record["score"], ".5f")])
                for x, y, z in record["points"]:
                    output.extend([format(x, ".6f"), format(y, ".6f"), format(z, ".6f")])
            dst.write(";".join(output) + "\n")
            dst.flush()
    finally:
        if zoom_worker is not None:
            try:
                zoom_worker.close()
            except Exception:
                pass
        if tracker is not None:
            try:
                tracker.close()
            except Exception:
                pass


if __name__ == "__main__":
    try:
        main()
    except Exception:
        traceback.print_exc(file=sys.stderr)
        sys.exit(2)
