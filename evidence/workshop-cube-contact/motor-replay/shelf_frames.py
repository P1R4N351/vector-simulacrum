"""Find the archived overhead frame closest to each replay registration time."""

import csv
import gzip
import json
from pathlib import Path

import cv2
import numpy as np

out = Path(__file__).resolve().parent
source = out.parents[1] / "unit3-native-pickup"
clips = [
    ("events", 0, "pickup"),
    ("series-1", 0, "first-pulses"),
    ("rotation-verified", 0, "turn-left-first"),
    ("rotation-verified", 1, "turn-right-first"),
    ("rotation-false-carry", 0, "false-carry"),
]


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


scores = [
    s
    for s in read_csv(out / "shelf-holdout.csv")
    if s["initialization"] == "last, flat"
]
# Manually digitized outer corners of the cube's white top-face border.
# Clockwise from the upper-left corner in each 480 px overhead pane.
glyph_corners = {
    ("pickup", 85): [(60, 195), (91, 202), (75, 224), (45, 215)],
    ("pickup", 87): [(60, 195), (91, 202), (75, 224), (45, 215)],
    ("pickup", 91): [(50, 192), (79, 200), (64, 220), (34, 213)],
    ("false-carry", 1): [(140, 288), (192, 290), (190, 330), (134, 327)],
    ("false-carry", 3): [(136, 289), (183, 300), (169, 337), (115, 324)],
    ("false-carry", 5): [(121, 286), (169, 299), (151, 336), (102, 321)],
    ("false-carry", 7): [(121, 286), (169, 299), (151, 336), (102, 321)],
}


panels = []
rows = []
for (log, attempt, clip), score in zip(clips, scores, strict=True):
    with gzip.open(source / (log + ".jsonl.gz"), "rt") as stream:
        commands = [
            e["t"]
            for e in map(json.loads, stream)
            if e["kind"] == "begin" and e.get("action") == "pickup"
        ]
    marker = commands[attempt] + float(score["marker_rel_s"])
    frames = read_csv(source / (clip + ".csv"))
    camera = cv2.VideoCapture(str(source / (clip + ".mp4")))
    tiles = []
    for offset in (-0.5, -0.18, 0.0, 0.5):
        index = min(
            range(len(frames)),
            key=lambda i: abs(float(frames[i]["overhead_host_s"]) - marker - offset),
        )
        timestamp = float(frames[index]["overhead_host_s"])
        dt = timestamp - marker
        row = [score["condition"], clip, marker, offset, index, timestamp, dt]
        camera.set(cv2.CAP_PROP_POS_FRAMES, index)
        ok, frame = camera.read()
        if not ok:
            raise ValueError(f"Unreadable frame {clip} {index}")
        tile = frame[:388, :480].copy()
        tile[:28] = 24
        cv2.putText(
            tile,
            f"{score['condition']}   {dt:+.2f} s",
            (8, 21),
            0,
            0.6,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        if abs(dt - offset) > 0.2:
            tile[28:] = 40
            cv2.putText(
                tile,
                "No close frame in clip",
                (65, 200),
                0,
                0.7,
                (220, 220, 220),
                1,
                cv2.LINE_AA,
            )
        elif (clip, index) in glyph_corners:
            points = np.array(glyph_corners[clip, index])
            center = points.mean(axis=0)
            dx, dy = points[1] - points[0]
            angle = np.degrees(np.arctan2(dy, dx))
            cv2.polylines(tile, [points.astype(np.int32)], True, (20, 230, 90), 1)
            row.extend([*center, angle])
        rows.append(row + [""] * (10 - len(row)))
        tiles.append(tile)
    panels.append(np.hstack(tiles))
    camera.release()
cv2.imwrite(str(out / "shelf-frames.jpg"), np.vstack(panels))
with (out / "shelf-frames.csv").open("w") as stream:
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(
        "condition clip marker_host_s requested_offset_s nearest_frame overhead_host_s actual_offset_s glyph_x_px glyph_y_px top_edge_deg_image".split()
    )
    writer.writerows(rows)
