"""Render the full recharge mission from a Gazebo camera and time-aligned ROS samples."""

import json
from itertools import groupby
from pathlib import Path

import numpy as np
from art import AMBER, BG, BLUE, MINT, MUTED, WHITE, Canvas, S, save
from PIL import Image
from sensor_msgs.msg import BatteryState

FOLDER = Path("build/demos/gazebo/recharge")
VIOLET = "#C6A4FF"
STAGES = {
    "idle": ("Ready", MUTED),
    "sweeping": ("Sweeping", MINT),
    "returning": ("Returning to charge", AMBER),
    "charging": ("Charging", MINT),
    "resuming": ("Back to checkpoint", VIOLET),
    "parking": ("Final return", AMBER),
    "docking": ("Final charge", MINT),
    "complete": ("Mission complete", MINT),
}


def validate(samples, total):
    # A detour may cross unvisited samples. Only Nav2 sweep successes count.
    if [k for k, _ in groupby(s[3] for s in samples)] != list(range(total + 1)):
        raise ValueError("Incomplete coverage")
    phases = []
    checkpoint = None
    for phase, group in groupby(samples, key=lambda s: s[4]):
        rows = list(group)
        first, last = rows[0], rows[-1]
        print(
            f"{first[0]:6.1f}s  {phase:10}  {first[3]} -> {last[3]} {first[7]:.1%} -> {last[7]:.1%}"
        )
        if phase == "idle":
            continue
        phases.append(phase)
        if phase == "sweeping" and checkpoint is not None and first[3] != checkpoint:
            raise ValueError("Sweep skipped the stored checkpoint")
        if phase == "returning":
            checkpoint = first[3]
        if phase in ("returning", "charging", "resuming"):
            if any(s[3] != checkpoint or s[5] != checkpoint for s in rows):
                raise ValueError("Checkpoint changed on a detour")
        if phase in ("charging", "docking"):
            if last[7] <= first[7] or not any(
                s[8] == BatteryState.POWER_SUPPLY_STATUS_CHARGING for s in rows
            ):
                raise ValueError("No battery increase on the pad")
    cycles = samples[-1][6]
    expected = ["sweeping"] + ["returning", "charging", "resuming", "sweeping"] * cycles
    if (
        not cycles
        or phases != expected + ["parking", "docking", "complete"]
        or samples[-1][7] < 0.999
    ):
        raise ValueError("Expected at least one detour and a full battery at completion")


def render():
    recording = json.loads((FOLDER / "run.json").read_text())
    route, samples = recording["route"], recording["samples"]
    validate(samples, len(route))
    xy = np.array([s[1:3] for s in samples])
    distances = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    print(f"Gazebo: {samples[-1][0]:.1f} sim seconds, {distances.sum():.2f} m including detours")
    # Spend frames on motion, state changes and rising charge even when stopped.
    top_up = np.maximum(0, np.diff([s[7] for s in samples]))
    transitions = np.array([s[3:5] != t[3:5] for s, t in zip(samples, samples[1:], strict=False)])
    weights = np.r_[0, distances + 1.9 * top_up + 0.10 * transitions].cumsum()
    indices = np.searchsorted(weights, np.linspace(0, weights[-1], 185))
    indices[-1] = len(samples) - 1

    def project(x, y):
        return 855 + (x - 0.60) * 175, 267 - (y - 0.325) * 175

    planned = [project(*p) for p in route]
    trace = [project(*p) for p in xy]
    pad = next(s for s in samples if s[8] == BatteryState.POWER_SUPPLY_STATUS_CHARGING)
    dock = min(range(len(route)), key=lambda j: np.linalg.norm(np.subtract(route[j], pad[1:3])))
    frames = []
    for i in indices:
        time, _, _, count, phase, checkpoint, _, level, status = samples[i]
        title, color = STAGES[phase]
        if (
            phase in ("charging", "docking")
            and status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        ):
            title = "Settling on pad"
        c = Canvas(1104, 570)
        c.text(22, 33, "GAZEBO   /   COVERAGE", 18, MINT)
        c.text(595, 33, f"{time:05.1f} s", 18, MUTED, anchor="rm")
        c.text(624, 33, title, 23, color, "bold")
        c.text(1082, 33, f"{count:02d} / {len(route):02d}", 23, WHITE, anchor="rm")
        with Image.open(FOLDER / f"{i}.png") as photo:
            c.image.paste(photo.resize((576 * S, 432 * S)), (20 * S, 64 * S))
        c.box(622, 64, 462, 432, "#13263A", 9)
        for x in range(647, 1080, 26):
            for y in range(84, 439, 26):
                c.dot(x, y, 1, "#2B4059")
        c.line(planned, BLUE, 2)
        for j in range(1, i + 1):
            c.line(trace[j - 1 : j + 1], STAGES[samples[j][4]][1], 4)
        for j, (px, py) in enumerate(planned):
            ink = MINT if j < count else BLUE
            if j == dock:
                c.box(px - 18, py - 18, 36, 36, "#104A4E", 6, MINT)
                c.text(px, py + 36, "PAD", 15, MINT, anchor="mm")
            if checkpoint == j + 1:
                c.dot(px, py, 21, None, VIOLET, 3)
            c.dot(px, py, 13, BG, ink, 2)
            c.text(px, py, str(j + 1), 14, ink, anchor="mm")
        c.dot(*trace[i], 8, WHITE, BG, 2)
        subtitle = (
            f"Checkpoint  {checkpoint:02d}"
            if checkpoint
            else (
                f"Next waypoint  {count + 1:02d}" if count < len(route) else "All waypoints reached"
            )
        )
        c.text(854, 98, subtitle, 18, VIOLET if checkpoint else WHITE, anchor="mm")
        c.text(648, 460, "Battery", 17, MUTED)
        meter = AMBER if level < 0.30 else MINT
        c.box(741, 455, 232, 10, "#304963", 5)
        c.box(741, 455, 232 * level, 10, meter, 5)
        c.text(1058, 460, f"{level:.0%}", 21, meter, anchor="rm")
        c.text(22, 534, "Ranger Mini   /   overhead camera", 16, MUTED)
        for x, text, tint in [
            (632, "Plan", BLUE),
            (727, "Sweep", MINT),
            (836, "Return", AMBER),
            (963, "Resume", VIOLET),
        ]:
            c.dot(x, 534, 5, tint)
            c.text(x + 15, 534, text, 17, WHITE, "regular")
        frames.append(c.finish())
    save("gazebo-recharge", frames, 90, 1700)


if __name__ == "__main__":
    render()
