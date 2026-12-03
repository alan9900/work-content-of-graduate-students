"""Generate the staged gear catalogue used by the optional NSGA-II search.
Run from the non-C research project. This is only a geometric prescreen.
"""
import csv
import itertools
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
if ROOT.drive.upper() == "C:":
    raise RuntimeError("Use the research workspace on a non-C drive.")


def stage(z, wheel, module, helix, pressure):
    cb = math.cos(math.radians(helix))
    pa = math.radians(pressure)
    angle = math.atan(math.tan(pa) / cb)
    r, R = np.array([z, wheel]) * module / (2 * cb)
    ca, sa = math.cos(angle), math.sin(angle)
    q = math.sqrt((r + module)**2 - (r * ca)**2) - r * sa
    Q = math.sqrt((R + module)**2 - (R * ca)**2) - R * sa
    pitch = math.pi * module * ca / cb
    length = q + Q
    if not (1.04 < length / pitch < 1.96 and r * sa > Q and R * sa > q):
        return None
    if z / cb**3 < 2 / math.sin(pa)**2 or r - 1.25 * module < 9.5:
        return None
    # Dimensionless sliding lever based on the detailed model's line of action.
    path = (np.arange(32) + .5) / 32 * length
    weight = np.minimum(1, np.minimum(path, length - path) / (length - pitch))
    arm = np.abs((r * sa + path - Q) - (R * sa - path + Q) * z / wheel)
    sliding = np.average(arm, weights=weight) / (r * math.cos(pa) * cb)
    return [z, wheel, module, helix, pressure, r, R, r + module, R + module, wheel / z, sliding]


def envelope(t, u):
    x1 = (t[5] + t[6]) * math.cos(math.radians(35))
    y1 = -(t[5] + t[6]) * math.sin(math.radians(35))
    x2 = x1 + (u[5] + u[6]) * math.cos(math.radians(5))
    y2 = y1 - (u[5] + u[6]) * math.sin(math.radians(5))
    mid = np.maximum(t[8], u[7])
    width = np.maximum(np.maximum(t[7], x1 + mid), x2 + u[8]) - np.minimum(np.minimum(-t[7], x1 - mid), x2 - u[8])
    height = np.maximum(np.maximum(t[7], y1 + mid), y2 + u[8]) - np.minimum(np.minimum(-t[7], y1 - mid), y2 - u[8])
    return width, height


def generate():
    with (ROOT / "results/baseline_cycle.csv").open(encoding="utf-8-sig") as f:
        wheel_peak = max(float(row["wheelDemand_Nm"]) for row in csv.DictReader(f))
    width0, height0 = envelope(stage(17, 31, 1.75, 28, 20), stage(17, 74, 2.03, 20, 20))
    best = {}
    for pa in (20, 22.5, 25):
        stages = []
        for z, w, mod, beta in itertools.product(range(10, 18), range(18, 65, 2),
                                                  (2.5, 2.75, 3, 3.25, 3.5, 3.75, 4, 4.5, 5),
                                                  (12, 20, 25, 28, 35)):
            s = stage(z, w, mod, beta, pa)
            if s is not None:
                stages.append(s)
        one = [s for s in stages if 24 < s[6] < 65 and s[2] <= 4]
        two = np.array([s for s in stages if 48 < s[6] < 91 and s[2] >= 3.25]).T
        for t in one:
            width, height = envelope(t, two)
            ratio = t[9] * two[9]
            # 10% allowance used only to size the catalogue. The full-cycle
            # calculation independently applies the original stress/thermal limits.
            K = 1.25 * wheel_peak * 1.10 * 1000 / (25 * .32 * 450)
            scale = np.ceil(100 * np.maximum.reduce([width / width0, height / height0,
                K / (t[6] * two[9] * t[2]), K / (two[6] * two[2]), np.ones_like(ratio)]) - 1e-9) / 100
            disk_area = t[7]**2 + t[8]**2 + two[7]**2 + two[8]**2 - (9**2 + 15**2 + 9**2 + 30**2)
            mass = 4.9 + 2.16 + .9229 * scale**3 + 6.8 * scale**2 + math.pi * disk_area * 25 * scale * 7850e-9
            valid = (ratio >= 4.9) & (ratio < 7.9) & (scale <= 1.22) & (mass < 28)
            if not np.any(valid):
                continue
            # In each mass and ratio bin retain a low-sliding/low-thrust proxy.
            # Two lightweight extremes per ratio band supplement the candidates.
            ratio_bin = np.clip(((ratio - 4.9) / .6).astype(int), 0, 4)
            mass_bin = np.searchsorted([21.5, 22.5, 23.5, 25], mass)
            sliding = t[10] + two[10]
            thrust = math.tan(math.radians(t[3])) / t[5] + np.tan(np.radians(two[3])) * t[9] / two[5]
            scores = [sliding + 1.8 * thrust, mass]
            for scheme, score in enumerate(scores):
                bins = ratio_bin * 5 + mass_bin if scheme == 0 else ratio_bin
                for key in np.unique(bins[valid]):
                    loc = np.flatnonzero(valid & (bins == key))
                    j = loc[np.argmin(score[loc])]
                    bucket = (scheme, int(key))
                    if bucket not in best or score[j] < best[bucket][0]:
                        best[bucket] = (score[j], tuple(t[:5]) + tuple(two[:5, j]) + (scale[j],))
    configs = sorted({item[1] for item in best.values()})
    fields = ["z1", "z2", "mn1_mm", "beta1_deg", "alpha1_deg", "z3", "z4", "mn2_mm", "beta2_deg", "alpha2_deg", "housingScale"]
    with (ROOT / "inputs/nsga2_gear_catalog.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["gearID"] + fields)
        for i, row in enumerate(configs, 1):
            writer.writerow([i, *row])
    print(f"{len(configs)} gearsets")


if __name__ == "__main__":
    generate()
