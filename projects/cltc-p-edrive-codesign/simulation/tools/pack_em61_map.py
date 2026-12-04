"""Package solver CSV exports for research_prepare. No extrapolation or solving."""
import argparse
import csv
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np
from scipy.io import savemat

FIELDS = ("copper_W", "statorYoke_W", "statorTooth_W", "rotorYoke_W",
          "rotorPole_W", "magnet_W", "current_Arms", "lineVoltage_Vpeak")
COORDS = ("torque_Nm", "rpm", "temperature_degC")
REQUIRED = {25, 35, 45, 55, 65, 75, 85, 95, 100}
METHODS = {"lab_temperature_scaled", "temperature_specific_emag"}


def columns(path, required):
    with path.open(newline="", encoding="utf-8-sig") as file:
        reader = csv.DictReader(file)
        names = reader.fieldnames or []
        if len(set(names)) != len(names) or not set(required) <= set(names):
            raise ValueError(f"{path}: missing or duplicate columns")
        for row in reader:
            if None in row or any(row.get(k) is None for k in required):
                raise ValueError(f"{path}:{reader.line_num}: malformed row")
            yield row


def number(value):
    value = float(value)
    if not np.isfinite(value):
        raise ValueError("Nonfinite numeric input")
    return value


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def pack(grid, envelope, source, output):
    info = json.loads(source.read_text(encoding="utf-8-sig"))
    sha = info["project_sha256"].lower()
    if len(sha) != 64 or any(c not in "0123456789abcdef" for c in sha) or sha == "0"*64:
        raise ValueError("Record the SHA-256 of the actual .mot project")
    if not info["solver_version"].strip() or not info["geometry_id"].strip():
        raise ValueError("Record solver version and geometry ID")
    if number(info["winding_reference_degC"]) != 65:
        raise ValueError("Current research model expects a 65 C winding reference")
    geometry = [number(info[k]) for k in ("stack_mm", "gap_mm", "web_mm")]
    if min(geometry) <= 0:
        raise ValueError("Geometry dimensions must be positive")
    alpha = number(info["copper_temperature_coefficient_per_K"])
    if alpha <= 0:
        raise ValueError("Copper coefficient must be positive")
    slices = {}
    for layer in info["slices"]:
        t = number(layer["temperature_degC"])
        if t in slices or layer["method"] not in METHODS or not layer["run_id"].strip():
            raise ValueError("Each temperature needs distinct entry, method and solver run ID")
        slices[t] = layer
    if not REQUIRED <= slices.keys():
        raise ValueError("Missing one or more of the planned nine temperature slices")

    points = {}
    for row in columns(grid, COORDS + FIELDS + ("labElectricalValid",)):
        key = tuple(number(row[k]) for k in COORDS)
        flag = number(row["labElectricalValid"])
        if flag not in (0, 1) or key in points:
            raise ValueError(f"Invalid mask or duplicate grid row at {key}")
        values = [number(row[k]) if row[k].strip() else (0.0 if flag == 0 else number("nan"))
                  for k in FIELDS]
        if min(values) < 0:
            raise ValueError(f"Negative output at {key}")
        points[key] = (values, bool(flag))
    if not points:
        raise ValueError("Empty map")
    axes = [sorted({key[i] for key in points}) for i in range(3)]
    torque, rpm, temp = axes
    if not (len(torque) >= 2 and torque[0] == 0 and torque[-1] >= 280
            and len(rpm) >= 2 and rpm[0] == 0 and rpm[-1] >= 8000
            and set(temp) == set(slices)):
        raise ValueError("Require >=0–280 N·m, >=0–8000 rpm and exact temperature provenance")
    shape = tuple(map(len, axes))
    if len(points) != np.prod(shape):
        raise ValueError("Grid is incomplete; include invalid cells as explicit mask=0 rows")
    data = np.empty((*shape, len(FIELDS)))
    valid = np.zeros(shape, dtype=bool)
    for idx in np.ndindex(shape):
        key = tuple(axes[d][idx[d]] for d in range(3))
        data[idx], valid[idx] = points[key]
    if not valid.any(axis=(0, 1)).all():
        raise ValueError("Each slice must contain valid operating points")

    ceiling = {}
    for row in columns(envelope, ("rpm", "temperature_degC", "maxTorque_Nm")):
        key = number(row["rpm"]), number(row["temperature_degC"])
        limit = number(row["maxTorque_Nm"])
        if key in ceiling or limit < 0:
            raise ValueError(f"Duplicate or negative envelope at {key}")
        ceiling[key] = limit
    if set(ceiling) != set(itertools.product(rpm, temp)):
        raise ValueError("Envelope must cover the same speed–temperature grid exactly")
    lut = {k: np.array(a) for k, a in zip(COORDS, axes)}
    lut.update({name: data[..., j] for j, name in enumerate(FIELDS)})
    lut["maxTorque_Nm"] = np.array([[ceiling[r, t] for t in temp] for r in rpm])
    metadata = {
        "windingReference_degC": 65.0, "copperTemperatureCoefficient_per_K": alpha,
        "stack_mm": geometry[0], "gap_mm": geometry[1], "web_mm": geometry[2],
        "project_sha256": sha, "geometry_id": info["geometry_id"],
        "solver_version": info["solver_version"], "schema": "em61_temperature_map_v1",
        "provenance_json": json.dumps(info, ensure_ascii=False),
        "grid_sha256": digest(grid), "envelope_sha256": digest(envelope),
        "source_sha256": digest(source),
    }
    if output.suffix.lower() != ".mat":
        raise ValueError("Output must end in .mat")
    payload = {"lut": lut, "raw": {"labElectricalValid": valid}, "metadata": metadata}
    with output.open("xb") as file:
        try:
            savemat(file, payload, do_compression=True, long_field_names=True, oned_as="column")
        except BaseException:
            file.close()
            output.unlink()
            raise
    print(f"Packed {shape} torque × speed × magnet-temperature grid: {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("grid", "envelope", "source", "output"):
        parser.add_argument(name, type=Path)
    pack(**vars(parser.parse_args()))
