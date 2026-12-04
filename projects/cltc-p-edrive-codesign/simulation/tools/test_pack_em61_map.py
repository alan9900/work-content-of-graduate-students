import csv
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.io import loadmat

from pack_em61_map import COORDS, FIELDS, REQUIRED, pack


class MapPackageTests(unittest.TestCase):
    """Synthetic I/O fixtures only; not motor performance data."""
    def setUp(self):
        td = tempfile.TemporaryDirectory()
        self.addCleanup(td.cleanup)
        self.root = Path(td.name)
        self.grid, self.env, self.source, self.out = [
            self.root / name for name in ("grid.csv", "envelope.csv", "source.json", "lut.mat")]
        self.info = dict(project_sha256="a"*64, solver_version="test fixture",
                         geometry_id="synthetic", stack_mm=160, gap_mm=1, web_mm=8.424,
                         winding_reference_degC=65, copper_temperature_coefficient_per_K=.003862,
                         slices=[dict(temperature_degC=t, method="lab_temperature_scaled",
                                      run_id=f"fixture-{t}") for t in sorted(REQUIRED)])
        self.source.write_text(json.dumps(self.info), encoding="utf-8")
        with self.grid.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow([*COORDS, *FIELDS, "labElectricalValid"])
            for t in sorted(REQUIRED):
                for rpm in (0, 4000, 8000):
                    for tq in (0, 140, 280):
                        if tq==280 and rpm==8000:
                            w.writerow([tq, rpm, t, *([""]*8), 0])
                        else:
                            w.writerow([tq, rpm, t, *[t+tq+rpm/100+j for j in range(8)], 1])
        with self.env.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["rpm", "temperature_degC", "maxTorque_Nm"])
            for t in sorted(REQUIRED):
                for rpm in (0, 4000, 8000):
                    w.writerow([rpm,t,250-rpm/100])

    def build(self):
        pack(self.grid,self.env,self.source,self.out)

    def test_mat_dimensions_axis_order_mask_and_provenance(self):
        self.build()
        d = loadmat(self.out, simplify_cells=True)
        l, raw, meta = d["lut"],d["raw"],d["metadata"]
        self.assertEqual(l["copper_W"].shape,(3,3,9))
        np.testing.assert_array_equal(l["temperature_degC"],sorted(REQUIRED))
        self.assertAlmostEqual(l["copper_W"][1,1,4],245)
        self.assertEqual(l["maxTorque_Nm"][2,4],170)
        self.assertEqual(raw["labElectricalValid"][2,2,4],0)
        self.assertEqual(meta["geometry_id"],"synthetic")
        self.assertEqual(len(meta["grid_sha256"]),64)

    def test_incomplete_grid(self):
        self.grid.write_text("\n".join(self.grid.read_text().splitlines()[:-1])+"\n")
        with self.assertRaisesRegex(ValueError,"incomplete"):
            self.build()

    def test_duplicates(self):
        s=self.grid.read_text()
        self.grid.write_text(s+s.splitlines()[1]+"\n")
        with self.assertRaisesRegex(ValueError,"duplicate"):
            self.build()

    def test_rejects_interpolation_as_solver_provenance(self):
        self.info["slices"][1]["method"]="interpolation"
        self.source.write_text(json.dumps(self.info))
        with self.assertRaisesRegex(ValueError,"solver run ID"):
            self.build()

    def test_incomplete_envelope(self):
        self.env.write_text("\n".join(self.env.read_text().splitlines()[:-1])+"\n")
        with self.assertRaisesRegex(ValueError,"Envelope"):
            self.build()

    def test_no_overwrite(self):
        self.out.write_bytes(b"original")
        with self.assertRaises(FileExistsError):
            self.build()
        self.assertEqual(self.out.read_bytes(),b"original")


if __name__ == "__main__":
    unittest.main()
