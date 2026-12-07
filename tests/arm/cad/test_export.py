"""Task 7: STL/STEP/BOM/mass/GLB export."""
import csv
import json

import pytest

from robotarm.linkage import GROUPS
from robotarm.params import MassModel
from robotarm.cad.assembly import PRINTED_PARTS
from robotarm.cad.export import main


@pytest.mark.slow
def test_export_writes_all(tmp_path):
    assert main(["--hardware", str(tmp_path / "hw"), "--viewer", str(tmp_path / "v")]) == 0
    assert all((tmp_path / "hw/stl" / f"{p.name}.stl").exists() for p in PRINTED_PARTS)
    assert all((tmp_path / "v" / f"{g}.glb").exists() for g in GROUPS)
    MassModel(**json.loads((tmp_path / "hw/mass.json").read_text()))
    assert (tmp_path / "hw/arm.step").stat().st_size > 0
    with open(tmp_path / "hw/bom.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    assert rows and set(rows[0]) == {"item", "qty", "spec", "note"}
    assert all((tmp_path / "render" / f"{n}.glb").exists() for n in ("home", "reach"))
