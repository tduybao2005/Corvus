import json
from pathlib import Path

import pytest

from robotarm.params import MassModel
from robotarm.report import to_markdown, worst_table

REPO = Path(__file__).resolve().parents[2]
DOC = REPO / "docs" / "ARM.md"
MASS_JSON = REPO / "hardware" / "mass.json"
IMG = REPO / "docs" / "arm" / "img"


def _block(text: str, name: str) -> str:
    start, end = f"<!-- {name}:start -->", f"<!-- {name}:end -->"
    assert start in text and end in text, f"missing {name} markers"
    return text.split(start, 1)[1].split(end, 1)[0].strip()


def test_doc_mentions_key_items():
    t = DOC.read_text()
    assert all(k in t for k in ("CO81H-9212P", "ASA", "PETG", "MG90S", "6010-2RS", "AS5600", "TB6600"))


def test_doc_lists_every_printed_part():
    pytest.importorskip("build123d")
    from robotarm.cad.assembly import PRINTED_PARTS
    t = DOC.read_text()
    missing = [p.name for p in PRINTED_PARTS if f"`{p.name}`" not in t]
    assert missing == []


def test_report_block_in_sync():
    mm = MassModel(**json.loads(MASS_JSON.read_text()))
    assert _block(DOC.read_text(), "report") == to_markdown(worst_table(mm=mm)).strip()


def test_renders_referenced_and_present():
    t = DOC.read_text()
    for view in ("iso", "side", "top"):
        assert f"arm/img/{view}.png" in t and (IMG / f"{view}.png").stat().st_size > 50_000, view


def test_camera_block_in_sync():
    from robotarm.camera import camera_markdown, camera_report
    mm = MassModel(**json.loads(MASS_JSON.read_text()))
    block = _block(DOC.read_text(), "camera")
    assert block == camera_markdown(camera_report(mm)).strip()
    assert "| 57 | A · Giá đứng rời trên bàn cờ" in block and "**Khuyến nghị (ô 57): A · Giá đứng rời trên bàn cờ**" in block


def test_camera_section_links_viewer_and_images():
    t = DOC.read_text()
    assert "https://claude.ai/" in t.split("## 10.", 1)[1].split("## 11.", 1)[0]
    for name in ("cam_A", "cam_B", "cam_C", "sim_move"):
        assert f"arm/img/{name}.png" in t and (IMG / f"{name}.png").stat().st_size > 20_000, name
