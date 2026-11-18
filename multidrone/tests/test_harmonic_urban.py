import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "harmonic"))

from battlefield_props import URBAN_GZ_WORLD, URBAN_CIRCLE_LOOPS, asphalt_patches, tank_sdf  # noqa: E402


def test_asphalt_grid_covers_a_textured_field():
    patches = asphalt_patches()
    assert len(patches) == 16
    assert any(name == "urban_asphalt_0" for name, _, _ in patches)


def test_tank_sdf_is_a_static_model_with_turret():
    text = tank_sdf("tank_test")
    assert "<static>true</static>" in text
    assert "tank_test" in text
    assert text.count("<cylinder>") >= 2


def test_urban_conflict_world_file_exists():
    root = Path(__file__).resolve().parents[1] / "harmonic" / "worlds"
    sdf = root / f"{URBAN_GZ_WORLD}.sdf"
    assert sdf.is_file(), sdf
    text = sdf.read_text()
    assert "conflict_terrain" in text
    assert "collapsed_industrial" in text


def test_urban_has_extra_traffic_loops():
    assert len(URBAN_CIRCLE_LOOPS) >= 4
