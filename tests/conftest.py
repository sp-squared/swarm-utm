"""Shared fixtures.

The hub, reservation and twin tests need the bundled mini_town world (generated, untracked). Build it once per
session from the fixture OSM file when it is missing, so those tests run instead of skipping silently. Set
SWARM_NO_WORLD_BUILD=1 to restore the old skip behaviour (for example, to test the skip path).
"""
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / "data/worlds/mini_town/airspace.json"


@pytest.fixture(scope="session", autouse=True)
def mini_town_world():
    if not WORLD.exists() and not os.environ.get("SWARM_NO_WORLD_BUILD"):
        subprocess.run(
            [sys.executable, str(ROOT / "scripts/osm_to_world.py"),
             "--osm", str(ROOT / "tests/fixtures/mini_town.osm"), "--name", "mini_town",
             "--hubs", str(ROOT / "configs/hubs_mini_town.yaml")],
            cwd=ROOT, check=True, capture_output=True,
        )
    return WORLD
