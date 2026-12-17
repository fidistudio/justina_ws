"""Every world must be valid XML, name its models uniquely and only use meshes that exist."""

from pathlib import Path
from xml.etree import ElementTree

import pytest

PACKAGE_DIR = Path(__file__).resolve().parents[1]
WORLDS = sorted((PACKAGE_DIR / "worlds").glob("*.sdf"))


@pytest.mark.parametrize("world", WORLDS, ids=lambda w: w.name)
def test_model_names_are_unique(world):
    models = ElementTree.parse(world).getroot().findall("world/model")
    names = [model.attrib["name"] for model in models]

    assert len(names) == len(set(names))


@pytest.mark.parametrize("world", WORLDS, ids=lambda w: w.name)
def test_every_mesh_exists(world):
    uris = {
        uri.text
        for uri in ElementTree.parse(world).getroot().iter("uri")
        if uri.text is not None
    }

    missing = sorted(
        uri for uri in uris if not (world.parent / uri).resolve().is_file()
    )

    assert not missing, f"Missing meshes: {missing}"
