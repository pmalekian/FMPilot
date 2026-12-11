import json

import pytest

from openpilot.sunnypilot.models import fetcher
from openpilot.sunnypilot.models.fetcher import ModelParser, with_local_bundles

def bundle(short, ref, file_name="x.pkl", selector="21"):
  return {"short_name": short, "display_name": short, "ref": ref, "index": 1, "generation": "12", "environment": "development",
          "runner": "tinygrad", "is_20hz": True, "is_big": True, "minimum_selector_version": selector,
          "models": [{"type": "chunked", "artifact": {"file_name": file_name, "download_uri": {"url": "file:///x", "sha256": "ab"}}}]}


@pytest.fixture
def local_dir(tmp_path, monkeypatch):
  monkeypatch.setattr(fetcher, "LOCAL_MODELS_DIR", tmp_path)
  return tmp_path


def test_no_local_file_keeps_catalog(local_dir):
  catalog = ModelParser.parse_models({"bundles": [bundle("FTM", "r1")]})
  assert [b.internalName for b in with_local_bundles(catalog, "_Chestnut")] == ["FTM"]


def test_local_bundle_listed_after_catalog(local_dir):
  (local_dir / "local_models_Chestnut.json").write_text(json.dumps({"bundles": [bundle("RUN17", "local-1", "run17.pkl")]}))
  catalog = ModelParser.parse_models({"bundles": [bundle("FTM", "r1")]})
  out = with_local_bundles(catalog, "_Chestnut")
  assert [b.internalName for b in out] == ["FTM", "RUN17"]
  assert out[1].models[0].artifact.fileName == "run17.pkl"
  # the small-model list doesn't see the Chestnut file
  assert [b.internalName for b in with_local_bundles(catalog, "")] == ["FTM"]


def test_local_bundle_cannot_shadow_catalog(local_dir):
  (local_dir / "local_models_Chestnut.json").write_text(json.dumps({"bundles": [bundle("FTM", "other"), bundle("X", "r1")]}))
  catalog = ModelParser.parse_models({"bundles": [bundle("FTM", "r1")]})
  assert [b.internalName for b in with_local_bundles(catalog, "_Chestnut")] == ["FTM"]


def test_broken_or_incompatible_local_file_is_ignored(local_dir):
  (local_dir / "local_models_Chestnut.json").write_text("{not json")
  assert with_local_bundles([], "_Chestnut") == []
  (local_dir / "local_models_Chestnut.json").write_text(json.dumps({"bundles": [bundle("OLD", "l", selector="20")]}))
  assert with_local_bundles([], "_Chestnut") == []
