#!/usr/bin/env python3
"""EVPilot: list a model compiled on this device in the model picker.

  python3 -m openpilot.sunnypilot.models.add_local_model <artifact> --name "run17 (Lukas, Rivian)" --short RUN17 \
    [--source chestnut] [--like FTMV1.1]

<artifact> is a modeld_v2 artifact: for a fine-tune of comma's big model, compile its ONNX with
tinygrad_repo/examples/openpilot/compile_onnx.py and convert that with sunnypilot/modeld_v2/convert_upstream_pkl.py.
It is copied into the models folder and listed in LOCAL_MODELS_DIR/local_models<suffix>.json with its sha256. The
catalog fields (generation, runner, 20 Hz, overrides, selector version) are copied from the catalog bundle --like,
which must be a model of the same kind. Run it again with the same --short to replace an entry.
"""
import argparse
import hashlib
import json
import shutil
import sys
from pathlib import Path

from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.sunnypilot.models.fetcher import ModelFetcher, local_models_path


def sha256(path: Path) -> str:
  h = hashlib.sha256()
  with open(path, "rb") as f:
    while chunk := f.read(1 << 20):
      h.update(chunk)
  return h.hexdigest()


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  ap.add_argument("artifact", type=Path)
  ap.add_argument("--name", required=True, help="name shown in the model picker")
  ap.add_argument("--short", required=True, help="short name, unique in the picker")
  ap.add_argument("--source", choices=list(ModelFetcher.MODEL_SOURCES), default="chestnut")
  ap.add_argument("--like", default="FTMV1.1", help="catalog bundle (short name) to copy the model kind from")
  args = ap.parse_args()

  _, suffix = ModelFetcher.MODEL_SOURCES[args.source]
  catalog = Params().get(f"ModelManager_ModelsCache{suffix}") or {}
  like = next((b for b in catalog.get("bundles", []) if b.get("short_name") == args.like), None)
  if like is None:
    print(f"no bundle {args.like!r} in the cached {args.source} catalog (open the model picker once online, or pick another --like)")
    return 1

  digest = sha256(args.artifact)
  file_name = f"driving_local_{args.short.lower()}_{digest[:8]}_tinygrad.pkl"
  dst = Path(Paths.model_root()) / file_name
  dst.parent.mkdir(parents=True, exist_ok=True)
  if dst.resolve() != args.artifact.resolve():
    shutil.copyfile(args.artifact, dst)

  bundle = {k: like[k] for k in ("is_20hz", "is_big", "environment", "runner", "minimum_selector_version", "generation", "overrides") if k in like}
  bundle["overrides"] = {**bundle.get("overrides", {}), "folder": "Compiled on this comma"}
  bundle |= {
    "short_name": args.short,
    "display_name": args.name,
    "ref": f"local-{digest}",
    "index": 1000,
    "build_time": "",
    "models": [{"type": m["type"], "artifact": {"file_name": file_name, "download_uri": {"url": f"file://{dst}", "sha256": digest}}}
               for m in like.get("models", [])[:1]],
  }
  path = local_models_path(suffix)
  path.parent.mkdir(parents=True, exist_ok=True)
  data = json.loads(path.read_text()) if path.is_file() else {"bundles": []}
  data["bundles"] = [b for b in data["bundles"] if b.get("short_name") != args.short] + [bundle]
  path.write_text(json.dumps(data, indent=2) + "\n")
  print(f"{args.name}: {dst} ({digest[:12]}), listed in {path}. Select it in the model picker.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
