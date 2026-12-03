"""CLI.

  python scripts/convert.py --synthetic                         # no dataset needed
  python scripts/convert.py --all                               # every nuScenes-mini scene
  python scripts/convert.py --scene scene-0061                  # needs data/nuscenes-mini
  python scripts/convert.py --scene scene-0061 --replay         # also runs esmini
  python scripts/convert.py --list                              # list nuScenes-mini scenes
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from real2sim import pipeline  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser(description="nuScenes scene -> OpenSCENARIO + variants")
    ap.add_argument("--scene", help="nuScenes scene name, e.g. scene-0061")
    ap.add_argument("--synthetic", action="store_true", help="convert the built-in synthetic scenes (no dataset)")
    ap.add_argument("--all", action="store_true", help="convert every scene in the nuScenes version")
    ap.add_argument("--list", action="store_true", help="list scenes in the dataset")
    ap.add_argument("--dataroot", default=str(ROOT / "data/nuscenes-mini"))
    ap.add_argument("--version", default="v1.0-mini")
    ap.add_argument("--out", default=str(ROOT / "scenarios"))
    ap.add_argument("--hz", type=float, default=10.0)
    ap.add_argument("--no-variants", action="store_true")
    ap.add_argument("--replay", action="store_true", help="replay in esmini and compute ADE/FDE")
    args = ap.parse_args()

    scenes = []
    if args.synthetic:
        from real2sim.synthetic import SCENES
        scenes = [make() for make in SCENES.values()]
    else:
        from real2sim.extract import extract_scene, open_nuscenes
        nusc = open_nuscenes(args.dataroot, args.version)
        if args.list or not (args.scene or args.all):
            for s in nusc.scene:
                print(f"{s['name']}  {s['nbr_samples']:>3} samples  {s['description']}")
            return
        names = [s["name"] for s in nusc.scene] if args.all else [args.scene]
        scenes = [extract_scene(nusc, n) for n in names]

    for scene in scenes:
        rep = pipeline.convert(scene, args.out, hz=args.hz, make_variants=not args.no_variants, replay=args.replay)
        it = rep["interaction"] or {}
        print(f"[{rep['scene']}] agents={rep['agents']} critical={it.get('id')} ({it.get('type')}) "
              f"SUT base={rep['base']['sut']['result']}")
        if "replay" in rep:
            print(f"  replay ADE mean = {rep['replay']['ade_mean']} m")
        print(f"  variants: {rep['summary']}")

if __name__ == "__main__":
    main()
