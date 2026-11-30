#!/usr/bin/env python3
"""Copy radio/sdcard/ onto the TX15's USB mass-storage volume.

Copied from the Air75 TX15 package (itself from the wheeled-leg robot's
installer). Conservative:

  * dry run by default -- nothing is written until you pass --apply
  * refuses a volume that does not look like an EdgeTX card
  * NEVER touches RADIO/radio.yml, MODELS/labels.yml or models.yml (the radio
    adds the new model to labels.yml itself on its next scan)
  * writes MODELS/model4.yml only: refuses if that slot holds another model
    (its header name is not OMNI), and refuses if any other model on the card
    already uses receiver number 2 (ELRS model match would answer both)
  * every file it would overwrite is copied first into /BACKUP/omni-<time>/

Usage:
    python install_to_radio.py                 # find the card, show the plan
    python install_to_radio.py --apply          # write
    python install_to_radio.py --drive E: --apply
"""
import argparse
import filecmp
import re
import shutil
import string
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SD = ROOT / "sdcard"

TREES = ["THEMES", "WIDGETS", "SOUNDS", "IMAGES", "MODELS"]
FORBIDDEN = {"radio/radio.yml", "models/labels.yml", "models/models.yml"}
MODEL_FILE = "model4.yml"
MODEL_NAME = "OMNI"
RX_NUMBER = 2


def looks_like_edgetx(root):
    return (root / "RADIO").is_dir() and (root / "MODELS").is_dir() and (root / "SOUNDS").is_dir()


def find_cards():
    found = []
    for letter in string.ascii_uppercase:
        root = Path("%s:/" % letter)
        try:
            if root.exists() and looks_like_edgetx(root):
                found.append(root)
        except OSError:
            continue
    return found


def model_header(path):
    """(name, receiver number or None) from a model yml's header."""
    text = path.read_text(encoding="utf-8", errors="replace")
    head = text.split("\ntelemetryProtocol", 1)[0]
    m = re.search(r'name:\s*"([^"]*)"', head)
    r = re.search(r"modelId:\s*\r?\n\s*0:\s*\r?\n\s*val:\s*(\d+)", head)
    return (m.group(1) if m else None), (int(r.group(1)) if r else None)


def plan_copy(root, trees):
    actions = []
    for tree in trees:
        src_root = SD / tree
        if not src_root.is_dir():
            continue
        for src in sorted(p for p in src_root.rglob("*") if p.is_file()):
            rel = src.relative_to(SD)
            if str(rel).replace("\\", "/").lower() in FORBIDDEN:
                continue
            dst = root / rel
            if not dst.exists():
                action = "new"
            elif filecmp.cmp(str(src), str(dst), shallow=False):
                action = "same"
            else:
                action = "overwrite"
            actions.append((src, dst, action))
    return actions


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drive", help="card root, e.g. E: (default: autodetect)")
    ap.add_argument("--apply", action="store_true", help="actually write; without it this is a dry run")
    ap.add_argument("--only", nargs="+", metavar="TREE", choices=TREES, help="install only these trees")
    args = ap.parse_args()

    if args.drive:
        root = Path(args.drive if args.drive.endswith(("/", "\\")) else args.drive + "/")
        if not looks_like_edgetx(root):
            sys.exit("%s does not look like an EdgeTX card (expected RADIO/, MODELS/ and SOUNDS/)" % root)
        cards = [root]
    else:
        cards = find_cards()
    if not cards:
        print("No EdgeTX card found. Plug the TX15 in and choose 'USB Storage', then re-run.")
        return 1
    if len(cards) > 1:
        sys.exit("More than one EdgeTX card (%s): pass --drive." % ", ".join(str(c) for c in cards))
    root = cards[0]
    print("Card: %s" % root)

    slot = root / "MODELS" / MODEL_FILE
    if slot.exists():
        name, _ = model_header(slot)
        if name != MODEL_NAME:
            sys.exit("%s holds model %r, not %s: refusing to overwrite it." % (slot, name, MODEL_NAME))
    for other in sorted((root / "MODELS").glob("model*.yml")):
        if other.name == MODEL_FILE:
            continue
        name, rx = model_header(other)
        if rx == RX_NUMBER:
            sys.exit("%s (%r) already uses receiver number %d: two models would answer the same receiver."
                     % (other.name, name, RX_NUMBER))

    trees = args.only or TREES
    actions = plan_copy(root, trees)
    new = [a for a in actions if a[2] == "new"]
    over = [a for a in actions if a[2] == "overwrite"]
    same = [a for a in actions if a[2] == "same"]
    print("\nPlan for %s:" % ", ".join(trees))
    print("  %4d new\n  %4d overwrite\n  %4d already identical (skipped)" % (len(new), len(over), len(same)))
    for _, dst, _ in over:
        print("    overwrite  %s" % dst.relative_to(root))
    for _, dst, _ in new:
        print("    new        %s" % dst.relative_to(root))

    if not args.apply:
        print("\nDry run. Nothing was written. Re-run with --apply to copy.")
        return 0

    if over:
        backup = root / "BACKUP" / time.strftime("omni-%Y%m%d-%H%M%S")
        for _, dst, _ in over:
            b = backup / dst.relative_to(root)
            b.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(str(dst), str(b))
        print("\nBacked up %d file(s) to %s" % (len(over), backup))
    written = 0
    for src, dst, action in actions:
        if action == "same":
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(str(src), str(dst))
        written += 1
    print("Wrote %d file(s)." % written)
    print("\nOn the radio:")
    print("  1. Eject the USB volume, then unplug / exit USB mode.")
    print("  2. Model select -> OMNI (label Robot). Screen 1 is the OMNI HUD.")
    print("  3. Optional: Radio settings -> Themes -> OmniGrey.")
    print("  4. Bind the robot's receiver with this model selected (receiver number 2).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
