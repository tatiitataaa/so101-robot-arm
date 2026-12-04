"""Bring poses and a taught grab from the web app's "Export JSON" file into the worker.

    python worker/import_app.py ~/Downloads/so101-arm-poses.json            # list what's in the file
    python worker/import_app.py ~/Downloads/so101-arm-poses.json --spot 5   # import spot 5's grab as 'spot5'

The app stores joints exactly like LeRobot (degrees from the middle of each joint's range; gripper 0-100),
so the values are used as they are. App grab → worker grab:
  top → top · front → front (its gripper = open width) · grab with the gripper open → grab
  grab's gripper value (where the jaws met the jar) + --squeeze → close · lift → lift
The app saved where the follower really was (not what it was commanded), so replays may sit a few degrees
low where the arm sags; pick.py's log shows how much.
Poses 'rest' and 'hand_over' are imported too (use --keep-poses to leave the worker's own ones).
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

from arm import ARM, FOLLOWER_CAL_DIR, FOLLOWER_ID, GRIPPER, JOINTS, fmt, load_data, save_data

POSE_NAMES = ("rest", "hand_over")


def joints(j: dict) -> dict:
    return {k: float(j[k]) for k in JOINTS}


def out_of_range(pose: dict) -> list[str]:
    """Joints whose value maps outside the follower's calibrated motor range (a sign the units don't match)."""
    cal = json.loads((FOLLOWER_CAL_DIR / f"{FOLLOWER_ID}.json").read_text())
    bad = []
    for j in ARM:
        lo, hi = cal[j]["range_min"], cal[j]["range_max"]
        raw = pose[j] * 4095 / 360 + (lo + hi) / 2
        if not lo - 20 <= raw <= hi + 20:
            bad.append(f"{j}={pose[j]:+.1f}°")
    if not -2 <= pose[GRIPPER] <= 102:
        bad.append(f"gripper={pose[GRIPPER]:.1f}")
    return bad


def convert(g: dict, squeeze: float, closes_down: bool) -> dict:
    front, grab = joints(g["front"]), joints(g["grab"])
    # The app saved where the follower's jaws STOPPED on the jar; commanding exactly that only touches it.
    # Close `squeeze` points further so the motor actually presses.
    held = grab[GRIPPER] - squeeze if closes_down else grab[GRIPPER] + squeeze
    return {
        "top": joints(g["top"]),
        "front": front,
        "grab": {**grab, GRIPPER: front[GRIPPER]},  # slide in with the jaws open to the Front width
        "close": {**grab, GRIPPER: max(0.0, min(100.0, held))},
        "lift": {**joints(g["lift"]), GRIPPER: max(0.0, min(100.0, held))},
        "source": {"from": "web app export", "app_id": g.get("id"), "spot": g.get("spot"), "jar_cm": g.get("jar"),
                   "app_try": g.get("tryResult"), "imported_at": time.strftime("%Y-%m-%d %H:%M")},
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", type=Path, help="the app's exported so101-arm-poses.json")
    ap.add_argument("--spot", type=int, help="import the newest grab taught at this spot")
    ap.add_argument("--id", help="import the grab with this app id instead")
    ap.add_argument("--name", help="worker name for the grab (default spot<N>)")
    ap.add_argument("--keep-poses", action="store_true", help="don't replace the worker's rest / hand_over")
    ap.add_argument("--squeeze", type=float, default=8.0,
                    help="close this many gripper %% past where the jaws met the jar (default 8)")
    args = ap.parse_args()

    app = json.loads(args.file.expanduser().read_text())
    grabs = app.get("grabs") or []
    poses = app.get("poses") or {}

    if args.spot is None and args.id is None:
        print(f"Poses: {', '.join(sorted(poses)) or 'none'}")
        for g in sorted(grabs, key=lambda g: (g.get("spot") or 99, g.get("createdAt", 0))):
            when = time.strftime("%m-%d %H:%M", time.localtime(g.get("createdAt", 0) / 1000))
            print(f"  grab {g.get('id')}: spot {g.get('spot') or 'free'}, taught {when}, "
                  f"{'has Top' if g.get('top') else 'NO Top'}, Try: {g.get('tryResult') or 'not tried'}")
        print("Import one with --spot N (or --id <id>).")
        return

    pick = [g for g in grabs if (g.get("id") == args.id if args.id else g.get("spot") == args.spot)]
    if not pick:
        raise SystemExit(f"No grab {'with id ' + args.id if args.id else f'at spot {args.spot}'} in {args.file}.")
    g = max(pick, key=lambda g: g.get("createdAt", 0))  # newest
    if len(pick) > 1:
        print(f"{len(pick)} grabs match; using the newest ({g.get('id')}).")
    name = args.name or (f"spot{g['spot']}" if g.get("spot") else f"grab_{g.get('id')}")
    if not g.get("top"):
        raise SystemExit(f"That grab has no taught Top. Teach it fresh with: python worker/teach.py  →  g {name}")
    lim = app.get("gripper") or {}
    closes_down = lim.get("closed", 0) < lim.get("open", 100)
    new = convert(g, args.squeeze, closes_down)
    data = load_data()
    data["grabs"][name] = new
    for p in POSE_NAMES:
        if p in poses and not (args.keep_poses and p in data["poses"]):
            data["poses"][p] = joints(poses[p]["joints"])

    for step in ("top", "front", "grab", "close", "lift"):
        bad = out_of_range(new[step])
        print(f"  {step:6s} {fmt(new[step])}{'   ⚠ outside motor range: ' + ', '.join(bad) if bad else ''}")
    for p in POSE_NAMES:
        if p in data["poses"]:
            print(f"  pose {p}: {fmt(data['poses'][p])}")
        else:
            print(f"  pose {p}: not saved — pick.py skips it (teach it with teach.py: p {p})")
    save_data(data)
    print(f"Imported as '{name}'. Check it with: python worker/pick.py {name} --dry-run")


if __name__ == "__main__":
    main()
