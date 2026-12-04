"""Pick a jar with a taught grab, then (by default) put it back so the test can be repeated.

    conda activate lerobot
    python worker/pick.py <grab> --dry-run     # print the steps, nothing moves, no arm needed
    python worker/pick.py <grab> --step        # real arm, waits for Enter before every step
    python worker/pick.py <grab>               # real arm, straight through

Pick:     rest → top → open (to the Front width) → front → grab (slow) → close → lift (slow) → top → hand_over
Put back: top → lift → grab (slow) → open → front (slow) → top → rest
Every step logs the goal and where the arm really ended (worker/logs/). A joint ending a few degrees off is
printed, never a reason to stop. Ctrl+C at any time: the arm returns to rest, then its motors switch off.
"""

from __future__ import annotations

import argparse
import csv
import time

from arm import ARM, GRIPPER, LEROBOT_P_GAIN, LOG_DIR, SLOW_DEG_S, SPEED_DEG_S, fmt, load_data


def arm_of(p: dict) -> dict:
    return {j: p[j] for j in ARM}


def pick_steps(grab: dict, poses: dict) -> list[tuple[str, dict, float]]:
    """rest → top → open → front → grab → close → lift → top: ends holding the jar high above its spot."""
    open_pct, grab_pct, held_pct = grab["front"][GRIPPER], grab["grab"][GRIPPER], grab["close"][GRIPPER]
    steps: list[tuple[str, dict, float]] = []
    if "rest" in poses:
        steps.append(("rest", arm_of(poses["rest"]), SPEED_DEG_S))
    return steps + [
        ("top", arm_of(grab["top"]), SPEED_DEG_S),  # gripper stays as it is until top
        ("open to front width", {GRIPPER: open_pct}, SPEED_DEG_S),
        ("front", arm_of(grab["front"]), SPEED_DEG_S),
        ("grab (slow)", {**arm_of(grab["grab"]), GRIPPER: grab_pct}, SLOW_DEG_S),
        ("close", {**arm_of(grab["close"]), GRIPPER: held_pct}, SLOW_DEG_S),  # as demonstrated, arm included
        ("lift (slow)", arm_of(grab["lift"]), SLOW_DEG_S),
        ("top", arm_of(grab["top"]), SPEED_DEG_S),
    ]


def put_back_steps(grab: dict, poses: dict) -> list[tuple[str, dict, float]]:
    """From holding the jar: down to where it was picked, open, back out, up, rest."""
    steps = [
        ("back to top", arm_of(grab["top"]), SPEED_DEG_S),
        ("lift", arm_of(grab["lift"]), SPEED_DEG_S),
        ("down to grab (slow)", arm_of(grab["close"]), SLOW_DEG_S),
        ("open", {GRIPPER: grab["grab"][GRIPPER]}, SLOW_DEG_S),
        ("back out to front (slow)", arm_of(grab["front"]), SLOW_DEG_S),
        ("up to top", arm_of(grab["top"]), SPEED_DEG_S),
    ]
    if "rest" in poses:
        steps.append(("rest", arm_of(poses["rest"]), SPEED_DEG_S))
    return steps


def is_held(present: dict, grab: dict, margin: float = 4.0) -> bool:
    """The jar blocks the jaws: the gripper stays well open of its close target (a miss closes all the way)."""
    return present[GRIPPER] > grab["close"][GRIPPER] + margin


def plan(grab: dict, poses: dict, put_back: bool = True) -> list[tuple[str, dict, float]]:
    """[(label, target, speed)]: targets are arm joints and/or gripper; joints left out keep their goal."""
    steps = pick_steps(grab, poses)
    if "hand_over" in poses:
        # keep the grab's wrist roll: rolling the wrist while side-gripping would tip the jar over
        steps.append(("hand_over", {**arm_of(poses["hand_over"]), "wrist_roll": grab["close"]["wrist_roll"]}, SPEED_DEG_S))
    steps.append(("CHECK", {}, 0.0))  # ask whether the jar is held
    if put_back:
        steps += put_back_steps(grab, poses)
    return steps


def record_result(grab_name: str, result: str, p_gain: int) -> None:
    path = LOG_DIR / "results.csv"
    new = not path.exists()
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    with path.open("a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["time", "grab", "result", "p_gain"])
        w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), grab_name, result, p_gain])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("grab", nargs="?", help="name of a grab taught with teach.py (or use --at)")
    ap.add_argument("--at", nargs=2, type=float, metavar=("X", "Y"),
                    help="jar position in sheet cm (from the website): turn/blend the taught grabs to reach it")
    ap.add_argument("--dry-run", action="store_true", help="print the steps only; nothing connects or moves")
    ap.add_argument("--step", action="store_true", help="wait for Enter before every step")
    ap.add_argument("--no-put-back", action="store_true", help="stop holding the jar at hand_over / top")
    ap.add_argument("--p-gain", type=int, default=LEROBOT_P_GAIN, help="motor P gain (LeRobot default 16, factory 32)")
    args = ap.parse_args()

    data = load_data()
    if args.at:
        from anyspot import grab_at

        grab, note = grab_at(data, *args.at)
        args.grab = f"at_{args.at[0]:g}_{args.at[1]:g}"
        print(f"Jar at x {args.at[0]:g}, y {args.at[1]:g} cm: {note}")
    elif args.grab in data["grabs"]:
        grab = data["grabs"][args.grab]
    else:
        raise SystemExit(f"No grab '{args.grab}'. Taught grabs: {sorted(data['grabs']) or 'none — run teach.py'} (or use --at X Y)")
    steps = plan(grab, data["poses"], put_back=not args.no_put_back)
    missing = [p for p in ("rest", "hand_over") if p not in data["poses"]]
    if missing:
        print(f"Note: no saved pose {', '.join(missing)} — those steps are skipped.")

    if args.dry_run:
        for i, (label, target, speed) in enumerate(steps, 1):
            print(f"{i:2d}. {label:26s} {fmt(target) if target else '(ask: holding the jar?)'}"
                  f"{f'  @ {speed:.0f}°/s' if target else ''}")
        return

    from arm import Arm

    print("Connecting the follower. Keep clear of the arm. Ctrl+C = return to rest and switch off.")
    try:
        with Arm(p_gain=args.p_gain, log_name=f"pick-{args.grab}") as arm:
            for i, (label, target, speed) in enumerate(steps, 1):
                if label == "CHECK":
                    ans = ""
                    while ans not in ("y", "n", "s"):  # plain Enter doesn't count: easy to press by habit in --step
                        ans = input(">>> Is the jar in the gripper? Type y or n (s = skip), then Enter: ").strip().lower()
                    result = {"y": "held", "n": "missed", "s": "skipped"}[ans]
                    record_result(args.grab, result, args.p_gain)
                    arm.log("result", result=result)
                    if result == "missed" and not args.no_put_back:
                        print("Missed — skipping the put-back; returning to rest.")
                        break
                    continue
                if args.step and input(f"[{i}/{len(steps)}] {label} — Enter = go, q = stop: ").strip().lower() == "q":
                    break
                arm.move(target, speed=speed, label=f"[{i}/{len(steps)}] {label}")
            print(f"Done. Log: {arm.log_path}")
    except KeyboardInterrupt:
        print("Stopped.")


if __name__ == "__main__":
    main()
