"""Teach poses and grabs with the LEADER arm while the follower copies it live.

    conda activate lerobot
    python worker/teach.py

Commands at the prompt:
  p <name>     save the current pose as <name>   (needed: p rest, p hand_over)
  g <name>     teach a grab step by step: top → front → grab → close → lift
  show         print the follower's commanded and real joint values
  list         list saved poses and grabs
  del <name>   delete a saved pose or grab
  q            quit (the follower returns to rest, then its motors switch off)

What is saved is what the follower was COMMANDED (the leader's pose), not where it ended up: replaying the same
command reproduces the same real pose, including any sag under gravity. Saved to worker/data/poses.json.
"""

from __future__ import annotations

import threading
import time

from arm import GRIPPER, HZ, JOINTS, LEADER_CAL_DIR, LEADER_ID, LEADER_PORT, Arm, fmt, load_data, save_data

FOLLOW_STEP_DEG = 2.0  # per 1/30 s tick → at most 60 °/s while copying the leader
FOLLOW_STEP_GRIP = 4.0

GRAB_STEPS = [
    ("top", "Hold the gripper high above the spot in FRONT of the jar, gripper closed or half-open, in the angle you'll grab with."),
    ("front", "Go straight down to just in front of the jar, gripper opened just wide enough for the jar."),
    ("grab", "Slide in so the jar is between the jaws (still open)."),
    ("close", "Close the gripper on the jar (firm, not crushing)."),
    ("lift", "Lift straight up ~10 cm, holding the jar."),
]


class Mirror:
    """Background loop: read the leader, send a rate-limited copy to the follower."""

    def __init__(self, leader, arm: Arm):
        self.leader, self.arm = leader, arm
        self.cmd = dict(arm.goal)  # start from where the follower is
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def _loop(self) -> None:
        while not self.stop.is_set():
            t0 = time.perf_counter()
            try:
                act = {k.removesuffix(".pos"): float(v) for k, v in self.leader.get_action().items()}
                with self.lock:
                    for j in JOINTS:
                        m = FOLLOW_STEP_GRIP if j == GRIPPER else FOLLOW_STEP_DEG
                        self.cmd[j] += max(-m, min(m, act[j] - self.cmd[j]))
                    self.arm.goal = dict(self.cmd)
                    self.arm.send(self.cmd)
            except Exception as e:
                print(f"[follow] {e}")
            time.sleep(max(0.0, 1.0 / HZ - (time.perf_counter() - t0)))

    def snapshot(self) -> tuple[dict, dict]:
        """(commanded, real) joint values, rounded."""
        with self.lock:
            cmd = {j: round(v, 2) for j, v in self.cmd.items()}
            real = {j: round(v, 2) for j, v in self.arm.present().items()}
        return cmd, real


def teach_grab(name: str, mirror: Mirror, data: dict) -> None:
    grab: dict = {}
    print(f"Teaching grab '{name}'. Move the LEADER; press Enter to save each step, or type x to cancel.")
    for step, hint in GRAB_STEPS:
        if input(f"  [{step}] {hint}\n  Enter = save, x = cancel: ").strip().lower() == "x":
            print("  Cancelled; nothing saved.")
            return
        cmd, real = mirror.snapshot()
        grab[step] = cmd
        grab.setdefault("_real", {})[step] = real
        print(f"  saved {step}: {fmt(cmd)}")
    xy = input("  Jar position from the website's Teach view, e.g. '13.4 0.6' (Enter = skip): ").split()
    try:
        grab["jar_cm"] = {"x": float(xy[0]), "y": float(xy[1])}
    except (IndexError, ValueError):
        print("  (no jar position saved — add it later for picks at other spots)")
    grab["taught_at"] = time.strftime("%Y-%m-%d %H:%M")
    data["grabs"][name] = grab
    save_data(data)
    print(f"Grab '{name}' saved. Test it with: python worker/pick.py {name} --step")


def main() -> None:
    from lerobot.teleoperators.so_leader import SOLeader, SOLeaderTeleopConfig

    leader = SOLeader(SOLeaderTeleopConfig(port=LEADER_PORT, id=LEADER_ID, calibration_dir=LEADER_CAL_DIR))
    leader.connect(calibrate=False)
    print(f"Leader connected on {LEADER_PORT} (read only).")
    arm = Arm(log_name="teach")
    mirror = None
    try:
        print("Connecting the follower — it will now copy the leader. Keep clear of it.")
        arm.connect()
        mirror = Mirror(leader, arm)
        mirror.thread.start()
        print(__doc__.split("Commands at the prompt:")[1].split("What is saved")[0])
        while True:
            word, _, arg = input("> ").strip().partition(" ")
            arg = arg.strip()
            data = load_data()
            if word == "q":
                break
            elif word == "show":
                cmd, real = mirror.snapshot()
                print(f"  commanded: {fmt(cmd)}\n  real:      {fmt(real)}")
            elif word == "p" and arg:
                cmd, _ = mirror.snapshot()
                data["poses"][arg] = cmd
                save_data(data)
                print(f"  saved pose '{arg}': {fmt(cmd)}")
            elif word == "g" and arg:
                teach_grab(arg, mirror, data)
            elif word == "list":
                for n, p in sorted(data["poses"].items()):
                    print(f"  pose {n}: {fmt(p)}")
                for n, g in sorted(data["grabs"].items()):
                    print(f"  grab {n}: taught {g.get('taught_at', '?')}")
            elif word == "del" and arg:
                hit = data["poses"].pop(arg, None) or data["grabs"].pop(arg, None)
                save_data(data)
                print("  deleted" if hit else "  no such pose or grab")
            else:
                print("  commands: p <name> | g <name> | show | list | del <name> | q")
    except KeyboardInterrupt:
        print()
    finally:
        if mirror is not None:
            mirror.stop.set()
            mirror.thread.join(timeout=1.0)
        arm.park()
        try:
            leader.disconnect()
        except Exception as e:
            print(f"Leader disconnect: {e}")


if __name__ == "__main__":
    main()
