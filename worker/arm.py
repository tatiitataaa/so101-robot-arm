"""SO-101 follower control for the worker: slow synchronized moves, a log of where each move ended,
and park-at-rest on exit. Uses LeRobot's own SO-101 driver (lerobot 0.7.0, conda env `lerobot`).

Rules (kept deliberately few):
  * every move is a straight line in joint space, all joints arriving together, at a capped speed;
  * a move never refuses or stops because a joint ended a few degrees off: it logs how far off;
  * on exit / Ctrl+C / error the follower drives itself slowly to the saved 'rest' pose, then torque off.
"""

from __future__ import annotations

import json
import os
import signal
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
DATA_FILE = Path(os.environ.get("SO101_DATA", REPO / "worker" / "data" / "poses.json"))
LOG_DIR = REPO / "worker" / "logs"

# macOS names these ports after the adapter boards' serial numbers, so they are the same on every Mac.
FOLLOWER_PORT = os.environ.get("FOLLOWER_PORT", "/dev/tty.usbmodem5B910436491")
LEADER_PORT = os.environ.get("LEADER_PORT", "/dev/tty.usbmodem5B910272241")
FOLLOWER_ID, LEADER_ID = "my_follower", "my_leader"
FOLLOWER_CAL_DIR = REPO / "calibration" / "robots" / "so_follower"
LEADER_CAL_DIR = REPO / "calibration" / "teleoperators" / "so_leader"

ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
GRIPPER = "gripper"  # 0-100 (LeRobot RANGE_0_100); the arm joints are in degrees
JOINTS = ARM + [GRIPPER]

HZ = 30.0
SPEED_DEG_S = 30.0
SLOW_DEG_S = 15.0
GRIP_PCT_S = 50.0
# LeRobot clamp: a goal may be at most this far from where the joint really is (same caps the web app used).
MAX_RELATIVE_TARGET = {"shoulder_pan": 10.0, "shoulder_lift": 20.0, "elbow_flex": 25.0,
                       "wrist_flex": 12.0, "wrist_roll": 10.0, GRIPPER: 30.0}
LEROBOT_P_GAIN = 16  # LeRobot's default; the factory value is 32. Change only with an explicit decision.


# --------------------------------------------------------------------------- taught data
def load_data() -> dict:
    data = json.loads(DATA_FILE.read_text()) if DATA_FILE.exists() else {}
    data.setdefault("poses", {})
    data.setdefault("grabs", {})
    return data


def save_data(data: dict) -> None:
    DATA_FILE.parent.mkdir(parents=True, exist_ok=True)
    DATA_FILE.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")


SHORT = {"shoulder_pan": "pan", "shoulder_lift": "lift", "elbow_flex": "elbow", "wrist_flex": "wrist",
         "wrist_roll": "roll", GRIPPER: "grip"}


def fmt(j: dict) -> str:
    return " ".join(f"{SHORT[k]}={j[k]:+.1f}" for k in JOINTS if k in j)


def misses(present: dict, goal: dict, tol: float = 3.0) -> str:
    """'elbow_flex 5.2° low, …' for joints more than tol off (gripper excluded: it stops on the jar)."""
    out = []
    for j in ARM:
        if j in goal and abs(present[j] - goal[j]) > tol:
            d = present[j] - goal[j]
            out.append(f"{j} {abs(d):.1f}° {'high' if d > 0 else 'low'}")
    return ", ".join(out)


class _NoInterrupt:
    """While parking, Ctrl+C must not abort the slow return to rest (that would drop the arm)."""

    def __enter__(self):
        self._old = signal.getsignal(signal.SIGINT)
        signal.signal(signal.SIGINT, lambda *_: print("\n  ...still returning to rest (unplug power for an emergency stop)"))
        return self

    def __exit__(self, *exc):
        signal.signal(signal.SIGINT, self._old)
        return False


# --------------------------------------------------------------------------- follower
class Arm:
    """The SO-101 follower. Use as a context manager: `with Arm() as arm: ...` always parks on exit."""

    def __init__(self, port: str = FOLLOWER_PORT, p_gain: int = LEROBOT_P_GAIN, log_name: str = "run"):
        from lerobot.robots.so_follower import SOFollower, SOFollowerRobotConfig

        cfg = SOFollowerRobotConfig(port=port, id=FOLLOWER_ID, calibration_dir=FOLLOWER_CAL_DIR,
                                    max_relative_target=MAX_RELATIVE_TARGET, position_p_coefficient=p_gain)
        self.robot = SOFollower(cfg)
        self.io = threading.RLock()  # one serial transaction at a time (teach's follow thread + main thread)
        self.goal: dict[str, float] = {}
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        self.log_path = LOG_DIR / f"{time.strftime('%Y%m%d-%H%M%S')}-{log_name}.jsonl"

    # -- lifecycle
    def connect(self) -> None:
        bus = self.robot.bus
        bus.connect()
        if not bus.is_calibrated:
            bus.disconnect(disable_torque=False)
            raise SystemExit(f"The follower's motors don't match {FOLLOWER_CAL_DIR}/{FOLLOWER_ID}.json — not moving.")
        # LeRobot's configure() turns torque on without syncing the goal; set goal = present first so nothing jumps.
        present = bus.sync_read("Present_Position", num_retry=2)
        bus.sync_write("Goal_Position", present)
        self.robot.configure()
        self.goal = {j: float(present[j]) for j in JOINTS}
        self.log("connected", present=self.goal)

    def __enter__(self) -> "Arm":
        self.connect()
        return self

    def __exit__(self, *exc) -> bool:
        self.park()
        return False

    def park(self) -> None:
        """Slowly to 'rest' (gripper unchanged), then torque off. Ctrl+C is ignored meanwhile."""
        if not self.robot.bus.is_connected:
            return
        rest = load_data()["poses"].get("rest")
        with _NoInterrupt():
            if rest:
                print("Returning to rest before switching the motors off…")
                try:
                    self.move({j: rest[j] for j in ARM}, label="park → rest")
                except Exception as e:
                    print(f"Could not drive to rest ({e}). Support the arm now!")
            else:
                print("No 'rest' pose saved yet — switching motors off where the arm is. Support the arm!")
            try:
                self.robot.disconnect()
                print("Follower motors off.")
            except Exception as e:
                print(f"Follower switch-off failed ({e}).")

    # -- reading / logging
    def present(self) -> dict[str, float]:
        with self.io:
            obs = self.robot.bus.sync_read("Present_Position", num_retry=2)
        return {j: float(obs[j]) for j in JOINTS}

    def log(self, event: str, **kw) -> None:
        with self.log_path.open("a") as f:
            f.write(json.dumps({"t": round(time.time(), 3), "event": event, **kw}) + "\n")

    # -- motion
    def send(self, goal: dict[str, float]) -> None:
        with self.io:
            self.robot.send_action({f"{j}.pos": v for j, v in goal.items()})

    def move(self, target: dict[str, float], speed: float = SPEED_DEG_S, label: str = "move", settle_s: float = 1.0) -> dict:
        """Synchronized straight-line move to `target` (any subset of JOINTS; others keep their goal).
        Returns the present pose. Never refuses: if a joint ends > 3° off, it prints and logs a note."""
        start = dict(self.goal)
        end = {**start, **{j: float(v) for j, v in target.items()}}
        arm_span = max(abs(end[j] - start[j]) for j in ARM)
        grip_span = abs(end[GRIPPER] - start[GRIPPER])
        duration = max(arm_span / speed, grip_span / GRIP_PCT_S, 0.1)
        steps = max(1, int(duration * HZ))
        t0 = time.perf_counter()
        for i in range(1, steps + 1):
            a = i / steps
            self.goal = {j: start[j] + a * (end[j] - start[j]) for j in JOINTS}
            self.send(self.goal)
            time.sleep(max(0.0, t0 + i / HZ - time.perf_counter()))
        # settle: keep sending the final goal until every arm joint is within 1.5°, or settle_s passes
        deadline = time.perf_counter() + settle_s
        present = self.present()
        while time.perf_counter() < deadline and any(abs(present[j] - end[j]) > 1.5 for j in ARM):
            self.send(end)
            time.sleep(1.0 / HZ)
            present = self.present()
        off = misses(present, end)
        print(f"  {label}: {'reached' if not off else 'ended off — ' + off}")
        self.log("move", label=label, goal=end, present=present, seconds=round(time.perf_counter() - t0, 2))
        return present
