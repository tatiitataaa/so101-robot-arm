"""Carry out commands from the web app on the follower. Runs on the laptop the arm is plugged into.

    python worker/run.py              # app mode: polls the web app (needs worker/.env: APP_URL, ARM_PASSCODE)
    python worker/run.py --console    # no app: type the commands here (for testing)

Commands
  pick X Y [name]  pick the jar at sheet x, y (cm) and hold it up above its spot
  put_back         put the held jar back where it was picked, then rest
  release          open the gripper where it is (someone takes the jar), then rest
  stop             (app only) halt after the current step and stay where the arm is
Whether a pick held is read from the gripper: the jar stops the jaws; a miss closes them all the way.
Ctrl+C: puts a held jar back, returns to rest and switches the motors off.
"""

from __future__ import annotations

import argparse
import json
import os
import time
import urllib.error
import urllib.request
from pathlib import Path

from anyspot import grab_at
from arm import GRIPPER, LEROBOT_P_GAIN, SPEED_DEG_S, Arm, _NoInterrupt, load_data
from pick import arm_of, is_held, pick_steps, put_back_steps, record_result

ENV_FILE = Path(__file__).resolve().parent / ".env"
POLL_S = 1.0


def load_env() -> None:
    if ENV_FILE.exists():
        for line in ENV_FILE.read_text().splitlines():
            k, _, v = line.strip().partition("=")
            if k and not k.startswith("#"):
                os.environ.setdefault(k.strip(), v.strip().strip('"'))


class Stopped(Exception):
    pass


class AppLink:
    """The web app's two worker endpoints (see README: "App link")."""

    def __init__(self, url: str, passcode: str):
        self.url, self.passcode = url.rstrip("/"), passcode

    def _post(self, path: str, body: dict) -> dict:
        req = urllib.request.Request(f"{self.url}{path}", data=json.dumps(body).encode(), method="POST",
                                     headers={"content-type": "application/json", "x-arm-passcode": self.passcode,
                                              "user-agent": "so101-worker/1.0"})  # the site's firewall blocks Python-urllib
        with urllib.request.urlopen(req, timeout=10) as r:
            return json.loads(r.read() or b"{}")

    def poll(self, state: dict) -> dict:
        return self._post("/api/arm/poll", state)

    def update(self, **kw) -> dict:
        try:
            return self._post("/api/arm/update", kw)
        except (urllib.error.URLError, TimeoutError, ValueError) as e:
            print(f"  (couldn't report to the app: {e})")
            return {}


class ConsoleLink:
    """Same interface as AppLink, but commands are typed in this terminal."""

    def poll(self, state: dict) -> dict:
        held = f" (holding {state['holding']['name']})" if state.get("holding") else ""
        words = input(f"command{held} — pick X Y [name] | put_back | release | quit: ").split()
        if not words:
            return {}
        if words[0] == "quit":
            raise KeyboardInterrupt
        cmd = {"id": f"console-{int(time.time())}", "action": words[0]}
        if words[0] == "pick":
            if len(words) < 3:
                print("  usage: pick X Y [name]")
                return {}
            cmd.update(x=float(words[1]), y=float(words[2]), jar_name=" ".join(words[3:]) or "jar")
        return {"command": cmd}

    def update(self, **kw) -> dict:
        if kw.get("status") in ("done", "failed"):
            print(f"  → {kw['status']}: {kw.get('message', '')}")
        return {}


class Worker:
    def __init__(self, arm: Arm, link):
        self.arm, self.link = arm, link
        self.holding: dict | None = None  # {"name", "x", "y", "grab"}

    def state(self) -> dict:
        h = self.holding
        return {"busy": False, "holding": {k: h[k] for k in ("name", "x", "y")} if h else None}

    def steps(self, cmd_id: str, steps: list) -> None:
        for i, (label, target, speed) in enumerate(steps, 1):
            if self.link.update(id=cmd_id, status="running", step=f"{i}/{len(steps)} {label}",
                                holding=self.state()["holding"]).get("stop"):
                raise Stopped(label)
            self.arm.move(target, speed=speed, label=f"[{i}/{len(steps)}] {label}")

    def handle(self, cmd: dict) -> tuple[str, str]:
        """Returns (status, message) for the app."""
        action, cid, data = cmd.get("action"), cmd["id"], load_data()
        rest = [("rest", arm_of(data["poses"]["rest"]), SPEED_DEG_S)] if "rest" in data["poses"] else []
        if action == "pick":
            if self.holding:
                return "failed", f"Already holding the {self.holding['name']} — say 'put it back' or 'release' first."
            name, x, y = cmd.get("jar_name") or "jar", float(cmd["x"]), float(cmd["y"])
            grab, note = grab_at(data, x, y)
            print(f"Pick {name} at x {x:g}, y {y:g}: {note}")
            self.steps(cid, pick_steps(grab, data["poses"]))
            held = is_held(self.arm.present(), grab)
            record_result(f"app:{name}@{x:g},{y:g}", "held" if held else "missed", LEROBOT_P_GAIN)
            if held:
                self.holding = {"name": name, "x": x, "y": y, "grab": grab}
                return "done", f"Holding the {name}. Say 'put it back' or 'release'."
            self.steps(cid, rest)
            return "failed", f"Missed the {name} (the gripper closed all the way). Check where it stands and try again."
        if action == "put_back":
            if not self.holding:
                return "failed", "Not holding a jar."
            name = self.holding["name"]
            self.steps(cid, put_back_steps(self.holding["grab"], data["poses"]))
            self.holding = None
            return "done", f"Put the {name} back."
        if action == "release":
            name = self.holding["name"] if self.holding else "gripper"
            grip = self.holding["grab"]["grab"][GRIPPER] if self.holding else 50.0
            self.steps(cid, [("open the gripper", {GRIPPER: grip}, SPEED_DEG_S)])
            self.holding = None
            time.sleep(3.0)  # time to take the jar before the arm moves
            self.steps(cid, rest)
            return "done", f"Released the {name}."
        if action == "stop":
            return "done", "Nothing was moving."
        return "failed", f"Unknown command '{action}'."

    def loop(self) -> None:
        offline_since = None
        while True:
            try:
                r = self.link.poll(self.state())
                if offline_since:
                    print("App reachable again.")
                    offline_since = None
            except (urllib.error.URLError, TimeoutError, ValueError) as e:
                if not offline_since:
                    print(f"Can't reach the app ({e}); retrying…")
                    offline_since = time.time()
                time.sleep(3.0)
                continue
            cmd = r.get("command")
            if not cmd:
                time.sleep(POLL_S if isinstance(self.link, AppLink) else 0)
                continue
            print(f"\n== {cmd.get('action')} {cmd.get('jar_name') or ''}".rstrip())
            try:
                status, msg = self.handle(cmd)
            except Stopped as s:
                status, msg = "failed", f"Stopped before '{s}'. The arm is holding still where it is."
            except Exception as e:
                status, msg = "failed", f"Worker error: {e}"
            print(f"  {status}: {msg}")
            self.link.update(id=cmd["id"], status=status, message=msg, holding=self.state()["holding"])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--console", action="store_true", help="type commands here instead of polling the app")
    args = ap.parse_args()
    load_env()
    if args.console:
        link = ConsoleLink()
    else:
        url, code = os.environ.get("APP_URL"), os.environ.get("ARM_PASSCODE")
        if not url or not code:
            raise SystemExit(f"Set APP_URL and ARM_PASSCODE in {ENV_FILE} (copy .env.example), or use --console.")
        link = AppLink(url, code)
    print("Connecting the follower. Keep clear of the arm. Ctrl+C = put back / rest, motors off.")
    with Arm(log_name="run") as arm:
        w = Worker(arm, link)
        try:
            print("Ready." if args.console else f"Waiting for commands from {link.url} …")
            w.loop()
        except KeyboardInterrupt:
            print()
        finally:
            if w.holding:
                print(f"Holding the {w.holding['name']} — putting it back before switching off.")
                with _NoInterrupt():
                    for label, target, speed in put_back_steps(w.holding["grab"], {}):
                        arm.move(target, speed=speed, label=label)


if __name__ == "__main__":
    main()
