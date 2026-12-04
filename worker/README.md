# worker — SO-101 picking in Python (LeRobot)

The arm-moving side of the control room. Step 1: teach a grab with the leader arm, then replay it from the
Terminal until it picks reliably (target ~8/10 at the taught spot). Later steps connect it to the Lovable
website through Supabase.

## Before you start
- Run on the laptop the arms are plugged into, in the `lerobot` conda env (lerobot 0.7.0).
- Follower and leader powered by their 5 V supplies, USB plugged in. In the web app, press **Disconnect**
  (Chrome holds the USB ports while connected).
- Calibration comes from this repo's `calibration/` folder, so any laptop works without recalibrating.

```bash
conda activate lerobot
cd so101-robot-arm/worker
```

## 0. Or bring a grab over from the web app
In the app: **Setup → Export JSON** (saves `so101-arm-poses.json`). Then:
```bash
python import_app.py ~/Downloads/so101-arm-poses.json            # list poses and grabs in the file
python import_app.py ~/Downloads/so101-arm-poses.json --spot 5   # newest spot-5 grab → 'spot5', plus rest/hand_over
```
The app uses the same joint units as LeRobot, so values carry over as they are. A grab needs a taught Top.

## 1. Teach (leader moves, follower copies it)
```bash
python teach.py
```
- `p rest` with the arm folded in its rest pose; `p hand_over` where it should hand you the jar.
- `g salt` teaches a grab step by step: **top** (high above the spot in front of the jar) → **front**
  (straight down, gripper open to jar width) → **grab** (jar between the jaws) → **close** → **lift**.
- `q` returns the follower to rest and switches its motors off.

Saved to `data/poses.json`: what the follower was commanded, so a replay reproduces the same real pose.

## 2. Pick
```bash
python pick.py salt --dry-run   # print the steps; no arm needed
python pick.py salt --step      # Enter before every step
python pick.py salt             # straight through
```
Pick: rest → top → open (to the Front width) → front → grab → close → lift → top → hand_over.
It then asks "Holding the jar?" (logged to `logs/results.csv`) and puts the jar back, ready for the next try.

Each step prints `reached` or which joint ended how far off, and the full goal/real values go to
`logs/<time>-pick-salt.jsonl`. Nothing refuses or stops on a few degrees off.

**Ctrl+C at any time:** the arm returns slowly to rest, then its motors switch off.

## 3. Pick anywhere
```bash
python pick.py --at 13.8 10.3 --step   # jar x, y in sheet cm, read off the website's Teach camera view
python anyspot.py 13.8 10.3            # just show which grab it would use
```
It replays the taught grab nearest to the jar, turned about the arm's base to face it (only shoulder_pan changes;
nothing is blended). It says how far the jar is from that grab and whether it's nearer to or farther from the base —
the reach isn't adjusted, so teach grabs ~5 cm apart wherever jars will stand. The base position comes from
`python anyspot.py fit <app-export.json>` (fitted from the app's taught grabs) and is saved in `data/poses.json`.

## 4. Take commands from the web app
```bash
cp .env.example .env          # then fill in APP_URL (the published app) and ARM_PASSCODE (same as the app's)
python run.py                 # waits for commands from the app; Ctrl+C = put back / rest / motors off
python run.py --console       # same, but you type: pick 9.6 2.8 salt | put_back | release
```
Commands: **pick** (jar x, y + name, from the app's camera) → the arm picks it and holds it up above its spot;
**put_back** → back where it was, then rest; **release** → opens the gripper where it is (someone takes the jar);
**stop** → halts before the next step. A pick reports held/missed from the gripper (the jar stops the jaws).

App link — two POST endpoints on the app, header `x-arm-passcode: <ARM_PASSCODE>`:
- `/api/arm/poll` body `{busy, holding}` → `{command: {id, action, jar_name, x, y} | null, stop}`
  (records the heartbeat; claims the oldest queued command and marks it running)
- `/api/arm/update` body `{id, status: running|done|failed, step, message, holding}` → `{stop}`
  (`stop` is true while a STOP is pending; the worker then halts before its next step)
