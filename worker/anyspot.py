"""Grab a jar anywhere by reusing the nearest taught grab — no arm-model math.

The taught grab whose jar was nearest (on the sheet) is replayed, turned about the base to face the new jar
(shoulder_pan + the bearing difference; nothing else changes). Small turns stay within the grab's tolerance even
though the base position is only approximate, so teach grabs ~5 cm apart wherever jars will stand.
Blending grabs was tried and dropped: it missed a sideways jar that the nearest taught grab then picked.

Needs: taught grabs with `jar_cm`, and the base position on the sheet (`python anyspot.py fit <export.json>`).
    python anyspot.py fit /path/to/app-export.json   # locate the base from the app's taught grabs
    python anyspot.py 15 10                          # show the grab it would use for a jar at x 15, y 10
"""

from __future__ import annotations

import json
import math
import sys

from arm import fmt, load_data, save_data

STEPS = ("top", "front", "grab", "close", "lift")


def wrap(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def bearing(base: dict, x: float, y: float) -> float:
    return math.degrees(math.atan2(y - base["y"], x - base["x"]))


def reach(base: dict, x: float, y: float) -> float:
    return math.hypot(x - base["x"], y - base["y"])


def fit_base(points: list[tuple[float, float, float]]) -> dict:
    """points = [(jar x, jar y, shoulder_pan)]. Grid search for the base (x, y) and pan direction that make
    every grab's pan = sign·bearing + offset. Returns {x, y, sign, rms_deg}."""
    best = None
    for sign in (1, -1):
        for i in range(-60, 141):  # base x from -30 to 70 cm, every 0.5 cm
            bx = i * 0.5
            for k in range(-160, 201):  # base y from -80 to 100 cm
                by = k * 0.5
                d = [wrap(p - sign * math.degrees(math.atan2(y - by, x - bx))) for x, y, p in points]
                c = math.degrees(math.atan2(sum(math.sin(math.radians(v)) for v in d), sum(math.cos(math.radians(v)) for v in d)))
                rms = math.sqrt(sum(wrap(v - c) ** 2 for v in d) / len(d))
                if best is None or rms < best["rms_deg"]:
                    best = {"x": bx, "y": by, "sign": sign, "rms_deg": round(rms, 2)}
    return best


def turned(grab: dict, dpan: float) -> dict:
    """The taught grab turned about the base by dpan degrees (only shoulder_pan changes)."""
    return {s: {**grab[s], "shoulder_pan": grab[s]["shoulder_pan"] + dpan} for s in STEPS}


NEAR_CM = 5.0  # farther than this from every taught grab: still tries, but says so


def grab_at(data: dict, x: float, y: float) -> tuple[dict, str]:
    """The taught grab nearest to the jar (on the sheet), turned to face it. Nothing is blended."""
    base = data.get("base")
    if not base:
        raise SystemExit("The base position isn't known yet — run: python anyspot.py fit <app-export.json>")
    taught = [(n, g) for n, g in data["grabs"].items() if g.get("jar_cm")]
    if not taught:
        raise SystemExit("No taught grab has a jar position (jar_cm).")
    name, g = min(taught, key=lambda t: math.hypot(x - t[1]["jar_cm"]["x"], y - t[1]["jar_cm"]["y"]))
    jx, jy = g["jar_cm"]["x"], g["jar_cm"]["y"]
    away = math.hypot(x - jx, y - jy)
    dpan = base["sign"] * wrap(bearing(base, x, y) - bearing(base, jx, jy))
    dr = reach(base, x, y) - reach(base, jx, jy)
    note = f"used {name} ({away:.1f} cm away), turned {dpan:+.1f}°"
    if abs(dr) >= 1.0:
        note += f"; jar is ~{abs(dr):.1f} cm {'farther from' if dr > 0 else 'nearer to'} the base (not adjusted)"
    if away > NEAR_CM:
        note += f" — more than {NEAR_CM:g} cm from any taught grab; teach one near here if it misses"
    return turned(g, dpan), note


def main() -> None:
    data = load_data()
    if len(sys.argv) >= 3 and sys.argv[1] == "fit":
        app = json.loads(open(sys.argv[2]).read())
        pts = [(g["jar"]["x"], g["jar"]["y"], g["grab"]["shoulder_pan"]) for g in app.get("grabs", []) if g.get("jar")]
        base = fit_base(pts)
        base["from"] = f"{len(pts)} app-taught grabs"
        data["base"] = base
        save_data(data)
        print(f"Base at x {base['x']}, y {base['y']} cm (pan sign {base['sign']}); grabs fit within {base['rms_deg']}° rms")
        for n, g in data["grabs"].items():
            if g.get("jar_cm"):
                print(f"  {n}: reach {reach(base, g['jar_cm']['x'], g['jar_cm']['y']):.1f} cm")
        return
    if len(sys.argv) == 3:
        g, note = grab_at(data, float(sys.argv[1]), float(sys.argv[2]))
        print(note)
        for s in STEPS:
            print(f"  {s:6s} {fmt(g[s])}")
        return
    print(__doc__)


if __name__ == "__main__":
    main()
