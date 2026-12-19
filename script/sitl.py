"""Flies scenarios with the headless simulator, src/sim/sitl.cpp.

    pio run -e wing-sitl -e multi-sitl
    python3 script/sitl.py                                # all in sitl/scenarios
    python3 script/sitl.py scenario.json --craft <dir>    # on another craft
    python3 script/sitl.py --live --craft sitl/craft/wing # for the configurator

--live runs the craft's firmware in real time until interrupted, at rest and
disarmed, with its configurator port at ws://localhost:3000/websocket: the
"Simulator" connection of a configurator development build ("npm run dev"), or
"--port sim" for its fc.mjs.

A scenario is a JSON file. "craft" names a directory with the airframe.json it
flies and, unless the default profile is meant, an exported profile.yaml;
"mission" names an exported mission. Both are relative to the scenario.
"origin" ([latitude, longitude]) is where north 0, east 0 is, the first
waypoint by default. Each of its "steps" may have, carried out in this order:

  boot: true      power up; otherwise the first step that needs it does
  set             switches (arm, level, rth, mission, gps, rx and the vehicle's
                  own), sticks (roll, pitch, yaw -1..1, throttle 0..1),
                  wind_north, wind_east and gust (m/s), cell_voltage,
                  gyro_bias_roll and so on (deg/s; from before boot,
                  calibration removes it), hold_pitch (wing, deg nose-up in the
                  hand), climb_to (multirotor, m; a pilot holds that height
                  until throttle is set)
  throw           wing: hand launch pushing "up" and "forward" (g) for
                  "duration_ms", the nose swinging down at up to "swing"
                  (deg/s); "motor_delay_ms" holds the motor at idle after
  mark: true      restart lowest, highest, slowest, bank, nose_down and wander
  wait            seconds
  until           one value and its bound, to reach within "timeout" seconds
  expect          values and their bounds, { "min": n, "max": n } or a number

Values are those listed in sim_value() of the runner. Exits 0 when every
scenario passed, 1 when one failed and 2 for invalid input.
"""

import argparse
import json
import math
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import cbor2
import yaml

ROOT = Path(__file__).resolve().parent.parent
FORMAT_VERSION = 1
COORD_SCALE = 1e7  # gps_coord_t units per degree
SPEED_SCALE = 10  # mission_waypoint_t speed units per m/s
STEP_KEYS = {"boot", "set", "throw", "mark", "wait", "until", "timeout", "expect"}
THROW_KEYS = {"duration_ms", "up", "forward", "swing", "motor_delay_ms"}


class InputError(Exception):
    pass


def single(value):
    # The firmware decodes no doubles; canonical CBOR keeps these at 32 bits.
    if isinstance(value, float):
        return struct.unpack("f", struct.pack("f", value))[0]
    if isinstance(value, dict):
        return {k: single(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [single(v) for v in value]
    return value


def number(value, what):
    if isinstance(value, (bool, int, float)) and math.isfinite(value):
        return float(value)
    raise InputError(f"{what} must be a number or true/false")


def bounds(bound, what):
    if not isinstance(bound, dict):
        return [("equals", number(bound, what))]
    if not bound or not bound.keys() <= {"min", "max"}:
        raise InputError(f'{what} needs a number, "min" or "max"')
    return [(key, number(value, f"{what} {key}")) for key, value in bound.items()]


def check_keys(entry, known, what):
    for key in entry:
        if key not in known:
            raise InputError(f'{what} has unknown "{key}"')


def step_actions(step, index):
    """A step as the runner's [step, action, name, bound, value, timeout]."""
    at = f"step {index}"
    check_keys(step, STEP_KEYS, at)
    actions = []

    def add(action, name="", bound="", value=0.0, timeout=0.0):
        actions.append([index, action, name, bound, value, timeout])

    if step.get("boot"):
        add("boot")
    for name, value in step.get("set", {}).items():
        add("set", name, value=number(value, f"{at}: {name}"))
    if "throw" in step:
        throw = step["throw"]
        check_keys(throw, THROW_KEYS, f"{at}: throw")
        if not throw.get("duration_ms") or not (throw.get("up") or throw.get("forward")):
            raise InputError(f"{at}: throw needs duration_ms and up or forward")
        values = {key: number(throw.get(key, 0), f"{at}: {key}") for key in THROW_KEYS}
        add("set", "throw_up", value=values["up"])
        add("set", "throw_forward", value=values["forward"])
        add("set", "throw_swing", value=values["swing"])
        add("set", "throw_ms", value=values["duration_ms"])
        add("throw", value=values["motor_delay_ms"])
    if step.get("mark"):
        add("mark")
    if "wait" in step:
        add("wait", value=number(step["wait"], f"{at}: wait"))
    if "until" in step:
        until = [(name, *b) for name, bound in step["until"].items() for b in bounds(bound, f"{at}: {name}")]
        if len(until) != 1:
            raise InputError(f"{at}: until takes one bound")
        add("until", *until[0], timeout=number(step.get("timeout"), f"{at}: timeout"))
    for name, bound in step.get("expect", {}).items():
        for b in bounds(bound, f"{at}: {name}"):
            add("expect", name, *b)
    return actions


def read_json(path, kind):
    data = json.loads(path.read_text())
    if not isinstance(data, dict) or data.get("format") != f"quicksilver-{kind}":
        raise InputError(f"{path} is not a {kind} file")
    if data.get("version", 0) > FORMAT_VERSION:
        raise InputError(f"{path} is from a newer version")
    return data


def encode_scenario(scenario):
    origin = [round(number(v, "origin") * COORD_SCALE) for v in scenario.get("origin", [0, 0])]
    steps = scenario["steps"]
    return [origin] + [action for i, step in enumerate(steps) for action in step_actions(step, i + 1)]


def encode_mission(mission):
    """As missionFromFile() in the configurator reads it."""
    return {
        "end_action": int(mission.get("end_action", 0)),
        "waypoints": [
            {
                "lat": round(wp["lat"] * COORD_SCALE),
                "lon": round(wp["lon"] * COORD_SCALE),
                "alt": round(wp["alt"]),
                "speed": round(wp.get("speed", 0) * SPEED_SCALE),
                "type": int(wp["type"]),
                "hold": round(wp.get("hold", 0)),
                "arc": round(wp.get("arc", 0)),
            }
            for wp in mission["waypoints"]
        ],
    }


def read_profile(path):
    profile = yaml.safe_load(path.read_text())
    # No receiver to bind, and the export stores its bytes as base64.
    profile.get("receiver", {}).pop("bind", None)
    return profile


def run(craft, inputs, extra=()):
    """Runs the craft's simulator on these and its own inputs."""
    airframe = read_json(craft / "airframe.json", "airframe")
    program = ROOT / ".pio" / "build" / f"{airframe['vehicle']}-sitl" / "program"
    if not program.exists():
        raise InputError(f"build {airframe['vehicle']}-sitl first")
    inputs = {**inputs, "airframe": airframe["parameters"]}
    if (craft / "profile.yaml").exists():
        inputs["profile"] = read_profile(craft / "profile.yaml")

    with tempfile.TemporaryDirectory(prefix="quicksilver-sitl-") as directory:
        args = [str(program), *extra]
        for name, data in inputs.items():
            file = Path(directory) / name
            file.write_bytes(cbor2.dumps(single(data), canonical=True))
            args += [f"--{name}", str(file)]
        with subprocess.Popen(args) as process:
            try:
                status = process.wait()
            except KeyboardInterrupt:  # the program got it too, and cleans up
                status = process.wait()
    if status < 0:
        raise InputError(f"{program} died with signal {-status}")
    return status


def fly(path, craft=None, log=None):
    scenario = read_json(path, "scenario")
    if craft is None:
        if "craft" not in scenario:
            raise InputError(f'{path} names no "craft"')
        craft = path.parent / scenario["craft"]
    inputs = {"scenario": encode_scenario(scenario)}
    if "mission" in scenario:
        inputs["mission"] = encode_mission(read_json(path.parent / scenario["mission"], "mission"))
    return run(craft, inputs, ("--log", str(log)) if log else ())


def attempt(action, *args):
    try:
        return action(*args)
    except (InputError, OSError, KeyError, ValueError, yaml.YAMLError) as error:
        print(f"error: {error!r}" if isinstance(error, KeyError) else f"error: {error}", file=sys.stderr)
        return 2


def main():
    parser = argparse.ArgumentParser(description="Fly scenarios with the simulator, or run it live.")
    parser.add_argument("scenarios", nargs="*", type=Path, help="default: all in sitl/scenarios")
    parser.add_argument("--craft", type=Path, help="directory of the craft, instead of the scenario's")
    parser.add_argument("--log", type=Path, help='blackbox recording; "fc.mjs sim-log" exports it')
    parser.add_argument("--live", action="store_true", help="run --craft in real time for the configurator")
    args = parser.parse_args()
    if args.live:
        if args.scenarios or args.log or not args.craft:
            parser.error("--live takes a --craft and nothing else")
        return attempt(run, args.craft, {})
    scenarios = args.scenarios or sorted((ROOT / "sitl" / "scenarios").glob("*.json"))
    if args.log and len(scenarios) != 1:
        parser.error("--log takes a single scenario")

    worst = 0
    for path in scenarios:
        print(path, flush=True)
        worst = max(worst, attempt(fly, path, args.craft, args.log))
    return worst


if __name__ == "__main__":
    sys.exit(main())
