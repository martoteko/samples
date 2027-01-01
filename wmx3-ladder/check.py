#!/usr/bin/env python3
"""Runs both applications against the WMX3 Simulation and checks the whole path.

Usage: python3 check.py [WMX3 directory]     (after build.sh or build.ps1; nothing else may use the engine)
"""
import json, os, re, signal, subprocess, sys, tempfile, time, urllib.request
from pathlib import Path

here = Path(__file__).resolve().parent
windows = os.name == "nt"
sdk = sys.argv[1] if len(sys.argv) > 1 else os.environ.get(
    "WMX3_ROOT", r"C:\Program Files\SoftServo\WMX3_37u0" if windows else "/opt/wmx3")
ladder_exe = here / ("target/release/wmx3-ladder.exe" if windows else "target/release/wmx3-ladder")
machine_exe = here / ("build/machine/Release/machine.exe" if windows else "build/machine/machine")
port = 8124
running, killed = [], set()
logs = Path(tempfile.mkdtemp(prefix="wmx3-ladder-"))
program_path = here / "programs/clamp-transfer.json"


def call(path, body=None):
    data = None if body is None else json.dumps(body).encode()
    request = urllib.request.Request(f"http://127.0.0.1:{port}/api/{path}", data, {"X-Ladder": "1"})
    with urllib.request.urlopen(request, timeout=5) as r:
        return json.load(r)


def launch(name, *command):
    log = open(logs / f"{name}.log", "a")
    # On Windows, only a process in its own group can get Ctrl+Break.
    flags = subprocess.CREATE_NEW_PROCESS_GROUP if windows else 0
    return subprocess.Popen(command, stdout=log, stderr=log, env={**os.environ, "WMX3_ROOT": sdk}, creationflags=flags)


def finish(process):
    """Asks for a normal exit."""
    process.send_signal(signal.CTRL_BREAK_EVENT if windows else signal.SIGTERM)
    return process.wait(20)


def kill(process):
    killed.add(process)
    process.kill()
    process.wait()


def ladder(path=program_path):
    return launch("ladder", ladder_exe, "run", path, "--sim",
                  here / "programs/clamp-transfer.sim.json", "--port", str(port))


def machine(*options):
    return launch("machine", machine_exe, *options, sdk)


def variant(tag, value):
    """The same program with another constant for its first MOV to the tag."""
    program = json.loads(program_path.read_text(encoding="utf-8"))
    move = next(o for r in program["rungs"] for o in r["then"] if o["op"] == "mov" and o["to"] == tag)
    move["from"] = value
    path = logs / f"{tag}-{value}.json"
    path.write_text(json.dumps(program), encoding="utf-8")
    return path


def bit(tag):
    return call("state")["values"][tag]["bit"]


def number(tag):
    return call("state")["values"][tag]["int"]


def brief():
    s = call("state")
    on = [f"{k}={v['int'] or 'on'}" for k, v in s["values"].items() if v["bit"] or v["int"]]
    return f"{s['state']} {' '.join(on)}"


def until(what, test, seconds=8):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            if test():
                return
        except OSError:
            pass  # The server is not up yet.
        if any(p.poll() not in (None, 0) for p in running if p not in killed):
            raise AssertionError(f"{what}: an application ended, see {logs}")
        time.sleep(0.005)
    raise AssertionError(f"{what}: not within {seconds} s. {brief()}")


def turn(tag, on):
    call("input", {"tag": tag, "on": on})


def press(tag):
    turn(tag, True)
    time.sleep(0.1)
    turn(tag, False)


def start_part():
    turn("PART", True)
    press("START")


def finish_part(count):
    until("part finished", lambda: bit("STEP_REMOVE"))
    assert number("COUNT") == count, number("COUNT")
    until("back at 0", lambda: number("POSITION") == 0 and not bit("CLAMP"))
    turn("PART", False)
    until("ready for the next part", lambda: not bit("STEP_REMOVE"))


def still():
    before = number("POSITION")
    time.sleep(0.3)
    return number("POSITION") == before


def passed(text):
    print("PASS", text, flush=True)


try:
    l = ladder(); running.append(l)
    until("server", lambda: call("state")["state"]["state"] in ("waiting", "running"))
    time.sleep(0.5)
    print("     before communication:", call("state")["state"])
    m = machine(); running.append(m)
    until("machine ready", lambda: bit("PEER_OK") and bit("READY"), 30)
    passed("the ladder finds the machine application")

    start_part()
    until("axis moving", lambda: 0 < number("POSITION") < 1000)
    assert bit("CLAMP") and bit("LAMP_RUN")
    until("at the work position", lambda: bit("STEP_WORK"))
    assert number("POSITION") == 1000, number("POSITION")
    finish_part(1)
    passed("one part: clamp, move to 1000, work, move to 0")

    turn("PART", True)
    until("moving", lambda: number("POSITION") > 200)
    turn("STOP_OK", False)
    until("stopped", lambda: not bit("RUN") and not bit("BUSY"))
    at = number("POSITION")
    assert 0 < at < 1000 and still() and bit("CLAMP"), at
    turn("STOP_OK", True)
    assert still(), "moved without START"
    press("START")
    finish_part(2)
    passed(f"stop button: stopped at {at}, resumed by START only")

    call("preset", {"tag": "T_WORK", "value": 1500})
    turn("PART", True)
    until("work", lambda: bit("STEP_WORK"))
    begin = time.monotonic()
    until("work done", lambda: bit("STEP_BACK"))
    took = time.monotonic() - begin
    assert 1.4 < took < 1.7, took
    finish_part(3)
    passed(f"preset changed while running: work took {took:.2f} s")

    turn("CLAMPED", False)
    turn("PART", True)
    until("clamping", lambda: bit("STEP_CLAMP"))
    time.sleep(0.5)
    program = call("program")
    def ids(node):
        return sum((ids(n) for n in node.get("all", node.get("any", []))), []) if "id" not in node else [node]
    contacts = {c["id"]: c for r in program["rungs"] for c in ids(r["when"])}
    (why,) = call("why?tag=T_SETTLE")
    assert [[contacts[i]["tag"] for i in way] for way in why["ways"]] == [["CLAMPED"]], why
    until("alarm", lambda: bit("ALARM"), 4)
    until("RUN off in the next scan", lambda: not bit("RUN"), 1)
    assert number("POSITION") == 0
    turn("CLAMPED", None)
    press("RESET")
    until("alarm cleared", lambda: not bit("ALARM"))
    press("START")
    finish_part(4)
    passed("clamp sensor failure: explained as CLAMPED, alarm, recovered")

    turn("PART", True)
    until("moving", lambda: number("POSITION") > 200)
    kill(l)
    time.sleep(1)
    l = ladder(); running.append(l)
    until("machine fault", lambda: bit("PEER_OK") and bit("MACHINE_ERROR"))
    at = number("POSITION")
    assert number("ERROR_CODE") == -3 and 0 < at < 1000 and still(), at
    press("RESET")
    until("reset", lambda: bit("READY") and not bit("ALARM"))
    assert still() and not bit("RUN")
    start_part()
    finish_part(1)
    passed(f"ladder killed while moving: axis stopped at {at}, no restart by itself")

    kill(l)
    l = ladder(variant("SPEED", 200)); running.append(l)
    until("slow ladder", lambda: bit("PEER_OK") and bit("READY"))
    start_part()
    until("moving", lambda: number("POSITION") > 100)
    at = number("POSITION")
    kill(m)
    begin = time.monotonic()
    until("ladder notices", lambda: not bit("RUN"), 3)
    noticed = time.monotonic() - begin
    time.sleep(2)
    m = machine("--take-over"); running.append(m)
    until("machine again", lambda: bit("PEER_OK") and bit("READY"), 30)
    left = re.search(r"left at ([\d.]+), (\w+)", (logs / "machine.log").read_text(encoding="utf-8"))
    assert left and left[2] == "idle" and at < float(left[1]) < 600, left
    assert still() and not bit("RUN")
    passed(f"machine application killed at {at}, speed 200: the ladder noticed in {noticed:.2f} s, "
           f"the engine stopped the axis at {float(left[1]):.0f}")
    kill(l)

    l = ladder(variant("TARGET", 5000)); running.append(l)
    until("machine ready", lambda: bit("PEER_OK") and bit("READY"), 30)
    start_part()
    until("refused", lambda: bit("ALARM"))
    assert number("ERROR_CODE") == -1 and number("POSITION") == 0
    passed("target 5000 refused by the C++ side")

    assert finish(m) == 0
    until("PEER_OK off", lambda: not bit("PEER_OK"), 2)
    s = call("state")
    assert finish(l) == 0
    passed("normal exit of both")
    print(f"     scans {s['scans']}, longest scan {s['max_scan_us']} us, longest interval {s['max_gap_us']} us")
finally:
    for p in running:
        if p.poll() is None:
            try:
                finish(p)  # The machine application stops the axis and communication.
            except subprocess.TimeoutExpired:
                p.kill()
    print("Logs:", logs)
