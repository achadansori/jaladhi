#!/usr/bin/env python3
"""Compiles the sketch of the ATmega2560 for this computer and checks its lines with the reader
that runs on the Jetson.
"""

import pathlib
import subprocess
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "ros2_ws" / "src" / "jaladhi_control"))
from jaladhi_control.nmea import parse  # noqa: E402

with tempfile.TemporaryDirectory() as d:
    exe = f"{d}/fake_board"
    subprocess.run(
        ["g++", "-std=c++17", "-Wall", "-Wextra", "-o", exe, str(HERE / "fake_board.cpp")],
        check=True,
    )

    def run(*a):
        return subprocess.run(
            [exe, *a], check=True, capture_output=True, text=True
        ).stdout.splitlines()

    lines = run()
    fields = [parse(q) for q in lines[:-1]]
    assert None not in fields, "checksum"
    wind, depth = [f for f in fields if f[0] == "WIMWV"], [f for f in fields if f[0] == "SDDPT"]
    assert len(wind) >= 36 and len(depth) >= 36, (len(wind), len(depth))  # 20 s, two a second
    assert (
        wind[-1] == ["WIMWV", "225.0", "R", "4.4", "M", "A"]
        and depth[-1] == ["SDDPT", "36.94", "0.14"]
    )
    print(f"good cable: {len(wind)} wind lines, {len(depth)} depth lines, all correct")

    fields = [parse(q) for q in run("0.01")[:-1]]
    good = {tuple(f) for f in fields if f}
    assert good == {tuple(wind[-1]), tuple(depth[-1])} and None not in fields, good
    print(f"1 % of the bytes damaged: {len(fields)} lines, no wrong value")

    out = run("0", "address")
    assert out[-1] == "address of the direction sensor: 2"
    assert any(q.startswith("address sent") for q in out)
    print("Modbus address of the direction sensor changed from 1 to 2")
