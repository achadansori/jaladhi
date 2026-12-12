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
    exe = f"{d}/uji"
    subprocess.run(
        ["g++", "-std=c++17", "-Wall", "-Wextra", "-o", exe, str(HERE / "uji.cpp")], check=True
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
    print(f"kabel baik: {len(wind)} baris angin, {len(depth)} baris kedalaman, isi benar")

    fields = [parse(q) for q in run("0.01")[:-1]]
    good = {tuple(f) for f in fields if f}
    assert good == {tuple(wind[-1]), tuple(depth[-1])} and None not in fields, good
    print(f"1 % byte rusak: {len(fields)} baris, tidak ada nilai yang salah")

    out = run("0", "alamat")
    assert out[-1] == "alamat sensor arah 2" and any(q.startswith("alamat dikirim") for q in out)
    print("alamat Modbus sensor arah berhasil diganti dari 1 ke 2")
