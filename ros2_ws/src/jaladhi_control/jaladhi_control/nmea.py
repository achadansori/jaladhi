"""Sentences of NMEA 0183 between the ATmega2560 and the Jetson (USB serial, 115200 baud). The
checksum shows damaged lines.

$WIMWV,214.0,R,4.4,M,A*hh
    wind: degrees clockwise from the bow, where it comes from; R = relative to the moving vessel;
    speed; M = m/s; A = valid
$SDDPT,37.0,0.1*hh
    depth below the transducer m, transducer below the water line m
"""


def checksum(body):
    c = 0
    for ch in body:
        c ^= ord(ch)
    return f"{c:02X}"


def sentence(*parts):
    body = ",".join(str(p) for p in parts)
    return f"${body}*{checksum(body)}"


def parse(line):
    """Fields of a sentence, or None when it is damaged."""
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return None
    body, given = line[1:].rsplit("*", 1)
    if checksum(body) != given.upper():
        return None
    return body.split(",")
