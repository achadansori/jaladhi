"""Traffic scenarios, used by the Gazebo runs and by the fast test. Jaladhi starts at 0, 0 and
sails east at 1.5 m/s unless the route says otherwise.

Each scenario: label, sea state, route (x, y in m), other vessels, the COLREG rule it is about and
the vessel that rule concerns.
"""

import math

EAST, NORTH, WEST, SOUTH = 0.0, math.pi / 2, math.pi, -math.pi / 2


def _paper():
    """Course of Table IV of the paper, four times as large because the boat here is 11.5 m long
    and Jaladhi twice as big.
    """
    lat0, lon0 = -7.6832962, 113.2482636

    # m per degree at 7.68 S
    def m(lat, lon):
        return (4 * (lon - lon0) * 110331, 4 * (lat - lat0) * 110583)

    wp2 = m(-7.6832656, 113.2481244)
    wp3 = m(-7.6832735, 113.2480698)
    boat = m(-7.6832650, 113.2481183)
    buoy = m(-7.6832777, 113.2482329)
    a = math.atan2(wp2[1], wp2[0])
    return dict(
        label="Lintasan paper, ukuran 4 kali: pelampung dan perahu diam",
        sea="selat_tenang",
        start=(0, 0, a),
        route=[wp2, wp3],
        rule="diam",
        about=["perahu"],
        crafts=[
            dict(name="pelampung", model="pelampung_tambat", x=buoy[0], y=buoy[1], yaw=0),
            dict(name="perahu", model="perahu", x=boat[0], y=boat[1], yaw=a + 1.2),
        ],
    )


SCENARIOS = {
    "paper": _paper(),
    "berhadapan": dict(
        label="Aturan 14: perahu datang dari depan",
        sea="selat_tenang",
        route=[(230, 0)],
        rule="berhadapan",
        about=["perahu"],
        crafts=[
            dict(
                name="perahu", model="perahu", x=190, y=3, yaw=WEST, speed=2.0,
                route=[(-200, 3, 2.0)],
            )
        ],
    ),
    "silang_kanan": dict(
        label="Aturan 15: perahu memotong dari kanan",
        sea="selat_tenang",
        route=[(200, 0)],
        rule="silang kanan",
        about=["perahu"],
        crafts=[
            dict(
                name="perahu", model="perahu", x=78, y=-104, yaw=NORTH, speed=2.0,
                route=[(78, 300, 2.0)],
            )
        ],
    ),
    "silang_kiri_patuh": dict(
        label="Aturan 17: perahu dari kiri memberi jalan",
        sea="selat_tenang",
        route=[(200, 0)],
        rule="silang kiri",
        about=["perahu"],
        crafts=[
            dict(
                name="perahu",
                model="perahu",
                x=78,
                y=114,
                yaw=SOUTH,
                speed=2.2,
                route=[(78, 66, 2.2), (40, 0, 2.2), (36, -200, 2.2)],
            )
        ],
    ),
    "silang_kiri_bandel": dict(
        label="Aturan 17b: perahu dari kiri tidak memberi jalan",
        sea="selat_tenang",
        route=[(200, 0)],
        rule="silang kiri",
        about=["perahu"],
        crafts=[
            dict(
                name="perahu", model="perahu", x=78, y=114, yaw=SOUTH, speed=2.2,
                route=[(78, -300, 2.2)],
            )
        ],
    ),
    "menyusul": dict(
        label="Aturan 13: menyusul jukung yang pelan",
        sea="selat_tenang",
        route=[(200, 0)],
        rule="menyusul",
        about=["jukung"],
        crafts=[
            dict(
                name="jukung", model="jukung", x=45, y=0.5, yaw=EAST, speed=0.6,
                route=[(400, 0.5, 0.6)],
            )
        ],
    ),
    "disusul": dict(
        label="Aturan 13 dan 17: disusul kapal tunda yang memberi ruang",
        sea="selat_tenang",
        route=[(200, 0)],
        rule="disusul",
        about=["tunda"],
        crafts=[
            dict(
                name="tunda",
                model="tunda",
                x=-110,
                y=-2,
                yaw=EAST,
                speed=3.2,
                route=[(-75, -2, 3.2), (-10, 24, 3.2), (150, 26, 3.2), (400, 26, 3.2)],
            )
        ],
    ),
    "survei": dict(
        label="Survei bolak-balik dekat anjungan dengan lalu lintas ramai",
        sea="selat_ombak",
        route=[(150, 0), (150, 25), (0, 25), (0, 50), (150, 50)],
        rule="gabungan",
        about=["perahu1", "perahu2", "tunda", "jukung"],
        chart=[dict(name="anjungan", x=75, y=110, radius=22)],
        crafts=[
            dict(name="anjungan", model="anjungan", x=75, y=110, yaw=0.3),
            dict(
                name="perahu1",
                model="perahu",
                x=105,
                y=-115,
                yaw=NORTH,
                speed=1.8,
                route=[(105, 60, 1.8), (170, 250, 1.8)],
            ),
            dict(name="jukung", model="jukung", x=60, y=13, yaw=math.radians(20), speed=0.0),
            dict(
                name="perahu2", model="perahu", x=-90, y=33, yaw=EAST, speed=2.2, start=95,
                route=[(330, 33, 2.2)],
            ),
            dict(
                name="tunda", model="tunda", x=330, y=52, yaw=WEST, speed=2.4, start=185,
                route=[(-300, 52, 2.4)],
            ),
            dict(name="tambat", model="pelampung_tambat", x=110, y=26, yaw=0),
            dict(name="merah", model="pelampung_merah", x=-14, y=40, yaw=0),
        ],
    ),
}
for _s in SCENARIOS.values():
    if "start" not in _s:
        x, y = _s["route"][0]
        _s["start"] = (0, 0, math.atan2(y, x))
    _s.setdefault("chart", [])
