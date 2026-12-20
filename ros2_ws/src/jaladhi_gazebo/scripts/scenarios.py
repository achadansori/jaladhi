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
        label="Track of the paper, 4 times as large: buoy and boat at rest",
        sea="strait_calm",
        start=(0, 0, a),
        route=[wp2, wp3],
        rule="still",
        about=["fishing_boat"],
        crafts=[
            dict(name="buoy", model="mooring_buoy", x=buoy[0], y=buoy[1], yaw=0),
            dict(name="fishing_boat", model="fishing_boat", x=boat[0], y=boat[1], yaw=a + 1.2),
        ],
    )


SCENARIOS = {
    "paper": _paper(),
    "head_on": dict(
        label="Rule 14: boat coming from ahead",
        sea="strait_calm",
        route=[(230, 0)],
        rule="head-on",
        about=["fishing_boat"],
        crafts=[
            dict(
                name="fishing_boat", model="fishing_boat", x=190, y=3, yaw=WEST, speed=2.0,
                route=[(-200, 3, 2.0)],
            )
        ],
    ),
    "crossing_right": dict(
        label="Rule 15: boat crossing from the right",
        sea="strait_calm",
        route=[(200, 0)],
        rule="crossing right",
        about=["fishing_boat"],
        crafts=[
            dict(
                name="fishing_boat", model="fishing_boat", x=78, y=-104, yaw=NORTH, speed=2.0,
                route=[(78, 300, 2.0)],
            )
        ],
    ),
    "crossing_left_yields": dict(
        label="Rule 17: boat from the left gives way",
        sea="strait_calm",
        route=[(200, 0)],
        rule="crossing left",
        about=["fishing_boat"],
        crafts=[
            dict(
                name="fishing_boat",
                model="fishing_boat",
                x=78,
                y=114,
                yaw=SOUTH,
                speed=2.2,
                route=[(78, 66, 2.2), (40, 0, 2.2), (36, -200, 2.2)],
            )
        ],
    ),
    "crossing_left_stubborn": dict(
        label="Rule 17b: boat from the left does not give way",
        sea="strait_calm",
        route=[(200, 0)],
        rule="crossing left",
        about=["fishing_boat"],
        crafts=[
            dict(
                name="fishing_boat", model="fishing_boat", x=78, y=114, yaw=SOUTH, speed=2.2,
                route=[(78, -300, 2.2)],
            )
        ],
    ),
    "overtaking": dict(
        label="Rule 13: overtaking a slow jukung",
        sea="strait_calm",
        route=[(200, 0)],
        rule="overtaking",
        about=["jukung"],
        crafts=[
            dict(
                name="jukung", model="jukung", x=45, y=0.5, yaw=EAST, speed=0.6,
                route=[(400, 0.5, 0.6)],
            )
        ],
    ),
    "overtaken": dict(
        label="Rules 13 and 17: overtaken by a tug that keeps clear",
        sea="strait_calm",
        route=[(200, 0)],
        rule="overtaken",
        about=["tug"],
        crafts=[
            dict(
                name="tug",
                model="tug",
                x=-110,
                y=-2,
                yaw=EAST,
                speed=3.2,
                route=[(-75, -2, 3.2), (-10, 24, 3.2), (150, 26, 3.2), (400, 26, 3.2)],
            )
        ],
    ),
    "survey": dict(
        label="Survey lines near a platform in busy traffic",
        sea="strait_waves",
        route=[(150, 0), (150, 25), (0, 25), (0, 50), (150, 50)],
        rule="mixed",
        about=["fishing_boat_1", "fishing_boat_2", "tug", "jukung"],
        chart=[dict(name="platform", x=75, y=110, radius=22)],
        crafts=[
            dict(name="platform", model="platform", x=75, y=110, yaw=0.3),
            dict(
                name="fishing_boat_1",
                model="fishing_boat",
                x=105,
                y=-115,
                yaw=NORTH,
                speed=1.8,
                route=[(105, 60, 1.8), (170, 250, 1.8)],
            ),
            dict(name="jukung", model="jukung", x=60, y=13, yaw=math.radians(20), speed=0.0),
            dict(
                name="fishing_boat_2",
                model="fishing_boat",
                x=-90,
                y=33,
                yaw=EAST,
                speed=2.2,
                start=95,
                route=[(330, 33, 2.2)],
            ),
            dict(
                name="tug", model="tug", x=330, y=52, yaw=WEST, speed=2.4, start=185,
                route=[(-300, 52, 2.4)],
            ),
            dict(name="mooring_buoy", model="mooring_buoy", x=110, y=26, yaw=0),
            dict(name="red_buoy", model="red_buoy", x=-14, y=40, yaw=0),
        ],
    ),
}
for _s in SCENARIOS.values():
    if "start" not in _s:
        x, y = _s["route"][0]
        _s["start"] = (0, 0, math.atan2(y, x))
    _s.setdefault("chart", [])
