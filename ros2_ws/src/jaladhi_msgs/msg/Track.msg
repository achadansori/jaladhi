# One vessel or buoy followed over time, local frame
uint32 id
string kind            # boat, buoy, object (only LiDAR) or chart
float32 x
float32 y
float32 vx
float32 vy
float32 length
float32 beam
float32 heading        # rad counterclockwise from east
float32 sigma          # position uncertainty m
float32 age            # s
float32 seen           # s since the last measurement
string sensors         # last sensors that saw it: camera, lidar or both
string rule            # COLREG role, see jaladhi_control/colreg.py
float32 cpa            # closest distance between the hulls when both keep course m
float32 tcpa           # s
