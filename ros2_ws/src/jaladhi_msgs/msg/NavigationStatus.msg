std_msgs/Header header
bool active
int32 waypoint                    # number of the waypoint ahead
int32 waypoints
float32 distance                  # to that waypoint m
float32 cross_track               # m, positive left of the line
float32 course_wanted             # rad, from the line
float32 course                    # rad, after collision avoidance
float32 speed                     # m/s, after collision avoidance
float32 offset                    # rad chosen by the avoidance, negative is starboard
float32 throttle                  # factor on the speed chosen by the avoidance
float32 cost
string situation                  # rule that decides, plain words
geometry_msgs/Point[] predicted   # path of the chosen behaviour
geometry_msgs/Point[] route       # waypoints
