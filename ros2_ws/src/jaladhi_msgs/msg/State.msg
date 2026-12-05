# State of the autopilot, as in MAVROS
std_msgs/Header header
bool connected
bool armed
string mode            # MANUAL, GUIDED or HOLD
string note            # last reason for a refusal or a failsafe
