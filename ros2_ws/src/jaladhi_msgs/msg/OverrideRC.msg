# Ten PWM channels to the Pixhawk (the receiver FS-iA10B also has ten), microseconds. 0 leaves a channel to the radio.
# 1 turn rate, 3 speed, 4 sideways, 5 mode, 7 arming; see jaladhi_control/pixhawk.py for the scales
std_msgs/Header header
uint16[10] channels
