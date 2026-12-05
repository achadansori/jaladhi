# RS-FSJT-N01 anemometer and RS-FXJT-N01 vane read by the ATmega2560. Directions say where the wind comes from.
std_msgs/Header header
float32 apparent_speed        # m/s
float32 apparent_direction    # degrees clockwise from the bow
float32 speed                 # m/s, corrected for the motion of the vessel
float32 direction             # degrees clockwise from north
