std_msgs/Header header
string camera
float32 horizon_error  # px between the horizon in the picture and the one from the attitude, NaN when not found
float32 seconds        # time for this picture
VisionObject[] objects
