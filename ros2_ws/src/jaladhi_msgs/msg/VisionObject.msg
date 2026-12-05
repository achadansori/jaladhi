# One YOLOv8n detection turned into directions
string kind            # boat or buoy
float32 score
string camera
float32 azimuth        # rad in the local frame, counterclockwise from east, middle of the box
float32 depression     # rad, water line of the object below the horizon
float32 half_width     # rad
bool cut_left          # the box touches the edge of the picture
bool cut_right
bool bow_seen
float32 bow_offset     # bow in the box, -1 left edge to 1 right edge
int32[4] box           # x0 y0 x1 y1 px
