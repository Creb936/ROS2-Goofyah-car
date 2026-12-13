# Stereo result for the person raising a hand in the left image
std_msgs/Header header        # stamp of the left image, frame of the left camera (optical)
bool hand_raised              # a raised hand is seen in the left image
bool matched                  # the same person was found in the right image
bool in_range                 # distance within [min_distance, max_distance]
float32 distance              # m, along the left camera optical axis (NaN when not matched)
float32 disparity             # px, x_left - x_right (NaN when not matched)
geometry_msgs/Point position  # m, in the left camera optical frame (x right, y down, z forward)
float32[4] bbox               # x1 y1 x2 y2 of the person in the left image
