# One person found by YOLO pose in one camera image (pixel coordinates of that image)
float32 score
float32[4] bbox            # x1 y1 x2 y2
float32[51] keypoints      # 17 COCO keypoints, each x y confidence
bool hand_raised           # a wrist is clearly above its shoulder
