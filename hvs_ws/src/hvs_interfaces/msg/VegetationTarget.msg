std_msgs/Header header
uint32 id
float32 pixel_x               # centroid in image
float32 pixel_y
float32 area_px
float32 confidence            # 0..1 heuristic confidence (classification, unverified)
geometry_msgs/PointStamped ground_point  # estimated position in base_link (z=0 ground assumption)
bool in_spray_zone
