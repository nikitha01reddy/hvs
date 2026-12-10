std_msgs/Header header
float32 t_min                 # degC, measured
float32 t_max                 # degC, measured
float32 t_mean                # degC, measured
uint16 hotspot_count          # derived: pixels above threshold (classification, not a measurement)
float32 hotspot_threshold     # degC threshold used for classification
bool anomaly                  # derived classification flag
uint8 max_row                 # pixel location of maximum (24x32 array)
uint8 max_col
