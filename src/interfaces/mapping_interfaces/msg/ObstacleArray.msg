std_msgs/Header header
# Only use detections with observation_valid=true and a sufficiently recent stamp.
# False on dropout, stale input, incomplete ground coverage, unavailable pose/TF,
# processing overflow, or map correction reset. False arrays always contain no objects.
# /map_builder/observation_status provides the reason.
bool observation_valid
mapping_interfaces/Obstacle[] obstacles
