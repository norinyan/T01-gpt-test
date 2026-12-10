uint8 STATIC=1
uint8 DYNAMIC=2
uint8 UNKNOWN=0
uint64 cluster_id
geometry_msgs/Point centroid
geometry_msgs/Point bbox_center
geometry_msgs/Vector3 dimensions
# Zero payload when unknown; consumers MUST check velocity_known.
# velocity_known=false never means a measured stationary object.
geometry_msgs/Vector3 velocity
bool velocity_known
uint8 classification
uint32 observations
uint32 point_count
