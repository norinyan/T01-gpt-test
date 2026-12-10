# One live control tick. Pose is base_link in world; v is the longitudinal speed
# at the planning center (m/s), and w is yaw rate (rad/s).
std_msgs/Header header
builtin_interfaces/Time odom_stamp
float64 actual_x
float64 actual_y
float64 actual_z
float64 actual_v
float64 actual_w
bool task_active
bool reference_valid
float64 reference_x
float64 reference_y
float64 reference_z
float64 reference_v
float64 reference_w
# Effective gains at this tick and signed tracking errors in the body frame.
float64 kx
float64 ky
float64 k_yaw
bool error_valid
float64 error_x
float64 error_y
float64 error_yaw
# A new navigation task gets a new ID. Accepted route refreshes increment
# route_revision within the same task. Ending a task retains both IDs.
uint64 task_id
uint64 route_revision
float64 actual_yaw
bool goal_valid
float64 goal_x
float64 goal_y
float64 goal_yaw
bool stationary
# The first point is the reference used for this tick; later points come from
# the same executable trajectory, spaced by PREVIEW_STEP seconds.
float64 PREVIEW_STEP=0.2
float64[<=5] preview_yaw
float64[<=5] preview_v
float64[<=5] preview_w
