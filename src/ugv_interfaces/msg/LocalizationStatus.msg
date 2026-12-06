# Pose is expressed in the fixed local ENU map frame named by header.frame_id.
std_msgs/Header header
geometry_msgs/PoseWithCovariance pose
bool pose_valid
bool gnss_valid
bool heading_observable
float64 heading_variance
float64 hdop
uint8 satellite_count
string status
