# Pose and motion of the ego vehicle on /world/ego.
std_msgs/Header header       # Input stamp; frame_id is map.
geometry_msgs/Pose pose      # Pose of base_link in map.
float64 speed                # Longitudinal speed in m/s; negative in reverse.
float64 accel                # Smoothed longitudinal acceleration in m/s^2.
float64 yaw_rate             # Turn rate in rad/s; positive for left turns.
