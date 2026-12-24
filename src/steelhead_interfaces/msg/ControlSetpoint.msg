uint8 MODE_DIRECT = 0
uint8 MODE_POSITION = 1
uint8 MODE_VELOCITY = 2
uint8 MODE_CASCADED = 3

std_msgs/Header header

uint8 x_mode
uint8 y_mode
uint8 z_mode
uint8 yaw_mode
bool stabilize_roll_pitch
bool reset_integrators

geometry_msgs/Pose pose_error
geometry_msgs/Twist velocity_target
geometry_msgs/Vector3 velocity_measured
bool velocity_measured_valid
geometry_msgs/Wrench feedforward
