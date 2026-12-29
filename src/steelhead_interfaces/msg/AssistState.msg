uint8 VERTICAL_MANUAL = 0
uint8 VERTICAL_DEPTH_LOCK = 1
uint8 VERTICAL_ALTITUDE_LOCK = 2

std_msgs/Header header

uint8 vertical_mode
bool heading_lock
bool position_hold
bool velocity_assist

float32 target_depth
float32 target_altitude
float32 target_yaw
float32 target_x
float32 target_y

bool dvl_valid
bool imu_valid
bool depth_valid
