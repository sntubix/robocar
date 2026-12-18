uint8 IMU_STATUS_GPS_ONLY = 0
uint8 IMU_STATUS_COARSE_LEVELING = 1
uint8 IMU_STATUS_DEGRADED = 2
uint8 IMU_STATUS_ALIGNED = 3
uint8 IMU_STATUS_FULL_NAV = 4

uint8 FIX_QUALITY_NONE = 0
uint8 FIX_QUALITY_SPS = 1
uint8 FIX_QUALITY_DGPS = 2
uint8 FIX_QUALITY_PPS = 3
uint8 FIX_QUALITY_RTK_FIXED = 4
uint8 FIX_QUALITY_RTK_FLOAT = 5
uint8 FIX_QUALITY_DEAD_RECKONING = 6
uint8 FIX_QUALITY_MANUAL = 7

std_msgs/Header header
uint8 imu_status
uint8 fix_quality
float64 lat
float64 lon
float64 altitude
float64 roll
float64 pitch
float64 heading
float64 velocity_north
float64 velocity_east
float64 velocity_down
float64 velocity
float64 angular_rate_x
float64 angular_rate_y
float64 angular_rate_z
float64 accel_x
float64 accel_y
float64 accel_z
float64 pos_rms
float64 sigma_x
float64 sigma_y
float64 sigma_z