# Birotor custom estimator state
# All frames:
# position, velocity: NED
# q: quaternion from body FRD to NED, [w, x, y, z]
# R: rotation matrix from body FRD to NED, row-major
# angular_velocity: body FRD, rad/s

uint64 timestamp
uint64 timestamp_sample

bool valid
bool mocap_valid
bool gyro_valid
bool bias_valid

uint8 reset_counter

float32[3] position
float32[3] velocity

float32[4] q
float32[9] rotation_matrix

float32[3] angular_velocity
float32[3] gyro_bias

float32 mocap_age_s
float32 mocap_dt_s
float32 attitude_residual_norm
float32 position_residual_norm

uint32 gyro_device_id

# TOPICS birotor_estimator_state
