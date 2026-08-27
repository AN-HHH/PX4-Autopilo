uint64 timestamp
uint64 timestamp_sample

uint64 estimator_timestamp
uint64 estimator_timestamp_sample

bool estimator_valid
bool mocap_valid
bool gyro_valid
bool bias_valid

uint8 estimator_reset_counter

# controller frame: PX4 NED, position[2] positive down
float32[3] position
float32[3] velocity

# quaternion from body FRD to NED, [w, x, y, z]
float32[4] att_q

# euler angles from att_q, rad
float32 phi
float32 theta
float32 psi

# body angular velocity in FRD, rad/s
float32 rate_p
float32 rate_q
float32 rate_r

# gyro bias in FRD, rad/s
float32[3] gyro_bias

float32 mocap_age_s
float32 mocap_dt_s
float32 attitude_residual_norm
float32 position_residual_norm

uint32 gyro_device_id

# measured positive physical clockwise rotor magnitude, rad/s
float32 omega1_meas
float32 omega2_meas

float32[3] reference_position
float32[3] reference_velocity
float32[3] reference_acceleration

# desired body-down-axis direction in NED
float32 zd_x
float32 zd_y
float32 zd_z

float32 zd_dot_x
float32 zd_dot_y
float32 zd_dot_z

float32 zd_ddot_x
float32 zd_ddot_y
float32 zd_ddot_z

float32 u1_ref

# controller internal states
float32 alpha_cf
float32 alpha_sf
float32 eta_u

# controller outputs / intermediate references
float32 p_d
float32 q_d
float32 tau_x_d
float32 tau_y_d
float32 u1_cmd
float32 delta

float32 t1_cmd
float32 t2_cmd

# final signed PX4/Gazebo commands, rad/s; negative means clockwise from above
float32 omega1_cmd
float32 omega2_cmd

# normalized actuator_motors command
float32 motor1_norm
float32 motor2_norm
