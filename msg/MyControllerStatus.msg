uint64 timestamp
uint64 timestamp_sample

uint64 estimator_timestamp
uint64 estimator_timestamp_sample

bool estimator_valid
bool mocap_valid
bool gyro_valid
bool bias_valid

uint8 estimator_reset_counter

# z-down convention: position[2] positive down
float32[3] position
float32[3] velocity

# quaternion order: w x y z
float32[4] att_q

# euler angle from att_q, rad
float32 phi
float32 theta
float32 psi

# body angular velocity, rad/s
float32 rate_p
float32 rate_q
float32 rate_r

float32[3] gyro_bias

float32 mocap_age_s
float32 mocap_dt_s
float32 attitude_residual_norm
float32 position_residual_norm

uint32 gyro_device_id

# measured motor speed used by controller, rad/s
float32 omega1_meas
float32 omega2_meas

# pilot desired thrust-axis direction, z-down frame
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
# alpha_cf/alpha_sf remain the effective totals actually used to form delta.
float32 alpha_cf
float32 alpha_sf

# Compatibility split: control fields mirror adaptive alpha; gravity fields are zero.
float32 alpha_control_cf
float32 alpha_control_sf
float32 alpha_gravity_cf
float32 alpha_gravity_sf

float32 eta_u

# controller outputs / intermediate references
float32 p_d
float32 q_d

# Unconstrained controller torque before actuator/authority limiting, N*m.
# The fields retain their previous location for comparison with older logs.
float32 tau_x_d
float32 tau_y_d

# Legacy gimbal diagnostic fields; held at zero by the MATLAB controller.
float32 gimbal_tau_g_x
float32 gimbal_tau_g_y
float32 gimbal_gravity_blend

# Torque sent to the differential allocator after limiting, N*m.
float32 tau_x_applied
float32 tau_y_applied

float32 u1_cmd
float32 delta

float32 t1_cmd
float32 t2_cmd

# final motor commands, rad/s
float32 omega1_cmd
float32 omega2_cmd

# normalized actuator_motors command
float32 motor1_norm
float32 motor2_norm

# Compatibility diagnostics retained after replacing the LQR.
# lqr_tau_est is the geometric body-y torque reconstructed from the current-time
# motor-speed observer, not the delayed raw ESC telemetry sample.
float32 lqr_tau_est
# Former LQR actuator-state fields are held at zero.
float32 lqr_tau_fast
float32 lqr_tau_slow
float32 lqr_torque_cmd_prev
float32 lqr_spin_schedule
float32 lqr_rotor_speed_schedule
# Static geometric torque effectiveness; this version publishes 1.0.
float32 lqr_torque_effectiveness
# Body rates used by the adaptive controller (legacy field names).
float32 lqr_rate_p_notched
float32 lqr_rate_q_notched
# Compatibility array after the MATLAB-controller replacement:
# [adapt_gain, k_c1, k_c2, k_p, k_q, phase_lead, robust_term_max]
float32[7] lqr_gain

# Explicit reduced-attitude/rate/synchronous-projection diagnostics.
float32[3] reduced_attitude_error
float32[3] angular_rate_sp
float32[3] angular_rate_error
float32[3] phase_sync_axis
float32 phase_sync_angle
float32 phase_sync_blend
float32 phase_sync_torque_unconstrained
