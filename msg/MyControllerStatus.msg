uint64 timestamp
uint64 timestamp_sample

# Attitude/rates actually consumed by the SPC attitude controller.
# PX4 NED/FRD convention; angles and rates are rad and rad/s.
float32 phi
float32 theta
float32 psi
float32 rate_p
float32 rate_q
float32 rate_r

# Pilot-commanded body thrust-axis direction and its filtered derivative in NED.
float32[3] thrust_axis_sp
float32[3] thrust_axis_sp_dot
float32 thrust_sum_ref

# S2 reduced-attitude and structure-preserving rate-controller signals.
float32[3] thrust_axis_error
float32 rate_sp_p
float32 rate_sp_q
float32 rate_error_p
float32 rate_error_q
float32 rate_sp_dot_p
float32 rate_sp_dot_q
float32 virtual_accel_des_p
float32 virtual_accel_des_q
float32 virtual_accel_cmd_p
float32 virtual_accel_cmd_q

# Cross-axis coefficients used by the structure-preserving rate law.
# p_dot contains gyro_coupling_p_from_q*q; q_dot contains
# gyro_coupling_q_from_p*p.
float32 gyro_coupling_p_from_q
float32 gyro_coupling_q_from_p

float32 torque_sp_x
float32 torque_sp_y

# Fourier coefficients of the phase-synchronous differential-thrust command.
float32 alpha_raw_cos
float32 alpha_raw_sin
float32 alpha_cos
float32 alpha_sin
float32 phase_chi
float32 phase_rate
float32 phase_modulation_lead
float32 phase_modulation_angle
float32 phase_modulation_blend

# Differential-thrust allocator, N and N*m.
# delta_unadvanced uses phase_chi; delta_raw includes phase_modulation_lead.
float32 delta_unadvanced
float32 delta_raw
float32 delta_cmd
float32 thrust_sum_cmd
float32 thrust1_cmd
float32 thrust2_cmd
float32 instantaneous_torque_y_cmd

# flags: bit0/1 p/q rate-setpoint limit, bit2/3 p/q acceleration limit,
# bit4 differential-thrust limit, bit5 collective-thrust upper limit.
uint8 flags
