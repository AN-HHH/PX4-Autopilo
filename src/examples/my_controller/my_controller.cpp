#include "my_controller.hpp"

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>

#include <cmath>

namespace
{
// PX4 FRD has +z_B pointing down. Viewed from above, a counter-clockwise
// rotor therefore has negative angular velocity in the controller model.
static constexpr float kControllerRotorSpinSign = -1.f;

// Keep both channels reversible so zero remains the ESC neutral command.
// Active commands use only the positive half; ESC direction/configuration
// must map that positive command to counter-clockwise rotation from above.
static constexpr int kMotor01ReversibleFlags = (1 << 0) | (1 << 1);

// birotor_estimator_state 最大允许延迟。
// 控制周期为 4 ms，这里先允许 200 ms。
// 如果你的 OptiTrack 链路稳定，可以改成 100000。
static constexpr uint64_t kEstimatorMaxAgeUs = 200000;

float moveTowards(float current, float target, float max_delta, bool &limited)
{
	const float delta = target - current;
	limited = fabsf(delta) > max_delta;
	return current + math::constrain(delta, -max_delta, max_delta);
}
}

MyController::MyController() :
	ModuleParams(nullptr),
	px4::ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl)
{
	resetControllerState();
}

bool MyController::init()
{
	// The supplied MATLAB-v5 SPC controller is tuned for Ts_att = 0.004 s.
	ScheduleOnInterval(4000);
	return true;
}

void MyController::resetControllerState()
{
	_xc = ControllerState{};
}

void MyController::resetMotorCompensationState()
{
	_motor_compensation_state = MotorCompensationState{};
}

void MyController::publishStoppedMotors(uint64_t now_us)
{
	actuator_motors_s motors{};
	motors.timestamp = now_us;
	motors.timestamp_sample = now_us;
	motors.reversible_flags = kMotor01ReversibleFlags;

	// NAN is the actuator_motors protocol-level disarmed value.  Do not use
	// finite zero here: for a reversible channel zero is only neutral thrust,
	// and the two ESC neutral calibrations need not be identical.
	for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; i++) {
		motors.control[i] = NAN;
	}

	_actuator_motors_pub.publish(motors);
}

void MyController::controllerStep(float tk, float dt,
				  const ControllerInput &xp,
				  const ControllerCommand &cmd,
				  ControllerState &xc,
				  ControllerOutput &out)
{
	(void)tk;
	const float step_dt = math::constrain(dt, 0.002f, 0.02f);
	const float phi = xp.phi;
	const float theta = xp.theta;
	const float psi = xp.psi;
	const float p = xp.p;
	const float q = xp.q;
	const float r = xp.r;

	// PX4 uses right-handed NED/FRD. R maps body coordinates to NED.
	const float cphi = cosf(phi);
	const float sphi = sinf(phi);
	const float cth = cosf(theta);
	const float sth = sinf(theta);
	const float cpsi = cosf(psi);
	const float spsi = sinf(psi);
	matrix::Dcmf R;
	R(0, 0) = cpsi * cth;
	R(0, 1) = cpsi * sth * sphi - spsi * cphi;
	R(0, 2) = cpsi * sth * cphi + spsi * sphi;
	R(1, 0) = spsi * cth;
	R(1, 1) = spsi * sth * sphi + cpsi * cphi;
	R(1, 2) = spsi * sth * cphi - cpsi * sphi;
	R(2, 0) = -sth;
	R(2, 1) = cth * sphi;
	R(2, 2) = cth * cphi;

	const matrix::Vector3f e3_B(0.f, 0.f, 1.f);
	const matrix::Vector3f omega_B(p, q, r);
	const matrix::Vector3f Gamma = R * e3_B;
	matrix::Vector3f Gamma_d = cmd.zd_cmd_E;
	const float gamma_d_norm = Gamma_d.norm();

	if (gamma_d_norm > 1e-6f) {
		Gamma_d /= gamma_d_norm;

	} else {
		Gamma_d = matrix::Vector3f(0.f, 0.f, 1.f);
	}

	/*
	 * S^2 geometric reference from the MATLAB v5 controller:
	 *   Omega_c = Gamma_d x Gamma_d_dot + k_R Gamma x Gamma_d.
	 * Yaw is deliberately absent; only the body down-axis is controlled.
	 */
	const matrix::Vector3f Omega_c = Gamma_d.cross(cmd.zd_dot_cmd_E)
		+ _sp_k_R * Gamma.cross(Gamma_d);
	const matrix::Vector3f rate_d_body = R.transpose() * Omega_c;
	const float rate_d[2] {
		math::constrain(rate_d_body(0), -_sp_rate_des_limit, _sp_rate_des_limit),
		math::constrain(rate_d_body(1), -_sp_rate_des_limit, _sp_rate_des_limit)
	};
	out.rate_sp_limited[0] = fabsf(rate_d_body(0)) > _sp_rate_des_limit;
	out.rate_sp_limited[1] = fabsf(rate_d_body(1)) > _sp_rate_des_limit;

	if (!xc.rate_initialized) {
		xc.rate_sp_prev[0] = rate_d[0];
		xc.rate_sp_prev[1] = rate_d[1];
		xc.rate_sp_dot[0] = 0.f;
		xc.rate_sp_dot[1] = 0.f;
		xc.rate_initialized = true;

	} else {
		const float derivative_decay = expf(
			-2.f * M_PI_F * _sp_rate_derivative_cutoff_hz * step_dt);

		for (int axis = 0; axis < 2; axis++) {
			const float raw_rate_dot = (rate_d[axis] - xc.rate_sp_prev[axis]) / step_dt;
			xc.rate_sp_dot[axis] = derivative_decay * xc.rate_sp_dot[axis]
				+ (1.f - derivative_decay) * raw_rate_dot;
			xc.rate_sp_prev[axis] = rate_d[axis];
		}
	}

	// Both measured and fallback rotor speeds use the controller convention:
	// counter-clockwise rotation viewed from above is negative in FRD.
	const float rotor_relative[2] {
		math::min(xp.omega1, 0.f),
		math::min(xp.omega2, 0.f)
	};
	const float H_rotor_relative = _Jr * (rotor_relative[0] + rotor_relative[1]);
	const float a12 = ((_Jy - _Jz) * r - H_rotor_relative)
		/ math::max(_Jx, _eps_norm);
	const float a21 = ((_Jz - _Jx) * r + H_rotor_relative)
		/ math::max(_Jy, _eps_norm);

	// Structure-preserving rate law:
	// u_d=-A_sym*w-(A_gyro-A_sym)*w_d+w_d_dot.
	float u_inner_des[2] {
		-_sp_k_D[0] * p - a12 * rate_d[1]
			+ _sp_k_D[0] * rate_d[0] + xc.rate_sp_dot[0],
		-_sp_k_D[1] * q - a21 * rate_d[0]
			+ _sp_k_D[1] * rate_d[1] + xc.rate_sp_dot[1]
	};
	float u_inner_cmd[2] {};

	for (int axis = 0; axis < 2; axis++) {
		if (!PX4_ISFINITE(u_inner_des[axis])) {
			u_inner_des[axis] = 0.f;
		}

		u_inner_cmd[axis] = math::constrain(
			u_inner_des[axis], -_sp_accel_limit[axis], _sp_accel_limit[axis]);
		out.accel_limited[axis] = fabsf(u_inner_des[axis]) > _sp_accel_limit[axis];
	}

	const float tau_x_d = _Jx * u_inner_cmd[0];
	const float tau_y_d = _Jy * u_inner_cmd[1];

	/*
	 * Independent geometric spin phase chi. The fixed NED +x axis is
	 * projected into the b3 tangent plane, so this phase does not use Euler
	 * yaw and remains consistent while the body spins clockwise (r>0).
	 */
	const matrix::Vector3f b2_E = R * matrix::Vector3f(0.f, 1.f, 0.f);
	const matrix::Vector3f b3_E = Gamma;
	matrix::Vector3f phase_reference_E(1.f, 0.f, 0.f);
	float phase_projection = phase_reference_E.dot(b3_E);
	matrix::Vector3f phase_normal = phase_reference_E - phase_projection * b3_E;
	float phase_normal_norm = phase_normal.norm();

	// The 50 degree attitude safety limit keeps the normal path nonsingular.
	// Retain a deterministic fallback for numerical robustness.
	if (phase_normal_norm < _phase_reference_min_norm) {
		phase_reference_E = matrix::Vector3f(0.f, 1.f, 0.f);
		phase_projection = phase_reference_E.dot(b3_E);
		phase_normal = phase_reference_E - phase_projection * b3_E;
		phase_normal_norm = math::max(phase_normal.norm(), _phase_reference_min_norm);
	}

	const matrix::Vector3f t1_E = phase_normal / phase_normal_norm;
	matrix::Vector3f t2_E = b3_E.cross(t1_E);
	const float t2_norm = t2_E.norm();

	if (t2_norm > 1e-6f) {
		t2_E /= t2_norm;
	}

	const float chi = atan2f(b2_E.dot(t2_E), b2_E.dot(t1_E));
	const matrix::Vector3f b3_dot_E = R * omega_B.cross(e3_B);
	const float phase_projection_dot = phase_reference_E.dot(b3_dot_E);
	const matrix::Vector3f phase_normal_dot =
		-phase_projection_dot * b3_E - phase_projection * b3_dot_E;
	const matrix::Vector3f t1_dot_E =
		(phase_normal_dot - t1_E * t1_E.dot(phase_normal_dot)) / phase_normal_norm;
	const float reference_spin_rate = t2_E.dot(t1_dot_E);
	const float chi_dot = r - reference_spin_rate;
	const float spin_abs = fabsf(chi_dot);
	float carrier_phase_lead = 0.f;
	float carrier_phase_gain = 1.f;

	// MATLAB SPC carrier compensation, with psi -> chi and r -> chi_dot:
	// phi=atan(|chi_dot|*tau_hat), signed in the direction of chi_dot.
	if (_enable_sp_phase_lead_comp && spin_abs >= _sp_phase_comp_min_rate) {
		const float phase_magnitude = math::min(
			atanf(spin_abs * _sp_phase_tau_hat), _sp_phase_lead_max);
		carrier_phase_lead = copysignf(phase_magnitude, chi_dot);
		carrier_phase_gain = math::min(
			sqrtf(1.f + (spin_abs * _sp_phase_tau_hat) * (spin_abs * _sp_phase_tau_hat)),
			_sp_phase_gain_max);
	}

	const float phase_chi_mod = chi + carrier_phase_lead;

	const matrix::Vector3f tau_E = R * matrix::Vector3f(tau_x_d, tau_y_d, 0.f);
	const matrix::Vector3f tau_perp_E = tau_E - b3_E * b3_E.dot(tau_E);
	const float alpha_scale = -2.f / math::max(_l, 1e-4f); // thrust_axis_sign=-1
	float alpha_raw[2] {
		alpha_scale * t1_E.dot(tau_perp_E),
		alpha_scale * t2_E.dot(tau_perp_E)
	};

	if (!PX4_ISFINITE(alpha_raw[0]) || !PX4_ISFINITE(alpha_raw[1])) {
		alpha_raw[0] = 0.f;
		alpha_raw[1] = 0.f;
	}

	const float alpha_decay = expf(-_sp_alpha_filter_rate * step_dt);
	xc.alpha[0] = alpha_decay * xc.alpha[0] + (1.f - alpha_decay) * alpha_raw[0];
	xc.alpha[1] = alpha_decay * xc.alpha[1] + (1.f - alpha_decay) * alpha_raw[1];

	const float delta_unadvanced = xc.alpha[0] * cosf(chi) + xc.alpha[1] * sinf(chi);
	const float delta_raw = carrier_phase_gain
		* (xc.alpha[0] * cosf(phase_chi_mod) + xc.alpha[1] * sinf(phase_chi_mod));
	const float u_sum_max = _u1_controller_max_factor * _m * _g;
	const float u_sum_unbounded = math::max(cmd.u1_ref, fabsf(delta_raw) + _u1_min_margin);
	const float u_sum = math::min(u_sum_unbounded, u_sum_max);
	const float delta_limit = math::max(u_sum - 1e-6f, 0.f);
	const float delta = math::constrain(delta_raw, -delta_limit, delta_limit);
	out.thrust_upper_limited = u_sum_unbounded > u_sum_max;
	out.delta_limited = fabsf(delta_raw) > delta_limit;

	// FRD thrust acts along -z_B. With delta=T2-T1, the physical transverse
	// torque is tau_y=l*(T1-T2)=-l*delta.
	const float T1_cmd = math::max((u_sum - delta) * 0.5f, 0.f);
	const float T2_cmd = math::max((u_sum + delta) * 0.5f, 0.f);
	// The rotors now turn counter-clockwise, opposite positive body yaw. Their
	// signed inertial speeds are r-omega_cmd, so a required speed magnitude
	// sqrt(T/b) maps to the positive actuator command sqrt(T/b)+r.
	const float motor_des[2] {
		math::constrain(sqrtf(T1_cmd / math::max(_b, 1e-9f)) + r, 0.f, _omega_max),
		math::constrain(sqrtf(T2_cmd / math::max(_b, 1e-9f)) + r, 0.f, _omega_max)
	};

	/*
	 * Controller-side motor compensation identified from the real ESC logs.
	 * The collective/slow path uses a filtered inverse model, while the
	 * phase-synchronous path uses the identified amplitude and phase response.
	 * No simulated motor plant is embedded here.
	 */
	const float motor_base_value = math::constrain(
		sqrtf((0.5f * u_sum) / math::max(_b, 1e-9f)) + r, 0.f, _omega_max);
	const float hover_ground_speed = sqrtf(
		(_m * _g) / (2.f * math::max(_b, 1e-9f)));
	const float motor_operating_point = hover_ground_speed + _motor_operating_spin_rate;
	const float slow_delta = motor_base_value - motor_operating_point;

	if (!_motor_compensation_state.inverse_initialized) {
		for (int motor = 0; motor < 2; motor++) {
			_motor_compensation_state.slow_inverse_delta[motor] = slow_delta;
		}

		_motor_compensation_state.previous_slow_delta = slow_delta;
		_motor_compensation_state.inverse_initialized = true;

	} else {
		for (int motor = 0; motor < 2; motor++) {
			const float gain = math::max(_motor_compensation_gain[motor], 0.1f);
			const float tau = _motor_compensation_tau[motor];
			const float denominator = _motor_inverse_filter_tau + step_dt;
			_motor_compensation_state.slow_inverse_delta[motor] =
				(_motor_inverse_filter_tau * _motor_compensation_state.slow_inverse_delta[motor]
				 + (tau / gain) * (slow_delta - _motor_compensation_state.previous_slow_delta)
				 + (step_dt / gain) * slow_delta) / denominator;
		}

		_motor_compensation_state.previous_slow_delta = slow_delta;
	}

	const float spin_schedule_width = math::max(
		_motor_compensation_spin_full - _motor_compensation_spin_start, 0.1f);
	const float compensation_blend = math::constrain(
		(spin_abs - _motor_compensation_spin_start) / spin_schedule_width, 0.f, 1.f);
	float motor_cmd_positive[2] {};

	for (int motor = 0; motor < 2; motor++) {
		const float gain = math::max(_motor_compensation_gain[motor], 0.1f);
		const float tau = _motor_compensation_tau[motor];
		out.motor_target[motor] = motor_des[motor];
		out.motor_slow_inverse[motor] = motor_operating_point
			+ _motor_compensation_state.slow_inverse_delta[motor];
		out.motor_slow_command[motor] = motor_operating_point
			+ (1.f - _motor_compensation_slow_beta) * slow_delta
			+ _motor_compensation_slow_beta
			* _motor_compensation_state.slow_inverse_delta[motor];
		out.motor_phase_ideal[motor] = atanf(chi_dot * tau);
		out.motor_phase_command[motor] = math::constrain(
			_motor_compensation_phase_beta * compensation_blend
			* out.motor_phase_ideal[motor],
			-_motor_compensation_phase_max, _motor_compensation_phase_max);
		out.motor_gain_ideal[motor] =
			sqrtf(1.f + (spin_abs * tau) * (spin_abs * tau)) / gain;
		out.motor_gain_command[motor] = math::constrain(
			1.f + _motor_compensation_amplitude_beta * compensation_blend
			* (out.motor_gain_ideal[motor] - 1.f),
			1.f / _motor_compensation_amplitude_max,
			_motor_compensation_amplitude_max);
	}

	const float chi_lead[2] {
		phase_chi_mod + out.motor_phase_command[0],
		phase_chi_mod + out.motor_phase_command[1]
	};
	float delta_phase[2] {
		xc.alpha[0] * cosf(chi_lead[0]) + xc.alpha[1] * sinf(chi_lead[0]),
		xc.alpha[0] * cosf(chi_lead[1]) + xc.alpha[1] * sinf(chi_lead[1])
	};
	delta_phase[0] = math::constrain(delta_phase[0], -delta_limit, delta_limit);
	delta_phase[1] = math::constrain(delta_phase[1], -delta_limit, delta_limit);
	const float motor_phase[2] {
		math::constrain(sqrtf(math::max((u_sum - delta_phase[0]) * 0.5f, 0.f)
			/ math::max(_b, 1e-9f)) + r, 0.f, _omega_max),
		math::constrain(sqrtf(math::max((u_sum + delta_phase[1]) * 0.5f, 0.f)
			/ math::max(_b, 1e-9f)) + r, 0.f, _omega_max)
	};

	for (int motor = 0; motor < 2; motor++) {
		out.motor_sync_target[motor] = motor_phase[motor] - motor_base_value;
		out.motor_sync_command[motor] = out.motor_gain_command[motor]
			* out.motor_sync_target[motor];

		if (!_enable_sp_motor_compensation) {
			out.motor_slow_command[motor] = motor_base_value;
			out.motor_sync_command[motor] = motor_des[motor] - motor_base_value;
			out.motor_phase_command[motor] = 0.f;
			out.motor_gain_command[motor] = 1.f;
		}

		out.motor_prelimit[motor] = _enable_sp_motor_compensation ?
			(out.motor_slow_command[motor] + out.motor_sync_command[motor]) : motor_des[motor];
		const float desired_correction = out.motor_prelimit[motor] - motor_des[motor];
		_motor_compensation_state.correction[motor] = moveTowards(
			_motor_compensation_state.correction[motor], desired_correction,
			_motor_compensation_correction_rate[motor] * step_dt,
			out.motor_correction_rate_limited[motor]);
		out.motor_correction[motor] = _motor_compensation_state.correction[motor];

		const float unbounded_command = motor_des[motor]
			+ _motor_compensation_state.correction[motor];
		out.motor_hard_limited[motor] = unbounded_command < 0.f
			|| unbounded_command > _omega_max;
		const float bounded_command = math::constrain(unbounded_command, 0.f, _omega_max);
		_motor_compensation_state.applied[motor] = moveTowards(
			_motor_compensation_state.applied[motor], bounded_command,
			_motor_command_rate_limit * step_dt,
			out.motor_output_rate_limited[motor]);
		motor_cmd_positive[motor] = _motor_compensation_state.applied[motor];
	}

	// The hardware boundary uses a positive actuator command. The ESC is
	// configured so positive turns both rotors counter-clockwise from above.
	out.omega1_cmd = motor_cmd_positive[0];
	out.omega2_cmd = motor_cmd_positive[1];
	out.T1_cmd = T1_cmd;
	out.T2_cmd = T2_cmd;
	out.rate_sp[0] = rate_d[0];
	out.rate_sp[1] = rate_d[1];
	out.rate_sp_dot[0] = xc.rate_sp_dot[0];
	out.rate_sp_dot[1] = xc.rate_sp_dot[1];
	out.virtual_accel_des[0] = u_inner_des[0];
	out.virtual_accel_des[1] = u_inner_des[1];
	out.virtual_accel_cmd[0] = u_inner_cmd[0];
	out.virtual_accel_cmd[1] = u_inner_cmd[1];
	out.gyro_coupling[0] = a12;
	out.gyro_coupling[1] = a21;
	out.torque_sp[0] = tau_x_d;
	out.torque_sp[1] = tau_y_d;
	out.alpha_raw[0] = alpha_raw[0];
	out.alpha_raw[1] = alpha_raw[1];
	out.thrust_sum_cmd = u_sum;
	out.delta_unadvanced = delta_unadvanced;
	out.delta_raw = delta_raw;
	out.delta_cmd = delta;
	out.instantaneous_torque_y_cmd = _l * (T1_cmd - T2_cmd);
	out.thrust_axis_error_E = Gamma.cross(Gamma_d);
	out.phase_chi = chi;
	out.phase_rate = chi_dot;
	out.phase_chi_mod = phase_chi_mod;
	out.carrier_phase_lead = carrier_phase_lead;
	out.carrier_phase_gain = carrier_phase_gain;
	out.motor_common_target = motor_base_value;
	out.motor_compensation_blend = compensation_blend;
	return;

}

void MyController::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	const uint64_t now_us = hrt_absolute_time();

	if (_birotor_state_sub.updated()) {
		_birotor_state_sub.copy(&_birotor_state);
	}

	if (_manual_sub.updated()) {
		_manual_sub.copy(&_manual);
	}

	if (_armed_sub.updated()) {
		_armed_sub.copy(&_armed);
	}

	if (_battery_status_sub.updated()) {
		_battery_status_sub.copy(&_battery_status);
	}

	esc_status_s esc_status{};

	if (_esc_status_sub.update(&esc_status) && esc_status.esc_count >= 2) {
		_esc_online_flags = esc_status.esc_online_flags;

		for (int motor = 0; motor < 2; motor++) {
			_esc_voltage[motor] = esc_status.esc[motor].esc_voltage;
			_esc_current[motor] = esc_status.esc[motor].esc_current;
			_esc_temperature[motor] = esc_status.esc[motor].esc_temperature;
		}

		const float rpm1 = static_cast<float>(esc_status.esc[0].esc_rpm);
		const float rpm2 = static_cast<float>(esc_status.esc[1].esc_rpm);
		const uint64_t rpm1_timestamp_us = (esc_status.esc[0].timestamp != 0) ?
			esc_status.esc[0].timestamp : esc_status.timestamp;
		const uint64_t rpm2_timestamp_us = (esc_status.esc[1].timestamp != 0) ?
			esc_status.esc[1].timestamp : esc_status.timestamp;

		/*
		 * 反馈转速统一到本控制器的符号约定：
		 * 从正上方看，逆时针转子转速在 FRD 中为负。
		 *
		 * 有些电调只反馈正的 RPM 幅值，
		 * 所以这里使用 -fabsf(...)，保证控制器内部看到的是负转速。
		 */
		if (PX4_ISFINITE(rpm1)) {
			_motor1_rpm_meas = kControllerRotorSpinSign * fabsf(rpm1);
			_motor1_rpm_timestamp_us = rpm1_timestamp_us;
		}

		if (PX4_ISFINITE(rpm2)) {
			_motor2_rpm_meas = kControllerRotorSpinSign * fabsf(rpm2);
			_motor2_rpm_timestamp_us = rpm2_timestamp_us;
		}
	}

	// Use only the two per-ESC DroneCAN RPM values; a single generic RPM topic
	// cannot represent the two independent rotors.
	float dt = 0.004f;

	if (_last_ctrl_time_us != 0) {
		dt = (now_us - _last_ctrl_time_us) * 1e-6f;
		dt = math::constrain(dt, 0.002f, 0.05f);
	}

	_last_ctrl_time_us = now_us;

	const bool armed = _armed.armed;

	if (!armed) {
		resetControllerState();
		resetMotorCompensationState();
		_control_start_time_us = 0;

		_last_omega1_controller = 0.f;
		_last_omega2_controller = 0.f;

		_attitude_disarm_sent = false;

		publishStoppedMotors(now_us);
		return;
	}

	/*
	 * ==============================================================
	 * 使用 birotor_estimator_state 替代原 EKF2 状态
	 * ==============================================================
	 *
	 * 约定：
	 * 1. q[0..3] = [w, x, y, z]
	 * 2. angular_velocity[0..2] = [p, q, r]，单位 rad/s
	 * 3. position[2] / velocity[2] 已经是 Z 轴向下为正
	 * 4. timestamp 是 PX4 开机时间轴，不能是 UNIX 网络时间
	 */

	const float q0 = _birotor_state.q[0];
	const float q1 = _birotor_state.q[1];
	const float q2 = _birotor_state.q[2];
	const float q3 = _birotor_state.q[3];

	const bool estimator_time_valid =
		(_birotor_state.timestamp != 0) &&
		(now_us >= _birotor_state.timestamp) &&
		((now_us - _birotor_state.timestamp) < kEstimatorMaxAgeUs);

	const bool estimator_q_finite =
		PX4_ISFINITE(q0) &&
		PX4_ISFINITE(q1) &&
		PX4_ISFINITE(q2) &&
		PX4_ISFINITE(q3);

	const float q_norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);

	const bool estimator_q_norm_valid =
		estimator_q_finite &&
		PX4_ISFINITE(q_norm) &&
		(q_norm > 0.5f) &&
		(q_norm < 1.5f);

	const bool estimator_omega_valid =
		PX4_ISFINITE(_birotor_state.angular_velocity[0]) &&
		PX4_ISFINITE(_birotor_state.angular_velocity[1]) &&
		PX4_ISFINITE(_birotor_state.angular_velocity[2]);

	const bool estimator_valid =
		_birotor_state.valid &&
		_birotor_state.mocap_valid &&
		_birotor_state.gyro_valid &&
		_birotor_state.bias_valid &&
		estimator_time_valid &&
		estimator_q_norm_valid &&
		estimator_omega_valid;

	if (!estimator_valid) {
		const bool controller_interrupted = (_control_start_time_us != 0);

		// Arm 后 gyro 偏置初始化的 2 s 内，以及 Mocap/gyro 失效时，
		// 必须保持两个电机为零，否则无法完成真正的静止初始化。
		resetControllerState();
		resetMotorCompensationState();
		_control_start_time_us = 0;

		_last_omega1_controller = 0.f;
		_last_omega2_controller = 0.f;

		publishStoppedMotors(now_us);

		// Bias initialization happens before the controller starts and is allowed
		// to complete normally. Any estimator loss after motor output has started
		// aborts the run instead of silently restarting it later.
		if (controller_interrupted && !_attitude_disarm_sent) {
			vehicle_command_s vcmd{};
			vcmd.timestamp = now_us;
			vcmd.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
			vcmd.param1 = 0.f;
			vcmd.target_system = 1;
			vcmd.target_component = 1;
			vcmd.source_system = 1;
			vcmd.source_component = 1;
			vcmd.from_external = false;
			_vehicle_command_pub.publish(vcmd);
			_attitude_disarm_sent = true;
			PX4_WARN("attitude controller aborted: estimator invalid, disarm requested");
		}

		if ((now_us - _last_invalid_warn_us) > 1000000) {
			const float estimator_age_s =
				(_birotor_state.timestamp != 0 && now_us >= _birotor_state.timestamp) ?
				((now_us - _birotor_state.timestamp) * 1e-6f) : 999.f;

			PX4_WARN("estimator invalid, motors held at zero: valid=%d mocap=%d gyro=%d bias=%d age=%.3f qn=%.3f",
				 (int)_birotor_state.valid,
				 (int)_birotor_state.mocap_valid,
				 (int)_birotor_state.gyro_valid,
				 (int)_birotor_state.bias_valid,
				 (double)estimator_age_s,
				 (double)q_norm);

			_last_invalid_warn_us = now_us;
		}

		return;
	}

	float q_normed[4] {};
	q_normed[0] = q0 / q_norm;
	q_normed[1] = q1 / q_norm;
	q_normed[2] = q2 / q_norm;
	q_normed[3] = q3 / q_norm;

	matrix::Quatf q_est(q_normed);
	const matrix::Eulerf euler(q_est);

	// 滚转角 / 俯仰角超过 30 度时，立即 disarm 并停止两个电机
	const float attitude_disarm_limit_rad = 60.0f * M_PI_F / 180.0f;

	const float roll_abs = fabsf(euler.phi());
	const float pitch_abs = fabsf(euler.theta());

	// Latch the stop after the first attitude-limit event.  Without the latch,
	// a spinning vehicle crosses the per-axis Euler-angle limit repeatedly and
	// alternates between the safety output and the normal controller output.
	// The latch is cleared only in the !armed branch above.
	if (_attitude_disarm_sent ||
	    (roll_abs > attitude_disarm_limit_rad) ||
	    (pitch_abs > attitude_disarm_limit_rad)) {

		if (!_attitude_disarm_sent) {
			vehicle_command_s vcmd{};
			vcmd.timestamp = now_us;

			// MAV_CMD_COMPONENT_ARM_DISARM
			// param1 = 0 表示 disarm
			vcmd.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
			vcmd.param1 = 0.0f;
			vcmd.param2 = 0.0f;

			vcmd.target_system = 1;
			vcmd.target_component = 1;
			vcmd.source_system = 1;
			vcmd.source_component = 1;
			vcmd.from_external = false;

			_vehicle_command_pub.publish(vcmd);
			_attitude_disarm_sent = true;

			PX4_WARN("attitude limit exceeded: roll=%.1f deg pitch=%.1f deg, disarm",
				 (double)(euler.phi() * 180.0f / M_PI_F),
				 (double)(euler.theta() * 180.0f / M_PI_F));
		}

		// 立即清零控制器内部状态
		resetControllerState();
		resetMotorCompensationState();
		_control_start_time_us = 0;

		_last_omega1_controller = 0.f;
		_last_omega2_controller = 0.f;

		// 立即停止本模块发给两个电机的输出。
		publishStoppedMotors(now_us);

		return;
	}

	const float p = _birotor_state.angular_velocity[0];
	const float q = _birotor_state.angular_velocity[1];
	const float r = _birotor_state.angular_velocity[2];

	if (_control_start_time_us == 0) {
		resetControllerState();
		resetMotorCompensationState();
		_control_start_time_us = now_us;
		PX4_INFO("MATLAB v5 attitude controller started (SPC + motor feed-forward)");
	}

	const float controller_time_s = (now_us - _control_start_time_us) * 1e-6f;

	const bool rpm1_fresh = (_motor1_rpm_timestamp_us != 0)
		&& (now_us >= _motor1_rpm_timestamp_us)
		&& ((now_us - _motor1_rpm_timestamp_us) <= 120000);
	const bool rpm2_fresh = (_motor2_rpm_timestamp_us != 0)
		&& (now_us >= _motor2_rpm_timestamp_us)
		&& ((now_us - _motor2_rpm_timestamp_us) <= 120000);
	const bool rpm1_valid = rpm1_fresh
		&& PX4_ISFINITE(_motor1_rpm_meas)
		&& (fabsf(_motor1_rpm_meas) >= _min_rpm_for_feedback);
	const bool rpm2_valid = rpm2_fresh
		&& PX4_ISFINITE(_motor2_rpm_meas)
		&& (fabsf(_motor2_rpm_meas) >= _min_rpm_for_feedback);
	const float omega1_feedback = rpm1_valid ?
		(_motor1_rpm_meas * 2.f * M_PI_F / 60.f) : NAN;
	const float omega2_feedback = rpm2_valid ?
		(_motor2_rpm_meas * 2.f * M_PI_F / 60.f) : NAN;

	ControllerInput xp{};
	xp.phi = euler.phi();
	xp.theta = euler.theta();
	xp.psi = euler.psi();

	xp.p = p;
	xp.q = q;
	xp.r = r;

	// The active controller contains no simulated motor plant. Fresh per-ESC
	// DroneCAN feedback supplies rotor angular momentum; between telemetry
	// samples the last command is the deterministic fallback.
	xp.omega1 = rpm1_valid ? omega1_feedback : _last_omega1_controller;
	xp.omega2 = rpm2_valid ? omega2_feedback : _last_omega2_controller;

	ControllerCommand cmd{};

	if (_manual.valid) {
		// 左侧摇杆二维位置 -> 合力方向
		// 默认用 manual.yaw / manual.pitch。
		// 若你的物理左摇杆不是 yaw/pitch，需要在 QGC Radio Setup 中重新映射。
		const float stick_x = math::constrain(_manual.yaw, -1.f, 1.f);
		const float stick_y = math::constrain(_manual.pitch, -1.f, 1.f);

		// PX4 defines positive manual pitch as stick forward / nose down.
		const float tilt_x = -stick_y * _max_tilt_angle;
		const float tilt_y = -stick_x * _max_tilt_angle;

		const float x = tanf(tilt_x);
		const float y = tanf(tilt_y);

		/*
		 * Z 轴向下：
		 * 这里保持第三项为 +1，不要改成 -1。
		 */
		matrix::Vector3f zd_cmd_E(x, y, 1.f);
		zd_cmd_E = matrix::Vector3f(0.f, 0.f, 1.f);
		// const float n = zd_cmd_E.norm();

		// if (n > 1e-6f) {
		// 	zd_cmd_E /= n;

		// } else {
		// 	zd_cmd_E = matrix::Vector3f(0.f, 0.f, 1.f);
		// }

		cmd.zd_cmd_E = zd_cmd_E;

		// 右侧摇杆上下 -> 合力大小
		// throttle: [-1, 1] -> [0, 1]
		const float thr01 = 0.5f * (math::constrain(_manual.throttle, -1.f, 1.f) + 1.f);

		const float u1_min = _u1_min_factor * _m * _g;
		const float u1_max = _u1_max_factor * _m * _g;

		cmd.u1_ref = u1_min + thr01 * (u1_max - u1_min);

	} else {
		cmd.zd_cmd_E = matrix::Vector3f(0.f, 0.f, 1.f);
		cmd.u1_ref =0;               //////无遥控器信号的时候推力为零
	}


	const matrix::Vector3f raw_zd_dot = (cmd.zd_cmd_E - _zd_prev_E) / dt;

	const float tau_dot = 1.f / (2.f * M_PI_F * math::max(_zd_dot_lpf_hz, 0.1f));
	const float alpha_dot = dt / (tau_dot + dt);

	const matrix::Vector3f zd_dot_f =
		_zd_dot_prev_E + alpha_dot * (raw_zd_dot - _zd_dot_prev_E);

	cmd.zd_dot_cmd_E = zd_dot_f;

	_zd_prev_E = cmd.zd_cmd_E;
	_zd_dot_prev_E = zd_dot_f;

	ControllerOutput ctrl_out{};
	controllerStep(controller_time_s, dt, xp, cmd, _xc, ctrl_out);

	/*
	 * ==============================================================
	 * Live MATLAB-v5 controller output
	 * ==============================================================
	 *
	 * controllerStep() keeps positive actuator-command magnitudes internally.
	 * Positive output makes the ESC turn both rotors counter-clockwise from
	 * above. Rotor feedback is converted separately to negative FRD angular
	 * velocity before it enters controllerStep().
	 */
	const float omega1_target = ctrl_out.motor_target[0];
	const float omega2_target = ctrl_out.motor_target[1];
	const float omega_common_target = ctrl_out.motor_common_target;
	const float omega1_applied = ctrl_out.omega1_cmd;
	const float omega2_applied = ctrl_out.omega2_cmd;
	const bool compensation_enabled = _enable_sp_motor_compensation;
	const bool synchronous_compensation_enabled = compensation_enabled
		&& (ctrl_out.motor_compensation_blend > 0.f)
		&& (fabsf(ctrl_out.motor_sync_target[0]) > 1e-3f
		    || fabsf(ctrl_out.motor_sync_target[1]) > 1e-3f);
	const bool hard_limited[2] {
		ctrl_out.motor_hard_limited[0], ctrl_out.motor_hard_limited[1]
	};
	const bool output_rate_limited[2] {
		ctrl_out.motor_output_rate_limited[0], ctrl_out.motor_output_rate_limited[1]
	};
	const bool correction_rate_limited[2] {
		ctrl_out.motor_correction_rate_limited[0], ctrl_out.motor_correction_rate_limited[1]
	};
	const float motor1_norm = math::constrain(omega1_applied / _omega_max, 0.f, 1.f);
	const float motor2_norm = math::constrain(omega2_applied / _omega_max, 0.f, 1.f);

	// If ESC telemetry is temporarily unavailable, retain the controller-side
	// sign rather than feeding the positive actuator command back as rotor state.
	_last_omega1_controller = kControllerRotorSpinSign * omega1_applied;
	_last_omega2_controller = kControllerRotorSpinSign * omega2_applied;

	actuator_motors_s motors{};
	motors.timestamp = now_us;
	motors.timestamp_sample = now_us;

	// Reversible mapping keeps zero at neutral, but active commands are positive.
	static_assert(kMotor01ReversibleFlags == 0x0003, "Motor0 and Motor1 reversible flags should be 0x0003");
	motors.reversible_flags = kMotor01ReversibleFlags;

	for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; i++) {
		motors.control[i] = NAN;
	}

	motors.control[0] = motor1_norm;
	motors.control[1] = motor2_norm;

	_actuator_motors_pub.publish(motors);

	// Controller-only diagnostics. Estimator and motor paths are recorded in
	// birotor_estimator_state and motor_compensation_status respectively.
	my_controller_status_s st{};
	st.timestamp = now_us;
	st.timestamp_sample = _birotor_state.timestamp_sample;
	st.phi = xp.phi;
	st.theta = xp.theta;
	st.psi = xp.psi;
	st.rate_p = xp.p;
	st.rate_q = xp.q;
	st.rate_r = xp.r;
	for (int i = 0; i < 3; i++) {
		st.thrust_axis_sp[i] = cmd.zd_cmd_E(i);
		st.thrust_axis_sp_dot[i] = cmd.zd_dot_cmd_E(i);
		st.thrust_axis_error[i] = ctrl_out.thrust_axis_error_E(i);
	}
	st.thrust_sum_ref = cmd.u1_ref;
	st.rate_sp_p = ctrl_out.rate_sp[0];
	st.rate_sp_q = ctrl_out.rate_sp[1];
	st.rate_error_p = ctrl_out.rate_sp[0] - xp.p;
	st.rate_error_q = ctrl_out.rate_sp[1] - xp.q;
	st.rate_sp_dot_p = ctrl_out.rate_sp_dot[0];
	st.rate_sp_dot_q = ctrl_out.rate_sp_dot[1];
	st.virtual_accel_des_p = ctrl_out.virtual_accel_des[0];
	st.virtual_accel_des_q = ctrl_out.virtual_accel_des[1];
	st.virtual_accel_cmd_p = ctrl_out.virtual_accel_cmd[0];
	st.virtual_accel_cmd_q = ctrl_out.virtual_accel_cmd[1];
	st.gyro_coupling_p_from_q = ctrl_out.gyro_coupling[0];
	st.gyro_coupling_q_from_p = ctrl_out.gyro_coupling[1];
	st.torque_sp_x = ctrl_out.torque_sp[0];
	st.torque_sp_y = ctrl_out.torque_sp[1];
	st.alpha_raw_cos = ctrl_out.alpha_raw[0];
	st.alpha_raw_sin = ctrl_out.alpha_raw[1];
	st.alpha_cos = _xc.alpha[0];
	st.alpha_sin = _xc.alpha[1];
	st.phase_chi = ctrl_out.phase_chi;
	st.phase_rate = ctrl_out.phase_rate;
	st.phase_chi_mod = ctrl_out.phase_chi_mod;
	st.carrier_phase_lead = ctrl_out.carrier_phase_lead;
	st.carrier_phase_gain = ctrl_out.carrier_phase_gain;
	st.delta_unadvanced = ctrl_out.delta_unadvanced;
	st.delta_raw = ctrl_out.delta_raw;
	st.delta_cmd = ctrl_out.delta_cmd;
	st.thrust_sum_cmd = ctrl_out.thrust_sum_cmd;
	st.thrust1_cmd = ctrl_out.T1_cmd;
	st.thrust2_cmd = ctrl_out.T2_cmd;
	st.instantaneous_torque_y_cmd = ctrl_out.instantaneous_torque_y_cmd;
	st.flags = static_cast<uint8_t>(
		(ctrl_out.rate_sp_limited[0] ? (1u << 0) : 0u)
		| (ctrl_out.rate_sp_limited[1] ? (1u << 1) : 0u)
		| (ctrl_out.accel_limited[0] ? (1u << 2) : 0u)
		| (ctrl_out.accel_limited[1] ? (1u << 3) : 0u)
		| (ctrl_out.delta_limited ? (1u << 4) : 0u)
		| (ctrl_out.thrust_upper_limited ? (1u << 5) : 0u));

	motor_compensation_status_s comp_st{};
	comp_st.timestamp = now_us;
	comp_st.timestamp_sample = _birotor_state.timestamp_sample;
	comp_st.omega1_target = omega1_target;
	comp_st.omega2_target = omega2_target;
	comp_st.omega_common_target = omega_common_target;
	comp_st.omega1_sync_target = ctrl_out.motor_sync_target[0];
	comp_st.omega2_sync_target = ctrl_out.motor_sync_target[1];
	comp_st.omega1_slow_inverse = ctrl_out.motor_slow_inverse[0];
	comp_st.omega2_slow_inverse = ctrl_out.motor_slow_inverse[1];
	comp_st.omega1_slow_command = ctrl_out.motor_slow_command[0];
	comp_st.omega2_slow_command = ctrl_out.motor_slow_command[1];
	comp_st.omega1_sync_command = ctrl_out.motor_sync_command[0];
	comp_st.omega2_sync_command = ctrl_out.motor_sync_command[1];
	comp_st.omega1_prelimit = ctrl_out.motor_prelimit[0];
	comp_st.omega2_prelimit = ctrl_out.motor_prelimit[1];
	comp_st.omega1_command = omega1_applied;
	comp_st.omega2_command = omega2_applied;
	comp_st.omega1_meas = rpm1_valid ? omega1_feedback : NAN;
	comp_st.omega2_meas = rpm2_valid ? omega2_feedback : NAN;
	comp_st.motor1_norm = motor1_norm;
	comp_st.motor2_norm = motor2_norm;
	comp_st.correction1 = ctrl_out.motor_correction[0];
	comp_st.correction2 = ctrl_out.motor_correction[1];
	comp_st.beta_slow = _motor_compensation_slow_beta;
	comp_st.beta_amplitude = _motor_compensation_amplitude_beta;
	comp_st.beta_phase = _motor_compensation_phase_beta;
	comp_st.compensation_blend = ctrl_out.motor_compensation_blend;
	comp_st.sync_gain_ideal1 = ctrl_out.motor_gain_ideal[0];
	comp_st.sync_gain_ideal2 = ctrl_out.motor_gain_ideal[1];
	comp_st.sync_gain_command1 = ctrl_out.motor_gain_command[0];
	comp_st.sync_gain_command2 = ctrl_out.motor_gain_command[1];
	comp_st.phase_lead_ideal1 = ctrl_out.motor_phase_ideal[0];
	comp_st.phase_lead_ideal2 = ctrl_out.motor_phase_ideal[1];
	comp_st.phase_lead_command1 = ctrl_out.motor_phase_command[0];
	comp_st.phase_lead_command2 = ctrl_out.motor_phase_command[1];
	comp_st.phase_rate = ctrl_out.phase_rate;
	comp_st.phase_chi = ctrl_out.phase_chi;
	comp_st.esc_voltage1 = _esc_voltage[0];
	comp_st.esc_voltage2 = _esc_voltage[1];
	comp_st.esc_current1 = _esc_current[0];
	comp_st.esc_current2 = _esc_current[1];
	comp_st.esc_temperature1 = _esc_temperature[0];
	comp_st.esc_temperature2 = _esc_temperature[1];
	const bool battery_fresh = _battery_status.timestamp != 0
		&& now_us >= _battery_status.timestamp
		&& (now_us - _battery_status.timestamp) <= 2000000;
	comp_st.battery_voltage = battery_fresh ? _battery_status.voltage_v : NAN;
	comp_st.battery_current = battery_fresh ? _battery_status.current_a : NAN;
	comp_st.battery_remaining = battery_fresh ? _battery_status.remaining : NAN;
	comp_st.esc_online_flags = _esc_online_flags;
	comp_st.flags = static_cast<uint8_t>(
		(compensation_enabled ? (1u << 0) : 0u)
		| (synchronous_compensation_enabled ? (1u << 1) : 0u)
		| (rpm1_valid ? (1u << 2) : 0u)
		| (rpm2_valid ? (1u << 3) : 0u)
		| (hard_limited[0] ? (1u << 4) : 0u)
		| (hard_limited[1] ? (1u << 5) : 0u)
		| ((correction_rate_limited[0] || output_rate_limited[0]) ? (1u << 6) : 0u)
		| ((correction_rate_limited[1] || output_rate_limited[1]) ? (1u << 7) : 0u));

	_my_controller_status_pub.publish(st);
	_motor_compensation_status_pub.publish(comp_st);
}

int MyController::task_spawn(int argc, char *argv[])
{
	MyController *instance = new MyController();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int MyController::print_status()
{
	PX4_INFO("my_controller running");
	PX4_INFO("rpm1=%.1f rpm2=%.1f",
		 (double)_motor1_rpm_meas,
		 (double)_motor2_rpm_meas);
	PX4_INFO("controller rotor estimate omega1=%.1f omega2=%.1f rad/s",
		 (double)_last_omega1_controller,
		 (double)_last_omega2_controller);
	PX4_INFO("alpha=(%.4f %.4f), rate_sp=(%.3f %.3f), rate_sp_dot=(%.3f %.3f)",
		 (double)_xc.alpha[0],
		 (double)_xc.alpha[1],
		 (double)_xc.rate_sp_prev[0],
		 (double)_xc.rate_sp_prev[1],
		 (double)_xc.rate_sp_dot[0],
		 (double)_xc.rate_sp_dot[1]);
	PX4_INFO("MATLAB v5 S2/SPC attitude controller, Ts=4 ms, motor feed-forward=%d",
		 (int)_enable_sp_motor_compensation);
	PX4_INFO("kR=%.4f kD=(%.4f %.4f)",
		 (double)_sp_k_R, (double)_sp_k_D[0], (double)_sp_k_D[1]);
	PX4_INFO("carrier phase compensation=%d tau_hat=%.3f s lead_max=%.1f deg",
		 (int)_enable_sp_phase_lead_comp,
		 (double)_sp_phase_tau_hat,
		 (double)(_sp_phase_lead_max * 180.f / M_PI_F));
	PX4_INFO("identified motors: K=(%.3f %.3f), tau=(%.4f %.4f) s",
		 (double)_motor_compensation_gain[0], (double)_motor_compensation_gain[1],
		 (double)_motor_compensation_tau[0], (double)_motor_compensation_tau[1]);
	PX4_INFO("motor beta: slow=%.2f amplitude=%.2f phase=%.2f",
		 (double)_motor_compensation_slow_beta,
		 (double)_motor_compensation_amplitude_beta,
		 (double)_motor_compensation_phase_beta);

	PX4_INFO("estimator valid=%d mocap=%d gyro=%d bias=%d",
		 (int)_birotor_state.valid,
		 (int)_birotor_state.mocap_valid,
		 (int)_birotor_state.gyro_valid,
		 (int)_birotor_state.bias_valid);

	return 0;
}

int MyController::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int MyController::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Single-axis birotor controller.

State source:
- subscribe birotor_estimator_state
- q[0:3] is converted to Euler angle phi/theta/psi
- angular_velocity[0:3] is used as body rates p/q/r
- z axis convention is positive down

Pilot command/throttle:
- horizontal and vertical position control are disabled
- manual.yaw / manual.pitch -> desired thrust-axis direction
- manual.throttle -> total thrust magnitude, 0.0mg to 2.5mg (controller cap 2.2mg)
- position and velocity do not enter the controller

Attitude control:
- 250 Hz MATLAB v5 S2 direction controller and structure-preserving rate law
- independent geometric spin phase chi; no yaw-angle tracking loop
- phase-synchronous differential thrust with log-identified per-motor feed-forward compensation
- attitude/rates come only from birotor_estimator_state
- no trajectory loop, position loop, or simulated vehicle/motor plant is embedded

Output:
- publish actuator_motors[0:1] as positive normalized commands
- CAN1/motor1 is at +x_B; CAN2/motor2 is at -x_B
- from above both motors turn counter-clockwise while body reaction spin is clockwise (r>0)
- my_controller_status contains only SPC attitude-controller signals
- motor_compensation_status contains the identified-model compensation path
- positive motor command produces counter-clockwise rotor rotation and upward thrust
- rotor speed passed into the controller is negative in the FRD convention
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("my_controller", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int my_controller_main(int argc, char *argv[])
{
	return MyController::main(argc, argv);
}
