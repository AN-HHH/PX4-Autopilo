#include "my_controller.hpp"

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>

#include <cmath>

namespace
{
// 本控制器的ESC存储约定：负转速命令 / 反转通道 = 产生向上升力。
// 如果以后又改回“正转速产生向上升力”，只需要把这里改成 1.f。
static constexpr float kUpwardLiftSpinSign = -1.f;

/*
 * log_4_2026-7-26-14-01-40 contains a coherent 10.5 Hz mode in p/q, the
 * requested differential torque, the command sent to actuator_motors and the
 * measured motor-speed difference. A narrow Q=3 notch at 100 Hz suppresses
 * that parasitic feedback path while changing the 1.37 Hz spin-synchronous
 * control component by less than 0.01 dB and about 2.6 degrees.
 *
 * Coefficients use the direct-form convention
 *
 *   y[k] = b0*x[k] + b1*x[k-1] + b2*x[k-2]
 *          - a1*y[k-1] - a2*y[k-2].
 */
static constexpr float kRateNotchB0 = 0.9005755353f;
static constexpr float kRateNotchB1 = -1.4231885464f;
static constexpr float kRateNotchB2 = 0.9005755353f;
static constexpr float kRateNotchA1 = -1.4231885464f;
static constexpr float kRateNotchA2 = 0.8011510706f;

// TEST-RIG ONLY. The gimbal pivot is below the vehicle centre of mass, so the
// rig adds an inverted-pendulum gravity torque that does not exist in free
// flight. It is logged for verification but is not added as feed-forward.
static constexpr bool kEnableGimbalGravityCompensation = true;

// The identified motor model is used only as a timestamp-corrected current-speed
// observer. Per-motor dynamic inversion is disabled.
// actuator_motors[0] 和 actuator_motors[1] 允许输出负值。
// 负值输出是否真正让电调反转，还取决于后端 UAVCAN / ESC 是否支持反转命令。
static constexpr int kMotor01ReversibleFlags = (1 << 0) | (1 << 1);

// birotor_estimator_state 最大允许延迟。
// 控制周期为 20 ms，这里先允许 200 ms。
// 如果你的 OptiTrack 链路稳定，可以改成 100000。
static constexpr uint64_t kEstimatorMaxAgeUs = 200000;
}

MyController::MyController() :
	ModuleParams(nullptr),
	px4::ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl)
{
	resetControllerState();
}

bool MyController::init()
{
	// The supplied MATLAB controller and all of its discrete adaptation gains
	// are tuned for Ts_ctrl = 0.004 s.
	ScheduleOnInterval(4000);
	return true;
}

void MyController::resetControllerState()
{
	_xc = ControllerState{};

	// MATLAB initialization uses only Pctrl nominal parameters. There is no
	// Ptrue equivalent in this module.
	_xc.theta_p_hat[0] = (_Jy - _Jz) * _adapt_reg_scale[0];
	_xc.theta_p_hat[1] = -_Jr * _adapt_reg_scale[1];
	_xc.theta_q_hat[0] = (_Jz - _Jx) * _adapt_reg_scale[0];
	_xc.theta_q_hat[1] = _Jr * _adapt_reg_scale[1];
	_xc.rho_hat[0] = _rho_min[0];
	_xc.rho_hat[1] = _rho_min[1];
	_xc.beta_hat[0] = 1.f;
	_xc.beta_hat[1] = 1.f;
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

void MyController::resetMotorActuatorState(MotorActuatorState &state)
{
	state = MotorActuatorState{};
}

float MyController::motorOmegaEstimate(const MotorActuatorState &state,
				       const MotorActuatorModel &model) const
{
	return state.initialized ?
		math::constrain(model.measured_op + state.fast + state.slow, -_omega_max, 0.f) : 0.f;
}

float MyController::applyRateNotch(float input, BiquadState &state) const
{
	if (!state.initialized) {
		// Start at the current DC equilibrium so arming cannot create a filter
		// transient. This notch has exactly unity DC gain.
		state.x1 = input;
		state.x2 = input;
		state.y1 = input;
		state.y2 = input;
		state.initialized = true;
		return input;
	}

	const float output =
		kRateNotchB0 * input
		+ kRateNotchB1 * state.x1
		+ kRateNotchB2 * state.x2
		- kRateNotchA1 * state.y1
		- kRateNotchA2 * state.y2;

	state.x2 = state.x1;
	state.x1 = input;
	state.y2 = state.y1;
	state.y1 = output;
	return output;
}

void MyController::updateMotorActuatorState(MotorActuatorState &state,
					    const MotorActuatorModel &model,
					    float dt, uint64_t now_us,
					    float measured_omega,
					    uint64_t measurement_timestamp_us,
					    bool measurement_valid)
{
	const float total_gain = math::max(model.k_fast + model.k_slow, 1e-4f);
	const float fast_fraction = model.k_fast / total_gain;
	const float slow_fraction = model.k_slow / total_gain;

	if (!state.initialized) {
		// At reset the actual command is zero. Initializing at its model
		// equilibrium avoids a fictitious hover-speed transient at arming.
		const float input_delta = state.last_applied_cmd - model.command_op;
		state.fast = model.k_fast * input_delta;
		state.slow = model.k_slow * input_delta;
		state.initialized = true;

	} else {
		// Exact zero-order-hold discretization of both identified modes.
		const float dt_model = math::constrain(dt, 0.001f, 0.05f);
		const float input_delta = state.last_applied_cmd - model.command_op;
		const float a_fast = expf(-dt_model / model.tau_fast);
		const float a_slow = expf(-dt_model / model.tau_slow);

		state.fast = a_fast * state.fast
			     + (1.f - a_fast) * model.k_fast * input_delta;
		state.slow = a_slow * state.slow
			     + (1.f - a_slow) * model.k_slow * input_delta;
	}

	const bool measurement_time_valid = (measurement_timestamp_us != 0)
					 && (now_us >= measurement_timestamp_us)
					 && ((now_us - measurement_timestamp_us) <= 120000);
	const bool new_measurement = measurement_valid
				     && measurement_time_valid
				     && (measurement_timestamp_us != state.last_measurement_timestamp_us);

	if (new_measurement) {
		float predicted_at_measurement = motorOmegaEstimate(state, model);
		uint64_t best_time_error_us = static_cast<uint64_t>(-1);

		// ESC RPM arrives at about 20 Hz and is normally 20--25 ms old.
		// Compare it with the prediction at the same source timestamp so that
		// telemetry latency is not mistaken for physical motor lag.
		for (int i = 0; i < kMotorPredictionHistoryLength; i++) {
			const MotorPredictionSample &sample = state.history[i];

			if (sample.timestamp_us == 0) {
				continue;
			}

			const uint64_t time_error_us = (sample.timestamp_us > measurement_timestamp_us) ?
				(sample.timestamp_us - measurement_timestamp_us) :
				(measurement_timestamp_us - sample.timestamp_us);

			if (time_error_us < best_time_error_us) {
				best_time_error_us = time_error_us;
				predicted_at_measurement = sample.omega;
			}
		}

		const bool timestamp_usable = best_time_error_us <= 20000;

		if (!state.feedback_initialized) {
			// Align once immediately instead of waiting for the 2.25 s slow
			// state to settle when RPM feedback first becomes valid.
			const float innovation = measured_omega - motorOmegaEstimate(state, model);
			state.fast += fast_fraction * innovation;
			state.slow += slow_fraction * innovation;
			state.feedback_initialized = true;

		} else if (timestamp_usable) {
			const float innovation = math::constrain(measured_omega - predicted_at_measurement,
							 -_motor_observer_innovation_limit,
							 _motor_observer_innovation_limit);
			const float correction = _motor_observer_correction_gain * innovation;

			state.fast += fast_fraction * correction;
			state.slow += slow_fraction * correction;
		}

		state.last_measurement_timestamp_us = measurement_timestamp_us;
	}

	state.history[state.history_head].timestamp_us = now_us;
	state.history[state.history_head].omega = motorOmegaEstimate(state, model);
	state.history_head = (state.history_head + 1) % kMotorPredictionHistoryLength;
}

void MyController::adaptiveRobustControllerStep(float tk, float dt,
		const PlantState &xp, const ControllerCommand &cmd,
		ControllerState &xc, ControllerOutput &out)
{
	// This is the embedded form of controllerStep() from the supplied MATLAB
	// file. It reads measured/estimated states plus fixed nominal Pctrl values;
	// real inertia, rotor acceleration, disturbances and angular acceleration
	// are neither available nor used.
	const float phi = xp.phi;
	const float theta = xp.theta;
	const float psi = xp.psi;
	const float p = xp.p;
	const float q = xp.q;
	const float r = xp.r;
	const float omega1 = xp.omega1;
	const float omega2 = xp.omega2;
	const float step_dt = math::constrain(dt, 0.002f, 0.05f);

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

	const float weff1 = omega1 - r;
	const float weff2 = omega2 - r;
	const float T1 = kUpwardLiftSpinSign * _b * weff1 * fabsf(weff1);
	const float T2 = kUpwardLiftSpinSign * _b * weff2 * fabsf(weff2);
	const float u1 = T1 + T2;

	// Nominal yaw-rate derivative estimate. In particular, the MATLAB Ptrue
	// rotor-acceleration reaction term is deliberately not compensated here.
	const float tau_z_est = _kq * (weff1 * fabsf(weff1) + weff2 * fabsf(weff2));
	const float tau_yaw_aero_z = -_yaw_drag_d1 * r - _yaw_drag_d2 * r * fabsf(r);
	const float r_dot_est = ((_Jx - _Jy) * p * q + tau_z_est + tau_yaw_aero_z)
				/ math::max(_Jz, _eps_norm);

	matrix::Vector3f zd_E = cmd.zd_cmd_E;
	const float zd_norm = zd_E.norm();

	if (zd_norm > 1e-6f) {
		zd_E /= zd_norm;

	} else {
		zd_E = matrix::Vector3f(0.f, 0.f, 1.f);
	}

	const matrix::Vector3f c = R.transpose() * zd_E;
	const float c1 = c(0);
	const float c2 = c(1);
	const float c3 = c(2);
	const float c3_safe = copysignf(math::max(fabsf(c3), _c3_eps), c3);
	const matrix::Vector3f u_ff = R.transpose() * cmd.zd_dot_cmd_E;
	const matrix::Vector3f omega_B(p, q, r);
	const matrix::Vector3f c_dot = matrix::Vector3f(c.cross(omega_B)) + u_ff;
	const float c1_dot = c_dot(0);
	const float c2_dot = c_dot(1);
	const float c3_dot = c_dot(2);

	// The supplied tuned version intentionally sets u_ff_dot to zero.
	const float Np = r * c1 - u_ff(1) - _k_c2 * c2;
	const float Nq = r * c2 + u_ff(0) + _k_c1 * c1;
	float p_d = math::constrain(Np / c3_safe, -_pq_d_max[0], _pq_d_max[0]);
	float q_d = math::constrain(Nq / c3_safe, -_pq_d_max[1], _pq_d_max[1]);
	const float z_p = p - p_d;
	const float z_q = q - q_d;
	const float Np_dot = r_dot_est * c1 + r * c1_dot - _k_c2 * c2_dot;
	const float Nq_dot = r_dot_est * c2 + r * c2_dot + _k_c1 * c1_dot;
	float p_d_dot = (Np_dot * c3_safe - Np * c3_dot) / (c3_safe * c3_safe);
	float q_d_dot = (Nq_dot * c3_safe - Nq * c3_dot) / (c3_safe * c3_safe);
	p_d_dot = math::constrain(p_d_dot, -_pq_d_dot_max[0], _pq_d_dot_max[0]);
	q_d_dot = math::constrain(q_d_dot, -_pq_d_dot_max[1], _pq_d_dot_max[1]);

	const float omega_sum = omega1 + omega2;
	const float phi_p[2] {q * r / _adapt_reg_scale[0], omega_sum * q / _adapt_reg_scale[1]};
	const float phi_q[2] {p * r / _adapt_reg_scale[0], omega_sum * p / _adapt_reg_scale[1]};
	const float theta_p_nom[2] {
		(_Jy - _Jz) * _adapt_reg_scale[0], -_Jr * _adapt_reg_scale[1]
	};
	const float theta_q_nom[2] {
		(_Jz - _Jx) * _adapt_reg_scale[0], _Jr * _adapt_reg_scale[1]
	};
	const float f_p_hat = phi_p[0] * xc.theta_p_hat[0] + phi_p[1] * xc.theta_p_hat[1];
	const float f_q_hat = phi_q[0] * xc.theta_q_hat[0] + phi_q[1] * xc.theta_q_hat[1];
	const float v_p = p_d_dot - _k_p * z_p - c2 * c3;
	const float v_q = q_d_dot - _k_q * z_q + c1 * c3;
	const float tau_base[2] {
		-f_p_hat + _Jx * v_p - xc.d_hat[0],
		-f_q_hat + _Jy * v_q - xc.d_hat[1]
	};
	const float tau_rob[2] {
		-xc.rho_hat[0] * tanhf(z_p / _eps_rob[0]),
		-xc.rho_hat[1] * tanhf(z_q / _eps_rob[1])
	};
	const float adapt_start = _t_spinup + _adapt_start_delay;
	const float adapt_gain = 1.f - expf(-math::max(tk - adapt_start, 0.f)
						     / math::max(_adapt_ramp_tau, _eps_norm));
	const float tau_unsat[2] {
		xc.beta_hat[0] * tau_base[0] + adapt_gain * tau_rob[0],
		xc.beta_hat[1] * tau_base[1] + adapt_gain * tau_rob[1]
	};
	const float tau_x_d = math::constrain(tau_unsat[0], -_tau_xy_cmd_max[0], _tau_xy_cmd_max[0]);
	const float tau_y_d = math::constrain(tau_unsat[1], -_tau_xy_cmd_max[1], _tau_xy_cmd_max[1]);
	const float sat_x = tau_unsat[0] / math::max(_tau_xy_cmd_max[0], _eps_norm);
	const float sat_y = tau_unsat[1] / math::max(_tau_xy_cmd_max[1], _eps_norm);
	const float adapt_sat_scale = 1.f / (1.f + powf(sat_x, 4.f) + powf(sat_y, 4.f));
	const float adapt_eff = adapt_gain * adapt_sat_scale;
	const float z_ad[2] {
		copysignf(math::max(fabsf(z_p) - _adapt_deadzone[0], 0.f), z_p),
		copysignf(math::max(fabsf(z_q) - _adapt_deadzone[1], 0.f), z_q)
	};

	for (int axis = 0; axis < 2; axis++) {
		if (_enable_adaptive_robust) {
			const float phi_p_norm = phi_p[axis]
				/ (1.f + phi_p[0] * phi_p[0] + phi_p[1] * phi_p[1]);
			const float phi_q_norm = phi_q[axis]
				/ (1.f + phi_q[0] * phi_q[0] + phi_q[1] * phi_q[1]);
			const float theta_p_dot = adapt_eff
				* (_gamma_theta[axis] * phi_p_norm * z_ad[0]
				   - _sigma_theta * (xc.theta_p_hat[axis] - theta_p_nom[axis]));
			const float theta_q_dot = adapt_eff
				* (_gamma_theta[axis] * phi_q_norm * z_ad[1]
				   - _sigma_theta * (xc.theta_q_hat[axis] - theta_q_nom[axis]));
			const float d_dot = adapt_eff
				* (_gamma_d[axis] * z_ad[axis] - _sigma_d * xc.d_hat[axis]);
			const float rho_dot = adapt_eff
				* (_gamma_rho[axis] * fabsf(z_ad[axis])
				   - _sigma_rho * (xc.rho_hat[axis] - _rho_min[axis]));
			const float beta_dot = adapt_eff
				* (-_gamma_beta[axis] * z_ad[axis] * tau_base[axis]
				   - _sigma_beta * (xc.beta_hat[axis] - 1.f));

			xc.theta_p_hat[axis] += step_dt * theta_p_dot;
			xc.theta_q_hat[axis] += step_dt * theta_q_dot;
			xc.d_hat[axis] += step_dt * d_dot;
			xc.rho_hat[axis] += step_dt * rho_dot;
			xc.beta_hat[axis] += step_dt * beta_dot;
		}

		const float theta_p_lo = math::min(_theta_bound_factor * theta_p_nom[axis],
						      theta_p_nom[axis] / _theta_bound_factor);
		const float theta_p_hi = math::max(_theta_bound_factor * theta_p_nom[axis],
						      theta_p_nom[axis] / _theta_bound_factor);
		const float theta_q_lo = math::min(_theta_bound_factor * theta_q_nom[axis],
						      theta_q_nom[axis] / _theta_bound_factor);
		const float theta_q_hi = math::max(_theta_bound_factor * theta_q_nom[axis],
						      theta_q_nom[axis] / _theta_bound_factor);
		xc.theta_p_hat[axis] = math::constrain(xc.theta_p_hat[axis], theta_p_lo, theta_p_hi);
		xc.theta_q_hat[axis] = math::constrain(xc.theta_q_hat[axis], theta_q_lo, theta_q_hi);
		xc.d_hat[axis] = math::constrain(xc.d_hat[axis], -_d_hat_max[axis], _d_hat_max[axis]);
		xc.rho_hat[axis] = math::constrain(xc.rho_hat[axis], _rho_min[axis], _rho_max[axis]);
		xc.beta_hat[axis] = math::constrain(xc.beta_hat[axis], _beta_min[axis], _beta_max[axis]);
	}

	const matrix::Vector3f tau_perp_E = R * matrix::Vector3f(tau_x_d, tau_y_d, 0.f);
	const float a = sinf(theta) * sinf(phi);
	const float b = cosf(phi);
	const float det_m = a * a + b * b;
	float alpha_c_raw = 0.f;
	float alpha_s_raw = 0.f;

	if (PX4_ISFINITE(det_m) && det_m >= _det_eps
	    && PX4_ISFINITE(tau_perp_E(0)) && PX4_ISFINITE(tau_perp_E(1))) {
		alpha_c_raw = (2.f / (_l * det_m))
				  * (a * tau_perp_E(0) + b * tau_perp_E(1));
		alpha_s_raw = (2.f / (_l * det_m))
				  * (-b * tau_perp_E(0) + a * tau_perp_E(1));
	}

	if (!PX4_ISFINITE(alpha_c_raw) || !PX4_ISFINITE(alpha_s_raw)) {
		alpha_c_raw = 0.f;
		alpha_s_raw = 0.f;
	}

	alpha_c_raw = math::constrain(alpha_c_raw, -_alpha_max[0], _alpha_max[0]);
	alpha_s_raw = math::constrain(alpha_s_raw, -_alpha_max[1], _alpha_max[1]);
	xc.alpha_cf += step_dt * (-_lambda_alpha * (xc.alpha_cf - alpha_c_raw));
	xc.alpha_sf += step_dt * (-_lambda_alpha * (xc.alpha_sf - alpha_s_raw));
	xc.alpha_cf = math::constrain(xc.alpha_cf, -_alpha_max[0], _alpha_max[0]);
	xc.alpha_sf = math::constrain(xc.alpha_sf, -_alpha_max[1], _alpha_max[1]);
	xc.alpha_control_cf = xc.alpha_cf;
	xc.alpha_control_sf = xc.alpha_sf;
	xc.alpha_gravity_cf = 0.f;
	xc.alpha_gravity_sf = 0.f;

	float u1_ref = cmd.u1_ref;
	const matrix::Vector3f b3_E = R * matrix::Vector3f(0.f, 0.f, 1.f);

	if (_use_vertical_comp) {
		u1_ref = _m * _g / math::max(b3_E(2), _b3z_eps);
	}

	const float e_u = u1 - u1_ref;
	const float u1_cmd_unsat = u1_ref - _k_up * e_u - _k_ui * xc.eta_u;
	const float gain_spin = 1.f - expf(-math::max(tk - _t_spinup, 0.f) / 0.8f);
	float phase_lead = 0.f;
	float phase_gain = 1.f;
	float psi_mod = psi;

	if (_enable_phase_lead_comp && fabsf(r) >= _phase_comp_min_r) {
		phase_lead = math::min(atanf(fabsf(r) * _tau_m_hat), _phase_lead_max);
		phase_gain = math::min(sqrtf(1.f + powf(fabsf(r) * _tau_m_hat, 2.f)),
					     _phase_gain_max);
		psi_mod = psi + copysignf(phase_lead, r);
	}

	const float delta_raw = gain_spin * phase_gain
				* (xc.alpha_cf * cosf(psi_mod) + xc.alpha_sf * sinf(psi_mod));
	const float u1_max = _u1_controller_max_factor * _m * _g;
	const float u1_cmd_min = math::min(fabsf(delta_raw) + _u1_min_margin, u1_max);
	const float u1_cmd = math::constrain(u1_cmd_unsat, u1_cmd_min, u1_max);
	const float eta_u_dot = e_u + _k_aw * (u1_cmd - u1_cmd_unsat);
	xc.eta_u = math::constrain(xc.eta_u + step_dt * eta_u_dot, -_eta_u_max, _eta_u_max);
	const float delta = math::constrain(delta_raw,
					    -math::max(u1_cmd - 1e-6f, 0.f),
					     math::max(u1_cmd - 1e-6f, 0.f));

	/*
	 * MATLAB applies positive thrust along body +z. PX4 uses FRD and the two
	 * rotors produce upward force along body -z, so the differential allocation
	 * must be mirrored while preserving the MATLAB torque command:
	 *
	 *   tau_y = l*(T1-T2),  T1=(u1+Delta)/2, T2=(u1-Delta)/2.
	 *
	 * Negative stored ESC speed is a separate hardware-interface convention.
	 */
	const float T1_cmd = math::max((u1_cmd + delta) * 0.5f, 0.f);
	const float T2_cmd = math::max((u1_cmd - delta) * 0.5f, 0.f);
	const float weff1_cmd = kUpwardLiftSpinSign * sqrtf(math::max(T1_cmd / _b, 0.f));
	const float weff2_cmd = kUpwardLiftSpinSign * sqrtf(math::max(T2_cmd / _b, 0.f));
	const float previous_torque_command = xc.lqr_last_torque_cmd;
	const float tau_y_applied = _l * (T1_cmd - T2_cmd);
	xc.lqr_last_torque_cmd = tau_y_applied;
	xc.q_damping_filtered = q;
	xc.r_filtered = r;
	xc.lqr_tau_fast = 0.f;
	xc.lqr_tau_slow = 0.f;

	out.omega1_cmd = math::constrain(weff1_cmd + r, -_omega_max, 0.f);
	out.omega2_cmd = math::constrain(weff2_cmd + r, -_omega_max, 0.f);
	out.T1_cmd = T1_cmd;
	out.T2_cmd = T2_cmd;
	out.p_d = p_d;
	out.q_d = q_d;
	out.tau_x_d = tau_x_d;
	out.tau_y_d = tau_y_d;
	out.tau_x_applied = 0.f;
	out.tau_y_applied = tau_y_applied;
	out.u1_cmd = u1_cmd;
	out.delta = delta;
	out.z_p = z_p;
	out.z_q = z_q;
	out.alpha_c_raw = alpha_c_raw;
	out.alpha_s_raw = alpha_s_raw;
	out.delta_raw = delta_raw;
	out.adapt_gain = adapt_gain;
	out.phase_lead = phase_lead;
	out.phase_gain = phase_gain;

	for (int axis = 0; axis < 2; axis++) {
		out.tau_model[axis] = xc.beta_hat[axis] * tau_base[axis];
		out.tau_rob[axis] = adapt_gain * tau_rob[axis];
		out.theta_p_hat[axis] = xc.theta_p_hat[axis];
		out.theta_q_hat[axis] = xc.theta_q_hat[axis];
		out.d_hat[axis] = xc.d_hat[axis];
		out.rho_hat[axis] = xc.rho_hat[axis];
		out.beta_hat[axis] = xc.beta_hat[axis];
	}

	// Preserve all pre-existing status fields with compatible diagnostics.
	const matrix::Vector3f ex_E = R * matrix::Vector3f(1.f, 0.f, 0.f);
	const matrix::Vector3f ey_E = R * matrix::Vector3f(0.f, 1.f, 0.f);
	out.reduced_attitude_error_E = b3_E.cross(zd_E);
	out.angular_rate_sp_E = R * matrix::Vector3f(p_d, q_d, 0.f);
	out.angular_rate_error_E = R * matrix::Vector3f(p_d - p, q_d - q, 0.f);
	out.phase_sync_axis_E = cosf(phase_lead) * ey_E - copysignf(sinf(phase_lead), r) * ex_E;
	out.phase_sync_angle = copysignf(phase_lead, r);
	out.phase_sync_blend = gain_spin;
	out.phase_sync_torque_unconstrained = delta_raw;
	out.lqr_tau_est = _l * (T1 - T2);
	out.lqr_tau_fast = 0.f;
	out.lqr_tau_slow = 0.f;
	out.lqr_torque_cmd_prev = previous_torque_command;
	out.lqr_spin_schedule = fabsf(r);
	out.lqr_rotor_speed_schedule = fabsf(weff1) + fabsf(weff2);
	out.lqr_torque_effectiveness = 1.f;
	out.lqr_rate_p_notched = p;
	out.lqr_rate_q_notched = q;
	out.lqr_gain[0] = adapt_gain;
	out.lqr_gain[1] = _k_c1;
	out.lqr_gain[2] = _k_c2;
	out.lqr_gain[3] = _k_p;
	out.lqr_gain[4] = _k_q;
	out.lqr_gain[5] = phase_lead;
	out.lqr_gain[6] = math::max(fabsf(tau_rob[0]), fabsf(tau_rob[1]));
}

void MyController::controllerStep(float tk, float dt,
				  const PlantState &xp,
				  const ControllerCommand &cmd,
				  ControllerState &xc,
				  ControllerOutput &out)
{
	adaptiveRobustControllerStep(tk, dt, xp, cmd, xc, out);
	return;

#if 0 // Replaced by adaptiveRobustControllerStep; retained for log-history reference.
	/*
	 * Cascaded controller:
	 *
	 *   pilot attitude direction (in Run)
	 *     -> reduced-attitude P
	 *     -> transverse angular-rate P
	 *     -> spin-synchronous differential thrust
	 *     -> ESC internal speed loops.
	 *
	 * The former scheduled LQR is intentionally bypassed below.
	 */
	(void)tk;

	const float phi = xp.phi;
	const float theta = xp.theta;
	const float psi = xp.psi;
	const float p = xp.p;
	const float q = xp.q;
	const float r = xp.r;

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

	const float weff1 = xp.omega1 - r;
	const float weff2 = xp.omega2 - r;
	const float T1 = kUpwardLiftSpinSign * _b * weff1 * fabsf(weff1);
	const float T2 = kUpwardLiftSpinSign * _b * weff2 * fabsf(weff2);
	const float u1 = T1 + T2;

	const matrix::Vector3f ex_E = R * matrix::Vector3f(1.f, 0.f, 0.f);
	const matrix::Vector3f ey_E = R * matrix::Vector3f(0.f, 1.f, 0.f);
	const matrix::Vector3f b3_E = R * matrix::Vector3f(0.f, 0.f, 1.f);
	matrix::Vector3f zd_E = cmd.zd_cmd_E;
	const float nzd = zd_E.norm();

	if (nzd > 1e-6f) {
		zd_E /= nzd;

	} else {
		zd_E = matrix::Vector3f(0.f, 0.f, 1.f);
	}

	// Reduced-attitude P: yaw is deliberately absent.
	const matrix::Vector3f reduced_attitude_error_E = b3_E.cross(zd_E);
	matrix::Vector3f angular_rate_sp_E =
		_k_reduced_attitude * reduced_attitude_error_E;
	const float angular_rate_sp_norm = angular_rate_sp_E.norm();

	if (angular_rate_sp_norm > _max_transverse_rate) {
		angular_rate_sp_E *= _max_transverse_rate / angular_rate_sp_norm;
	}

	// Angular-rate P uses the estimator rates after the verified 10.5 Hz notch.
	const float p_feedback = applyRateNotch(p, xc.p_rate_notch);
	const float q_feedback = applyRateNotch(q, xc.q_rate_notch);
	const matrix::Vector3f angular_rate_feedback_E =
		R * matrix::Vector3f(p_feedback, q_feedback, 0.f);
	const matrix::Vector3f angular_rate_error_E =
		angular_rate_sp_E - angular_rate_feedback_E;
	const matrix::Vector3f desired_torque_E =
		_k_angular_rate * angular_rate_error_E;
	const matrix::Vector3f angular_rate_sp_B = R.transpose() * angular_rate_sp_E;

	xc.q_damping_filtered = q_feedback;
	xc.r_filtered = r;

	const float spin_schedule = math::max(-r, 0.f);
	const float rotor_speed_schedule = fabsf(weff1) + fabsf(weff2);
	int phase_lower = 0;

	while ((phase_lower < (kPhaseSchedulePoints - 2))
	       && (spin_schedule > _phase_spin_grid[phase_lower + 1])) {
		phase_lower++;
	}

	const float phase_denominator = math::max(
		_phase_spin_grid[phase_lower + 1] - _phase_spin_grid[phase_lower], 0.1f);
	const float phase_fraction = math::constrain(
		(spin_schedule - _phase_spin_grid[phase_lower]) / phase_denominator,
		0.f, 1.f);
	const float phase_sync_angle_magnitude =
		(1.f - phase_fraction) * _phase_angle_grid[phase_lower]
		+ phase_fraction * _phase_angle_grid[phase_lower + 1];
	/*
	 * The identified operating direction has r < 0.  With
	 * y_phi=cos(phi)y_B-sin(phi)x_B, the synchronous phase must have the
	 * same sign as r; using a positive phase during negative spin rotates
	 * the realized earth-frame torque farther behind the requested torque.
	 */
	const float phase_sync_angle = copysignf(phase_sync_angle_magnitude, r);

	const float control_spin_width = math::max(
		_attitude_control_full_spin - _attitude_control_start_spin, 0.1f);
	const float phase_sync_blend = math::constrain(
		(spin_schedule - _attitude_control_start_spin) / control_spin_width,
		0.f, 1.f);

	/*
	 * The phase-shifted body-y axis compensates the identified gyroscopic
	 * precession, motor dynamics and 10 ms sample/hold. The factor two restores
	 * the mean gain lost when one rotating actuator axis is projected twice.
	 */
	const matrix::Vector3f phase_sync_axis_E =
		cosf(phase_sync_angle) * ey_E - sinf(phase_sync_angle) * ex_E;
	const float phase_sync_torque_unconstrained =
		_phase_projection_gain * phase_sync_blend
		* desired_torque_E.dot(phase_sync_axis_E);
	const float tau_y_requested = math::constrain(
		phase_sync_torque_unconstrained,
		-_phase_sync_max_torque,
		 _phase_sync_max_torque);

	// Test-rig gravity is logged only; feedback handles it without double count.
	matrix::Vector3f gimbal_tau_g_B(0.f, 0.f, 0.f);

	if (kEnableGimbalGravityCompensation) {
		const matrix::Vector3f gravity_E(0.f, 0.f, _m * _g);
		const matrix::Vector3f gravity_B = R.transpose() * gravity_E;
		gimbal_tau_g_B = _gimbal_pivot_to_cg_B.cross(gravity_B);
		gimbal_tau_g_B(2) = 0.f;

		const float transverse_norm = sqrtf(
			gimbal_tau_g_B(0) * gimbal_tau_g_B(0)
			+ gimbal_tau_g_B(1) * gimbal_tau_g_B(1));

		if (transverse_norm > _gimbal_gravity_comp_max_torque) {
			const float scale = _gimbal_gravity_comp_max_torque / transverse_norm;
			gimbal_tau_g_B(0) *= scale;
			gimbal_tau_g_B(1) *= scale;
		}
	}

	float u1_ref = cmd.u1_ref;

	if (_use_vertical_comp) {
		const float b3z_safe = math::max(b3_E(2), _b3z_eps);
		u1_ref = _m * _g / b3z_safe;
	}

	const float e_u = u1 - u1_ref;
	const float u1_cmd_unsat = u1_ref - _k_up * e_u - _k_ui * xc.eta_u;
	const float u1_max = _u1_max_factor * _m * _g;
	const float u1_cmd = math::constrain(u1_cmd_unsat, 0.f, u1_max);
	xc.eta_u += dt * (e_u + _k_aw * (u1_cmd - u1_cmd_unsat));

	const float effective_torque_arm =
		_differential_torque_effectiveness * _l;
	const float delta_raw =
		tau_y_requested / math::max(effective_torque_arm, 1e-4f);
	const float delta_max =
		_max_differential_collective_fraction * math::max(u1_cmd, 0.f);
	const float delta = math::constrain(delta_raw, -delta_max, delta_max);
	const float tau_y_applied = effective_torque_arm * delta;
	const float tau_y_est = math::constrain(
		effective_torque_arm * (T1 - T2), -0.60f, 0.60f);
	const float previous_torque_command = xc.lqr_last_torque_cmd;
	xc.lqr_last_torque_cmd = tau_y_applied;
	xc.lqr_tau_fast = 0.f;
	xc.lqr_tau_slow = 0.f;

	// Preserve the published alpha intermediates as phase basis diagnostics.
	xc.alpha_control_cf = cosf(phase_sync_angle);
	xc.alpha_control_sf = sinf(phase_sync_angle);
	xc.alpha_gravity_cf = 0.f;
	xc.alpha_gravity_sf = 0.f;
	xc.alpha_cf = xc.alpha_control_cf;
	xc.alpha_sf = xc.alpha_control_sf;

	const float T1_cmd = math::max((u1_cmd + delta) * 0.5f, 0.f);
	const float T2_cmd = math::max((u1_cmd - delta) * 0.5f, 0.f);
	const float weff1_cmd =
		kUpwardLiftSpinSign * sqrtf(math::max(T1_cmd / _b, 0.f));
	const float weff2_cmd =
		kUpwardLiftSpinSign * sqrtf(math::max(T2_cmd / _b, 0.f));

	out.omega1_cmd = math::constrain(weff1_cmd + r, -_omega_max, 0.f);
	out.omega2_cmd = math::constrain(weff2_cmd + r, -_omega_max, 0.f);
	out.T1_cmd = T1_cmd;
	out.T2_cmd = T2_cmd;
	out.p_d = angular_rate_sp_B(0);
	out.q_d = angular_rate_sp_B(1);
	out.tau_x_d = desired_torque_E.dot(ex_E);
	out.tau_y_d = phase_sync_torque_unconstrained;
	out.gimbal_tau_g_x = gimbal_tau_g_B(0);
	out.gimbal_tau_g_y = gimbal_tau_g_B(1);
	out.gimbal_gravity_blend = phase_sync_blend;
	out.tau_x_applied = 0.f;
	out.tau_y_applied = tau_y_applied;
	out.u1_cmd = u1_cmd;
	out.delta = delta;

	out.reduced_attitude_error_E = reduced_attitude_error_E;
	out.angular_rate_sp_E = angular_rate_sp_E;
	out.angular_rate_error_E = angular_rate_error_E;
	out.phase_sync_axis_E = phase_sync_axis_E;
	out.phase_sync_angle = phase_sync_angle;
	out.phase_sync_blend = phase_sync_blend;
	out.phase_sync_torque_unconstrained = phase_sync_torque_unconstrained;

	// Legacy field locations now carry the new controller's diagnostics.
	out.lqr_tau_est = tau_y_est;
	out.lqr_tau_fast = 0.f;
	out.lqr_tau_slow = 0.f;
	out.lqr_torque_cmd_prev = previous_torque_command;
	out.lqr_spin_schedule = spin_schedule;
	out.lqr_rotor_speed_schedule = rotor_speed_schedule;
	out.lqr_torque_effectiveness = _differential_torque_effectiveness;
	out.lqr_rate_p_notched = p_feedback;
	out.lqr_rate_q_notched = q_feedback;
	out.lqr_gain[0] = 0.f;
	out.lqr_gain[1] = 0.f;
	out.lqr_gain[2] = _k_reduced_attitude;
	out.lqr_gain[3] = _k_angular_rate;
	out.lqr_gain[4] = phase_sync_angle;
	out.lqr_gain[5] = phase_sync_blend;
	out.lqr_gain[6] = _phase_sync_max_torque;
	return;

#if 0
	(void)tk;

	const float phi = xp.phi;
	const float theta = xp.theta;
	const float psi = xp.psi;
	const float p = xp.p;
	const float q = xp.q;
	const float r = xp.r;
	const float omega1 = xp.omega1;
	const float omega2 = xp.omega2;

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

	/*
	 * 注意：
	 * 这里保持原来的相对转速关系 omega - r，不要改成 omega + r。
	 *
	 * omega1 / omega2 的负号是ESC反转命令和遥测的存储约定，用于升力模型；
	 * 它不代表旋翼物理角动量沿机体-z。两个旋翼从机体上方看均为顺时针，
	 * 在FRD坐标中物理角动量沿+z。LQR离线模型使用正的旋翼角动量幅值。
	 * 机体反扭矩自旋r为负，这两个符号不能再混为一谈。
	 */
	const float weff1 = omega1 - r;
	const float weff2 = omega2 - r;

	/*
	 * 原模型：T = _b * weff * |weff|，表示正转速产生正升力。
	 * 现在物理约定改为：负转速 / 反转产生正升力。
	 *
	 * kUpwardLiftSpinSign = -1，因此：
	 * weff < 0 时，T = -_b * weff * |weff| > 0。
	 */
	const float T1 = kUpwardLiftSpinSign * _b * weff1 * fabsf(weff1);
	const float T2 = kUpwardLiftSpinSign * _b * weff2 * fabsf(weff2);
	const float u1 = T1 + T2;

	const matrix::Vector3f b3 = R * matrix::Vector3f(0.f, 0.f, 1.f);

	/*
	 * 偏航反扭矩不用额外手动反号。
	 * 因为 weff 已经是带符号转速：
	 * weff 为负时，weff * |weff| 自然为负，偏航反扭矩方向自然反过来。
	 */
	matrix::Vector3f zd_E = cmd.zd_cmd_E;

	const float nzd = zd_E.norm();

	if (nzd > 1e-6f) {
		zd_E /= nzd;

	} else {
		zd_E = matrix::Vector3f(0.f, 0.f, 1.f);
	}

	const matrix::Vector3f c = R.transpose() * zd_E;

	const float c1 = c(0);
	const float c2 = c(1);

	/*
	 * Retain the equivalent transverse-rate target in the existing p_d/q_d
	 * log fields.  It is useful for evaluating whether the measured motion is
	 * toward or across the desired tilt direction, but the physical actuator
	 * is no longer asked to track this two-axis rate instantaneously.
	 */
	const float p_d_unconstrained = -_k_tilt * c2;
	const float q_d_unconstrained =  _k_tilt * c1;
	const float p_d = math::constrain(
		p_d_unconstrained, -_max_transverse_rate, _max_transverse_rate);
	const float q_d = math::constrain(
		q_d_unconstrained, -_max_transverse_rate, _max_transverse_rate);

	xc.q_damping_filtered = q;
	xc.r_filtered = r;
	const float p_lqr = applyLqrRateNotch(p, xc.p_rate_notch);
	const float q_lqr = applyLqrRateNotch(q, xc.q_rate_notch);

	/*
	 * The identified motor model is now used only as a timestamp-corrected
	 * current-speed observer.  Its differential torque estimate is an explicit
	 * LQR state; no per-motor dynamic inverse is applied after allocation.
	 *
	 * log_5 shows that l*(T1-T2) has the correct sign and waveform, but
	 * overestimates the realized gimbal torque by about 3--4x.  Keep that
	 * identified static effectiveness in every physical-torque conversion.
	 */
	const float effective_torque_arm = _differential_torque_effectiveness * _l;
	const float tau_y_est = math::constrain(
		effective_torque_arm * (T1 - T2), -0.60f, 0.60f);
	const float spin_schedule = math::max(-r, 0.f);
	const float rotor_speed_schedule = fabsf(weff1) + fabsf(weff2);
	const float lqr_actuator_dt = math::constrain(dt, 0.002f, 0.05f);
	const float lqr_fast_decay = expf(-lqr_actuator_dt / _lqr_diff_fast_tau);
	const float lqr_slow_decay = expf(-lqr_actuator_dt / _lqr_diff_slow_tau);

	xc.lqr_tau_fast =
		lqr_fast_decay * xc.lqr_tau_fast
		+ (1.f - lqr_fast_decay) * _lqr_diff_fast_gain * xc.lqr_last_torque_cmd;
	xc.lqr_tau_slow =
		lqr_slow_decay * xc.lqr_tau_slow
		+ (1.f - lqr_slow_decay) * _lqr_diff_slow_gain * xc.lqr_last_torque_cmd;

	/*
	 * Correct the two torque modes with the current-time motor observer.  The
	 * correction is deliberately small because ESC telemetry is only about
	 * 20 Hz; the command-driven model supplies the 100 Hz prediction between
	 * new telemetry samples.
	 */
	const float lqr_torque_innovation = math::constrain(
		tau_y_est - xc.lqr_tau_fast - xc.lqr_tau_slow,
		-_lqr_torque_observer_innovation_limit,
		 _lqr_torque_observer_innovation_limit);
	const float lqr_total_gain = math::max(
		_lqr_diff_fast_gain + _lqr_diff_slow_gain, 1e-3f);
	xc.lqr_tau_fast += _lqr_torque_observer_correction_gain
			   * (_lqr_diff_fast_gain / lqr_total_gain)
			   * lqr_torque_innovation;
	xc.lqr_tau_slow += _lqr_torque_observer_correction_gain
			   * (_lqr_diff_slow_gain / lqr_total_gain)
			   * lqr_torque_innovation;

	int schedule_lower = 0;

	while ((schedule_lower < (kLqrSchedulePoints - 2))
	       && (spin_schedule > _lqr_spin_grid[schedule_lower + 1])) {
		schedule_lower++;
	}

	const float schedule_denominator = math::max(
		_lqr_spin_grid[schedule_lower + 1] - _lqr_spin_grid[schedule_lower], 0.1f);
	const float schedule_fraction = math::constrain(
		(spin_schedule - _lqr_spin_grid[schedule_lower]) / schedule_denominator,
		0.f, 1.f);

	int rotor_speed_lower = 0;

	while ((rotor_speed_lower < (kLqrRotorSpeedPoints - 2))
	       && (rotor_speed_schedule > _lqr_rotor_speed_grid[rotor_speed_lower + 1])) {
		rotor_speed_lower++;
	}

	const float rotor_speed_denominator = math::max(
		_lqr_rotor_speed_grid[rotor_speed_lower + 1]
		- _lqr_rotor_speed_grid[rotor_speed_lower], 1.f);
	const float rotor_speed_fraction = math::constrain(
		(rotor_speed_schedule - _lqr_rotor_speed_grid[rotor_speed_lower])
		/ rotor_speed_denominator,
		0.f, 1.f);

	float lqr_gain[kLqrStateCount] {};

	for (int i = 0; i < kLqrStateCount; i++) {
		const float gain_low_spin =
			(1.f - rotor_speed_fraction)
			* _lqr_gain_table[schedule_lower][rotor_speed_lower][i]
			+ rotor_speed_fraction
			* _lqr_gain_table[schedule_lower][rotor_speed_lower + 1][i];
		const float gain_high_spin =
			(1.f - rotor_speed_fraction)
			* _lqr_gain_table[schedule_lower + 1][rotor_speed_lower][i]
			+ rotor_speed_fraction
			* _lqr_gain_table[schedule_lower + 1][rotor_speed_lower + 1][i];
		lqr_gain[i] =
			(1.f - schedule_fraction) * gain_low_spin
			+ schedule_fraction * gain_high_spin;
	}

	const float control_spin_width = math::max(
		_attitude_control_full_spin - _attitude_control_start_spin, 0.1f);
	const float attitude_control_blend = math::constrain(
		(spin_schedule - _attitude_control_start_spin) / control_spin_width,
		0.f, 1.f);

	const float lqr_state[kLqrStateCount] {
		math::constrain(c1, -0.5f, 0.5f),
		math::constrain(c2, -0.5f, 0.5f),
		math::constrain(p_lqr, -_max_transverse_rate, _max_transverse_rate),
		math::constrain(q_lqr, -_max_transverse_rate, _max_transverse_rate),
		math::constrain(xc.lqr_tau_fast, -0.60f, 0.60f),
		math::constrain(xc.lqr_tau_slow, -0.60f, 0.60f),
		math::constrain(xc.lqr_last_torque_cmd,
				-_direct_body_y_max_torque, _direct_body_y_max_torque)
	};

	float lqr_feedback = 0.f;

	for (int i = 0; i < kLqrStateCount; i++) {
		lqr_feedback += lqr_gain[i] * lqr_state[i];
		out.lqr_gain[i] = lqr_gain[i];
	}

	// Standard discrete LQR convention: u(k) = -K(r) x(k).
	const float lqr_torque_unconstrained = -attitude_control_blend * lqr_feedback;
	out.lqr_tau_est = tau_y_est;
	out.lqr_tau_fast = xc.lqr_tau_fast;
	out.lqr_tau_slow = xc.lqr_tau_slow;
	out.lqr_torque_cmd_prev = xc.lqr_last_torque_cmd;
	out.lqr_spin_schedule = spin_schedule;
	out.lqr_rotor_speed_schedule = rotor_speed_schedule;
	out.lqr_rate_p_notched = p_lqr;
	out.lqr_rate_q_notched = q_lqr;

	/*
	 * Gimbal gravity model for diagnostics and gain-design verification.
	 *
	 * PX4 uses NED/FRD, hence gravity in the earth frame is +z.  The identified
	 * vector below points from the gimbal pivot to the vehicle centre of mass.
	 * The test rig therefore applies
	 *
	 *     tau_g_B = r_pivot_to_cg_B x (R^T * [0, 0, m*g]).
	 *
	 * Free flight rotates about the centre of mass and has no such gravity
	 * moment, so this model and the rig-specific state gains must not be reused
	 * for flight firmware.  gimbal_gravity_blend is retained as a log indicator
	 * of the spin region where the rig controller has transverse authority.
	 */
	matrix::Vector3f gimbal_tau_g_B(0.f, 0.f, 0.f);
	float gimbal_gravity_blend = 0.f;

	if (kEnableGimbalGravityCompensation) {
		const matrix::Vector3f gravity_E(0.f, 0.f, _m * _g);
		const matrix::Vector3f gravity_B = R.transpose() * gravity_E;
		gimbal_tau_g_B = _gimbal_pivot_to_cg_B.cross(gravity_B);
		gimbal_tau_g_B(2) = 0.f;

		const float transverse_norm = sqrtf(gimbal_tau_g_B(0) * gimbal_tau_g_B(0)
						    + gimbal_tau_g_B(1) * gimbal_tau_g_B(1));

		if (transverse_norm > _gimbal_gravity_comp_max_torque) {
			const float scale = _gimbal_gravity_comp_max_torque / transverse_norm;
			gimbal_tau_g_B(0) *= scale;
			gimbal_tau_g_B(1) *= scale;
		}

		gimbal_gravity_blend = attitude_control_blend;
	}

	/*
	 * gimbal_tau_g_B remains logged as the estimated physical disturbance.
	 * Do not add the former -2*tau_g,y projection to the motor command: the
	 * scheduled LQR gains above were designed with that gravity plant already in
	 * the state matrix.  Adding it again double-counts gravity and removes the
	 * low-spin stability margin.
	 */
	const float tau_y_unconstrained = lqr_torque_unconstrained;
	const float tau_y_requested = math::constrain(
		tau_y_unconstrained,
		-_direct_body_y_max_torque,
		 _direct_body_y_max_torque);

	// Existing torque fields retain the requested/allocator-command meanings.
	// lqr_tau_est separately logs the estimated realized body-y torque.
	// There is no instantaneous body-x actuator.
	const float tau_x_d = 0.f;
	const float tau_y_d = lqr_torque_unconstrained;
	const float tau_x_applied = 0.f;

	// Retain the existing alpha fields in the uORB message for log-file
	// compatibility, but make it explicit that the old allocator is bypassed.
	xc.alpha_control_cf = 0.f;
	xc.alpha_control_sf = 0.f;
	xc.alpha_gravity_cf = 0.f;
	xc.alpha_gravity_sf = 0.f;
	xc.alpha_cf = 0.f;
	xc.alpha_sf = 0.f;

	float u1_ref = cmd.u1_ref;

	if (_use_vertical_comp) {
		const float b3z_safe = math::max(b3(2), _b3z_eps);
		u1_ref = _m * _g / b3z_safe;
	}

	const float e_u = u1 - u1_ref;
	const float u1_cmd_unsat = u1_ref - _k_up * e_u - _k_ui * xc.eta_u;

	/*
	 * Positive delta creates positive body-y torque:
	 *
	 *     tau_y = k_tau*l*(T1 - T2) = k_tau*l*delta.
	 *
	 * Unlike the former allocator, attitude demand is not allowed to increase
	 * collective thrust.  The pilot/outer loop remains the sole source of
	 * u1_cmd, and delta is clipped to the authority currently available.
	 */
	const float delta_raw =
		tau_y_requested / math::max(effective_torque_arm, 1e-4f);

	const float u1_max = _u1_max_factor * _m * _g;
	const float u1_cmd = math::constrain(u1_cmd_unsat, 0.f, u1_max);

	const float eta_u_dot = e_u + _k_aw * (u1_cmd - u1_cmd_unsat);
	xc.eta_u += dt * eta_u_dot;

	const float delta_max =
		_max_differential_collective_fraction * math::max(u1_cmd, 0.f);
	const float delta = math::constrain(delta_raw, -delta_max, delta_max);
	const float tau_y_applied = effective_torque_arm * delta;
	xc.lqr_last_torque_cmd = tau_y_applied;

	/*
	 * PX4 uses the FRD body frame: +z points down, while the physical rotor
	 * lift points along -z.  With motor 1 at +x and motor 2 at -x, the physical
	 * lift moment is
	 *
	 *     tau_y = k_tau * l * (T1 - T2).
	 *
	 * Therefore a positive controller differential delta must increase T1 and
	 * decrease T2.  This allocation does not depend on whether the rotors use
	 * positive or negative signed speed to generate upward lift.
	 */
	const float T1_cmd = math::max((u1_cmd + delta) * 0.5f, 0.f);
	const float T2_cmd = math::max((u1_cmd - delta) * 0.5f, 0.f);

	// const float T1_cmd = math::max((u1_cmd) * 0.5f, 0.f);
	// const float T2_cmd = math::max((u1_cmd) * 0.5f, 0.f);

	/*
	 * 正升力命令 T_cmd > 0 对应负的等效转速命令。
	 * 这里不能再生成正 sqrt，而是生成 -sqrt。
	 */
	const float weff1_cmd = kUpwardLiftSpinSign * sqrtf(math::max(T1_cmd / _b, 0.f));
	const float weff2_cmd = kUpwardLiftSpinSign * sqrtf(math::max(T2_cmd / _b, 0.f));

	/*
	 * 保留原来的“转速限幅”逻辑，但把范围从 [0, _omega_max]
	 * 改成 [-_omega_max, 0]。
	 */
	out.omega1_cmd = math::constrain(weff1_cmd + r, -_omega_max, 0.f);
	out.omega2_cmd = math::constrain(weff2_cmd + r, -_omega_max, 0.f);

	out.T1_cmd = T1_cmd;
	out.T2_cmd = T2_cmd;

	out.p_d = p_d;
	out.q_d = q_d;
	out.tau_x_d = tau_x_d;
	out.tau_y_d = tau_y_d;
	out.gimbal_tau_g_x = gimbal_tau_g_B(0);
	out.gimbal_tau_g_y = gimbal_tau_g_B(1);
	out.gimbal_gravity_blend = gimbal_gravity_blend;
	out.tau_x_applied = tau_x_applied;
	out.tau_y_applied = tau_y_applied;
	out.u1_cmd = u1_cmd;
	out.delta = delta;
	out.lqr_torque_effectiveness = _differential_torque_effectiveness;
#endif
#endif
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

	esc_status_s esc_status{};

	if (_esc_status_sub.update(&esc_status) && esc_status.esc_count >= 2) {
		const float rpm1 = static_cast<float>(esc_status.esc[0].esc_rpm);
		const float rpm2 = static_cast<float>(esc_status.esc[1].esc_rpm);
		const uint64_t rpm1_timestamp_us = (esc_status.esc[0].timestamp != 0) ?
			esc_status.esc[0].timestamp : esc_status.timestamp;
		const uint64_t rpm2_timestamp_us = (esc_status.esc[1].timestamp != 0) ?
			esc_status.esc[1].timestamp : esc_status.timestamp;

		/*
		 * 反馈转速也统一到本控制器的符号约定：
		 * 负 RPM = 反转 = 向上升力。
		 *
		 * 有些电调反转时仍然只反馈正的 RPM 幅值，
		 * 所以这里使用 -fabsf(...)，保证控制器内部看到的是负转速。
		 */
		if (PX4_ISFINITE(rpm1)) {
			_motor1_rpm_meas = kUpwardLiftSpinSign * fabsf(rpm1);
			_motor1_rpm_timestamp_us = rpm1_timestamp_us;
		}

		if (PX4_ISFINITE(rpm2)) {
			_motor2_rpm_meas = kUpwardLiftSpinSign * fabsf(rpm2);
			_motor2_rpm_timestamp_us = rpm2_timestamp_us;
		}
	}

	if (_rpm_sub.updated()) {
		_rpm_sub.copy(&_rpm);

		if (PX4_ISFINITE(_rpm.rpm_estimate) && fabsf(_rpm.rpm_estimate) > 1.f) {
			const float rpm_estimate_reverse = kUpwardLiftSpinSign * fabsf(_rpm.rpm_estimate);

			if (!PX4_ISFINITE(_motor1_rpm_meas)) {
				_motor1_rpm_meas = rpm_estimate_reverse;
				_motor1_rpm_timestamp_us = _rpm.timestamp;
			}

			if (!PX4_ISFINITE(_motor2_rpm_meas)) {
				_motor2_rpm_meas = rpm_estimate_reverse;
				_motor2_rpm_timestamp_us = _rpm.timestamp;
			}
		}
	}

	float dt = 0.02f;

	if (_last_ctrl_time_us != 0) {
		dt = (now_us - _last_ctrl_time_us) * 1e-6f;
		dt = math::constrain(dt, 0.002f, 0.05f);
	}

	_last_ctrl_time_us = now_us;

	const bool armed = _armed.armed;

	if (!armed) {
		resetControllerState();
		_control_start_time_us = 0;

		_last_omega1_cmd = 0.f;
		_last_omega2_cmd = 0.f;
		resetMotorActuatorState(_motor1_actuator_state);
		resetMotorActuatorState(_motor2_actuator_state);
		_position_hold_initialized = false;
		_position_accel_filtered_E = matrix::Vector3f(0.f, 0.f, 0.f);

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
		// Arm 后 gyro 偏置初始化的 2 s 内，以及 Mocap/gyro 失效时，
		// 必须保持两个电机为零，否则无法完成真正的静止初始化。
		resetControllerState();
		_control_start_time_us = 0;

		_last_omega1_cmd = 0.f;
		_last_omega2_cmd = 0.f;
		resetMotorActuatorState(_motor1_actuator_state);
		resetMotorActuatorState(_motor2_actuator_state);
		_position_hold_initialized = false;
		_position_accel_filtered_E = matrix::Vector3f(0.f, 0.f, 0.f);

		publishStoppedMotors(now_us);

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
	const float attitude_disarm_limit_rad = 50.0f * M_PI_F / 180.0f;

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
		_control_start_time_us = 0;

		_last_omega1_cmd = 0.f;
		_last_omega2_cmd = 0.f;
		resetMotorActuatorState(_motor1_actuator_state);
		resetMotorActuatorState(_motor2_actuator_state);
		_position_hold_initialized = false;
		_position_accel_filtered_E = matrix::Vector3f(0.f, 0.f, 0.f);

		// 立即停止本模块发给两个电机的输出。
		publishStoppedMotors(now_us);

		return;
	}

	const float p = _birotor_state.angular_velocity[0];
	const float q = _birotor_state.angular_velocity[1];
	const float r = _birotor_state.angular_velocity[2];

	if (_control_start_time_us == 0) {
		_control_start_time_us = now_us;
	}

	const float controller_time_s = (now_us - _control_start_time_us) * 1e-6f;

	const bool rpm1_valid =
		PX4_ISFINITE(_motor1_rpm_meas) && (fabsf(_motor1_rpm_meas) >= _min_rpm_for_feedback);

	const bool rpm2_valid =
		PX4_ISFINITE(_motor2_rpm_meas) && (fabsf(_motor2_rpm_meas) >= _min_rpm_for_feedback);
	const float omega1_feedback = rpm1_valid ?
		(_motor1_rpm_meas * 2.f * M_PI_F / 60.f) : NAN;
	const float omega2_feedback = rpm2_valid ?
		(_motor2_rpm_meas * 2.f * M_PI_F / 60.f) : NAN;

	updateMotorActuatorState(_motor1_actuator_state, _motor1_actuator_model,
				 dt, now_us, omega1_feedback,
				 _motor1_rpm_timestamp_us, rpm1_valid);
	updateMotorActuatorState(_motor2_actuator_state, _motor2_actuator_model,
				 dt, now_us, omega2_feedback,
				 _motor2_rpm_timestamp_us, rpm2_valid);

	PlantState xp{};
	xp.phi = euler.phi();
	xp.theta = euler.theta();
	xp.psi = euler.psi();

	xp.p = p;
	xp.q = q;
	xp.r = r;

	// Use the current-time motor state estimate in the rigid-body model.
	// Raw ESC feedback is intentionally kept unchanged for status logging.
	xp.omega1 = motorOmegaEstimate(_motor1_actuator_state, _motor1_actuator_model);
	xp.omega2 = motorOmegaEstimate(_motor2_actuator_state, _motor2_actuator_model);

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
		const float n = zd_cmd_E.norm();

		if (n > 1e-6f) {
			zd_cmd_E /= n;

		} else {
			zd_cmd_E = matrix::Vector3f(0.f, 0.f, 1.f);
		}

		cmd.zd_cmd_E = zd_cmd_E;

		// 右侧摇杆上下 -> 合力大小
		// throttle: [-1, 1] -> [0, 1]
		const float thr01 = 0.5f * (math::constrain(_manual.throttle, -1.f, 1.f) + 1.f);

		const float u1_min = _u1_min_factor * _m * _g;
		const float u1_max = _u1_max_factor * _m * _g;

		cmd.u1_ref = u1_min + thr01 * (u1_max - u1_min);

	} else {
		cmd.zd_cmd_E = matrix::Vector3f(0.f, 0.f, 1.f);
		cmd.u1_ref = _m * _g;
	}

#if 0
	/*
	 * Horizontal position PD. The reference is captured at the first valid
	 * armed sample. Vertical thrust deliberately remains on the pilot throttle
	 * for the current gimbal/attitude validation stage; enabling altitude hold
	 * before attitude control is proven would command hover thrust abruptly.
	 */
	const matrix::Vector3f position_E(
		_birotor_state.position[0],
		_birotor_state.position[1],
		_birotor_state.position[2]);
	const matrix::Vector3f velocity_E(
		_birotor_state.velocity[0],
		_birotor_state.velocity[1],
		_birotor_state.velocity[2]);

	if (!_position_hold_initialized) {
		_position_hold_E = position_E;
		_position_accel_filtered_E = matrix::Vector3f(0.f, 0.f, 0.f);
		_position_hold_initialized = true;
	}

	matrix::Vector3f position_error_E = _position_hold_E - position_E;
	position_error_E(2) = 0.f;
	matrix::Vector3f position_accel_raw_E =
		_k_position_xy_p * position_error_E - _k_position_xy_d * velocity_E;
	position_accel_raw_E(2) = 0.f;
	const float position_accel_norm = sqrtf(
		position_accel_raw_E(0) * position_accel_raw_E(0)
		+ position_accel_raw_E(1) * position_accel_raw_E(1));

	if (position_accel_norm > _max_position_accel_xy) {
		const float scale = _max_position_accel_xy / position_accel_norm;
		position_accel_raw_E(0) *= scale;
		position_accel_raw_E(1) *= scale;
	}

	const float position_accel_tau =
		1.f / (2.f * M_PI_F * math::max(_position_accel_lpf_hz, 0.1f));
	const float position_accel_alpha = dt / (position_accel_tau + dt);
	_position_accel_filtered_E +=
		position_accel_alpha * (position_accel_raw_E - _position_accel_filtered_E);

	// NED: m*a = m*g*e3 - u1*b3, hence b3_des is proportional to g*e3-a_des.
	matrix::Vector3f zd_cmd_E(
		-_position_accel_filtered_E(0),
		-_position_accel_filtered_E(1),
		_g);
	const float zd_norm = zd_cmd_E.norm();

	if (zd_norm > 1e-6f) {
		cmd.zd_cmd_E = zd_cmd_E / zd_norm;

	} else {
		cmd.zd_cmd_E = matrix::Vector3f(0.f, 0.f, 1.f);
	}

	cmd.position_sp_E = _position_hold_E;
	cmd.position_error_E = position_error_E;
	cmd.position_accel_cmd_E = _position_accel_filtered_E;

	if (_manual.valid) {
		const float thr01 =
			0.5f * (math::constrain(_manual.throttle, -1.f, 1.f) + 1.f);
		const float u1_min = _u1_min_factor * _m * _g;
		const float u1_max = _u1_max_factor * _m * _g;
		cmd.u1_ref = u1_min + thr01 * (u1_max - u1_min);

	} else {
		cmd.u1_ref = _m * _g;
	}

	// zd_dot / zd_ddot 数值微分 + 低通
#endif

	const matrix::Vector3f raw_zd_dot = (cmd.zd_cmd_E - _zd_prev_E) / dt;

	const float tau_dot = 1.f / (2.f * M_PI_F * math::max(_zd_dot_lpf_hz, 0.1f));
	const float alpha_dot = dt / (tau_dot + dt);

	const matrix::Vector3f zd_dot_f =
		_zd_dot_prev_E + alpha_dot * (raw_zd_dot - _zd_dot_prev_E);

	const matrix::Vector3f raw_zd_ddot = (zd_dot_f - _zd_dot_prev_E) / dt;

	const float tau_ddot = 1.f / (2.f * M_PI_F * math::max(_zd_ddot_lpf_hz, 0.1f));
	const float alpha_ddot = dt / (tau_ddot + dt);

	const matrix::Vector3f zd_ddot_f =
		_zd_ddot_prev_E + alpha_ddot * (raw_zd_ddot - _zd_ddot_prev_E);

	cmd.zd_dot_cmd_E = zd_dot_f;
	cmd.zd_ddot_cmd_E = zd_ddot_f;

	_zd_prev_E = cmd.zd_cmd_E;
	_zd_dot_prev_E = zd_dot_f;
	_zd_ddot_prev_E = zd_ddot_f;

	ControllerOutput ctrl_out{};
	controllerStep(controller_time_s, dt, xp, cmd, _xc, ctrl_out);

	/*
	 * ==============================================================
	 * 原始控制器转速指令
	 * ==============================================================
	 *
	 * 这两个量完全保持原控制器的定义，不加入相位补偿。
	 * 后面仍将它们写入 my_controller_status.omega1_cmd /
	 * omega2_cmd，用于与实际电机转速进行对比。
	 */
	const float omega1_cmd =
		math::constrain(ctrl_out.omega1_cmd, -_omega_max, 0.f);

	const float omega2_cmd =
		math::constrain(ctrl_out.omega2_cmd, -_omega_max, 0.f);

	/*
	 * 原始未补偿归一化指令。
	 *
	 * 保持与旧版 motor1_norm / motor2_norm 完全相同的定义，后面
	 * 原样写入 my_controller_status，便于继续分析原控制算法。
	 */
	const float motor1_norm =
		math::constrain(omega1_cmd / _omega_max, -1.f, 0.f);

	const float motor2_norm =
		math::constrain(omega2_cmd / _omega_max, -1.f, 0.f);

	/*
	 * Send the allocator result directly to both ESC speed loops.  log_3 shows
	 * that the former per-motor inverse changed the differential command by
	 * 1.7--2.8x when one motor crossed the 300--400 rad/s blend region before
	 * the other.  That nonlinear differential boost excited the 4.1 Hz nutation
	 * mode. The identified model remains active only as the current-time speed
	 * observer used by thrust and torque diagnostics.
	 */
	const float omega1_applied = omega1_cmd;
	const float omega2_applied = omega2_cmd;

	_last_omega1_cmd = omega1_applied;
	_last_omega2_cmd = omega2_applied;
	_motor1_actuator_state.last_applied_cmd = omega1_applied;
	_motor2_actuator_state.last_applied_cmd = omega2_applied;

	/*
	 * 下面两个局部变量只用于 actuator_motors 实际输出，不覆盖
	 * 上面原始未补偿的 motor1_norm / motor2_norm。
	 *
	 * 当前LQR版本不再附加逐电机动态逆，因此这两个实际发送量与上面的原始量相同。
	 */
	const float motor1_applied_norm =
		math::constrain(omega1_applied / _omega_max, -1.f, 0.f);

	const float motor2_applied_norm =
		math::constrain(omega2_applied / _omega_max, -1.f, 0.f);

	actuator_motors_s motors{};
	motors.timestamp = now_us;
	motors.timestamp_sample = now_us;

	// 关键：允许前两个电机输出负值。
	static_assert(kMotor01ReversibleFlags == 0x0003, "Motor0 and Motor1 reversible flags should be 0x0003");
	motors.reversible_flags = kMotor01ReversibleFlags;

	for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; i++) {
		motors.control[i] = NAN;
	}

	motors.control[0] = motor1_applied_norm;
	motors.control[1] = motor2_applied_norm;

	_actuator_motors_pub.publish(motors);

	/*
	 * 发布控制器内部数据
	 *
	 * 这里把 birotor_estimator_state 的状态也一并发布，
	 * 方便你在 PlotJuggler 里同时查看：
	 * 估计器输入状态 + 控制器内部变量 + 最终电机命令。
	 */
	my_controller_status_s st{};
	st.timestamp = now_us;
	st.timestamp_sample = _birotor_state.timestamp_sample;

	st.estimator_timestamp = _birotor_state.timestamp;
	st.estimator_timestamp_sample = _birotor_state.timestamp_sample;

	st.estimator_valid = _birotor_state.valid;
	st.mocap_valid = _birotor_state.mocap_valid;
	st.gyro_valid = _birotor_state.gyro_valid;
	st.bias_valid = _birotor_state.bias_valid;

	st.estimator_reset_counter = _birotor_state.reset_counter;

	// Z 轴向下：这里直接记录估计器输出，不做反号。
	for (int i = 0; i < 3; i++) {
		st.position[i] = _birotor_state.position[i];
		st.velocity[i] = _birotor_state.velocity[i];
		st.gyro_bias[i] = _birotor_state.gyro_bias[i];
	}

	for (int i = 0; i < 4; i++) {
		st.att_q[i] = q_normed[i];
	}

	st.phi = xp.phi;
	st.theta = xp.theta;
	st.psi = xp.psi;

	st.rate_p = xp.p;
	st.rate_q = xp.q;
	st.rate_r = xp.r;

	st.mocap_age_s = _birotor_state.mocap_age_s;
	st.mocap_dt_s = _birotor_state.mocap_dt_s;
	st.attitude_residual_norm = _birotor_state.attitude_residual_norm;
	st.position_residual_norm = _birotor_state.position_residual_norm;

	st.gyro_device_id = _birotor_state.gyro_device_id;

	// Keep these as the raw ESC feedback samples (sample-and-hold), not the
	// current-time observer states used internally by controllerStep().
	st.omega1_meas = rpm1_valid ? omega1_feedback : _last_omega1_cmd;
	st.omega2_meas = rpm2_valid ? omega2_feedback : _last_omega2_cmd;

	st.zd_x = cmd.zd_cmd_E(0);
	st.zd_y = cmd.zd_cmd_E(1);
	st.zd_z = cmd.zd_cmd_E(2);

	st.zd_dot_x = cmd.zd_dot_cmd_E(0);
	st.zd_dot_y = cmd.zd_dot_cmd_E(1);
	st.zd_dot_z = cmd.zd_dot_cmd_E(2);

	st.zd_ddot_x = cmd.zd_ddot_cmd_E(0);
	st.zd_ddot_y = cmd.zd_ddot_cmd_E(1);
	st.zd_ddot_z = cmd.zd_ddot_cmd_E(2);

	st.u1_ref = cmd.u1_ref;

	st.alpha_cf = _xc.alpha_cf;
	st.alpha_sf = _xc.alpha_sf;
	st.alpha_control_cf = _xc.alpha_control_cf;
	st.alpha_control_sf = _xc.alpha_control_sf;
	st.alpha_gravity_cf = _xc.alpha_gravity_cf;
	st.alpha_gravity_sf = _xc.alpha_gravity_sf;
	st.eta_u = _xc.eta_u;

	st.p_d = ctrl_out.p_d;
	st.q_d = ctrl_out.q_d;
	st.tau_x_d = ctrl_out.tau_x_d;
	st.tau_y_d = ctrl_out.tau_y_d;
	st.gimbal_tau_g_x = ctrl_out.gimbal_tau_g_x;
	st.gimbal_tau_g_y = ctrl_out.gimbal_tau_g_y;
	st.gimbal_gravity_blend = ctrl_out.gimbal_gravity_blend;
	st.tau_x_applied = ctrl_out.tau_x_applied;
	st.tau_y_applied = ctrl_out.tau_y_applied;
	st.u1_cmd = ctrl_out.u1_cmd;
	st.delta = ctrl_out.delta;

	st.t1_cmd = ctrl_out.T1_cmd;
	st.t2_cmd = ctrl_out.T2_cmd;

	st.omega1_cmd = omega1_cmd;
	st.omega2_cmd = omega2_cmd;

	st.motor1_norm = motor1_norm;
	st.motor2_norm = motor2_norm;

	st.lqr_tau_est = ctrl_out.lqr_tau_est;
	st.lqr_tau_fast = ctrl_out.lqr_tau_fast;
	st.lqr_tau_slow = ctrl_out.lqr_tau_slow;
	st.lqr_torque_cmd_prev = ctrl_out.lqr_torque_cmd_prev;
	st.lqr_spin_schedule = ctrl_out.lqr_spin_schedule;
	st.lqr_rotor_speed_schedule = ctrl_out.lqr_rotor_speed_schedule;
	st.lqr_torque_effectiveness = ctrl_out.lqr_torque_effectiveness;
	st.lqr_rate_p_notched = ctrl_out.lqr_rate_p_notched;
	st.lqr_rate_q_notched = ctrl_out.lqr_rate_q_notched;

	for (int i = 0; i < kLegacyDiagnosticCount; i++) {
		st.lqr_gain[i] = ctrl_out.lqr_gain[i];
	}

	for (int i = 0; i < 3; i++) {
		st.reduced_attitude_error[i] = ctrl_out.reduced_attitude_error_E(i);
		st.angular_rate_sp[i] = ctrl_out.angular_rate_sp_E(i);
		st.angular_rate_error[i] = ctrl_out.angular_rate_error_E(i);
		st.phase_sync_axis[i] = ctrl_out.phase_sync_axis_E(i);
	}

	st.phase_sync_angle = ctrl_out.phase_sync_angle;
	st.phase_sync_blend = ctrl_out.phase_sync_blend;
	st.phase_sync_torque_unconstrained =
		ctrl_out.phase_sync_torque_unconstrained;

	_my_controller_status_pub.publish(st);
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
	PX4_INFO("motor estimate omega1=%.1f omega2=%.1f, applied omega1=%.1f omega2=%.1f",
		 (double)motorOmegaEstimate(_motor1_actuator_state, _motor1_actuator_model),
		 (double)motorOmegaEstimate(_motor2_actuator_state, _motor2_actuator_model),
		 (double)_motor1_actuator_state.last_applied_cmd,
		 (double)_motor2_actuator_state.last_applied_cmd);

	PX4_INFO("alpha total=(%.4f %.4f) control=(%.4f %.4f) gravity=(%.4f %.4f) eta_u=%.4f",
		 (double)_xc.alpha_cf,
		 (double)_xc.alpha_sf,
		 (double)_xc.alpha_control_cf,
		 (double)_xc.alpha_control_sf,
		 (double)_xc.alpha_gravity_cf,
		 (double)_xc.alpha_gravity_sf,
		 (double)_xc.eta_u);
	PX4_INFO("adaptive robust backstepping + phase modulation, Ts=20 ms");
	PX4_INFO("Pctrl-only model: rotor acceleration reaction and true disturbances are unknown/uncompensated");
	PX4_INFO("theta_p=(%.5f %.5f) theta_q=(%.5f %.5f)",
		 (double)_xc.theta_p_hat[0], (double)_xc.theta_p_hat[1],
		 (double)_xc.theta_q_hat[0], (double)_xc.theta_q_hat[1]);
	PX4_INFO("d_hat=(%.5f %.5f) rho=(%.5f %.5f) beta=(%.3f %.3f)",
		 (double)_xc.d_hat[0], (double)_xc.d_hat[1],
		 (double)_xc.rho_hat[0], (double)_xc.rho_hat[1],
		 (double)_xc.beta_hat[0], (double)_xc.beta_hat[1]);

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
- manual.throttle -> total thrust magnitude, 0.0mg to 2.4mg
- position and velocity are logged only and do not enter the controller

Attitude control:
- 50 Hz adaptive robust backstepping from the supplied MATLAB controller
- bounded theta/d/rho/beta adaptation with dead zone, leakage and saturation gating
- phase-synchronous alpha modulation with bounded nominal motor phase lead
- controller uses only estimator feedback, motor-speed estimates and nominal Pctrl constants
- true inertia/rotor parameters, external disturbance and actual angular acceleration are not used
- rotor-acceleration reaction torque remains an unknown unmodelled dynamic

Output:
- publish actuator_motors[0:1] as negative normalized reverse-speed commands
- send the allocator speed commands directly to the ESC internal speed loops
- my_controller_status includes every position/attitude/rate/phase intermediate
- MATLAB torque, virtual-rate, alpha, collective and motor limits are retained
- negative motor command means reverse rotation
- reverse rotation produces upward thrust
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
