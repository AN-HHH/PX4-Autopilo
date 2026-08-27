#include "my_controller.hpp"

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>

#include <cfloat>
#include <cmath>

namespace
{
constexpr int kMotor01ReversibleFlags = (1 << 0) | (1 << 1);
constexpr uint64_t kEstimatorMaxAgeUs = 200000;
constexpr float kAttitudePeriod = 0.004f;
constexpr float kVelocityPeriod = 0.012f;
constexpr float kPositionPeriod = 0.024f;

matrix::Vector3f multiplyElements(const matrix::Vector3f &a, const matrix::Vector3f &b)
{
	return matrix::Vector3f(a(0) * b(0), a(1) * b(1), a(2) * b(2));
}

matrix::Vector3f constrainElements(const matrix::Vector3f &value, const matrix::Vector3f &limit)
{
	return matrix::Vector3f(
		math::constrain(value(0), -limit(0), limit(0)),
		math::constrain(value(1), -limit(1), limit(1)),
		math::constrain(value(2), -limit(2), limit(2)));
}
}

MyController::MyController() :
	ModuleParams(nullptr),
	px4::ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl)
{
	resetControllerState();
}

MyController::~MyController()
{
	_birotor_state_sub.unregisterCallback();
}

bool MyController::init()
{
	// The estimator publishes at the MATLAB Ts_att = 0.004 s rate. Triggering
	// directly removes an otherwise fixed extra work-queue cycle of phase lag.
	if (!_birotor_state_sub.registerCallback()) {
		PX4_ERR("birotor estimator callback registration failed");
		return false;
	}

	return true;
}

void MyController::resetControllerState()
{
	_state = ControllerState{};
	_attitude_tick = 0;
}

void MyController::publishStoppedMotors(uint64_t now_us)
{
	actuator_motors_s motors{};
	motors.timestamp = now_us;
	motors.timestamp_sample = now_us;
	motors.reversible_flags = kMotor01ReversibleFlags;

	for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; ++i) {
		motors.control[i] = NAN;
	}

	motors.control[0] = 0.f;
	motors.control[1] = 0.f;
	_actuator_motors_pub.publish(motors);
}

void MyController::minJerkReference(float t, float duration,
				    const matrix::Vector3f &start,
				    const matrix::Vector3f &finish,
				    const matrix::Vector3f &finish_velocity,
				    TrajectoryReference &reference) const
{
	if (duration <= FLT_EPSILON) {
		reference.position = finish;
		reference.velocity = finish_velocity;
		return;
	}

	const float time = math::constrain(t, 0.f, duration);
	const float time2 = time * time;
	const float time3 = time2 * time;
	const float time4 = time3 * time;
	const float time5 = time4 * time;
	const float duration2 = duration * duration;
	const float duration3 = duration2 * duration;
	const float duration4 = duration3 * duration;
	const float duration5 = duration4 * duration;
	const matrix::Vector3f displacement = finish - start;
	// Quintic boundary-value transition: p/v/a are continuous with the
	// supplied MATLAB figure-eight at t=0 (whose initial acceleration is 0).
	const matrix::Vector3f a3 = (displacement * 10.f - finish_velocity * (4.f * duration)) / duration3;
	const matrix::Vector3f a4 = (displacement * -15.f + finish_velocity * (7.f * duration)) / duration4;
	const matrix::Vector3f a5 = (displacement * 6.f - finish_velocity * (3.f * duration)) / duration5;

	reference.position = start + a3 * time3 + a4 * time4 + a5 * time5;
	reference.velocity = a3 * (3.f * time2) + a4 * (4.f * time3) + a5 * (5.f * time4);
	reference.acceleration = a3 * (6.f * time) + a4 * (12.f * time2) + a5 * (20.f * time3);
	reference.jerk = a3 * 6.f + a4 * (24.f * time) + a5 * (60.f * time2);
}

void MyController::figure8Reference(float t, TrajectoryReference &reference,
				    const matrix::Vector3f &time_shift) const
{
	const matrix::Vector3f center = _trajectory_origin_ned + matrix::Vector3f(0.f, 0.f, -0.9f);
	const float sx = _trajectory_omega * (t + time_shift(0));
	const float sy = 2.f * _trajectory_omega * (t + time_shift(1));
	const float sz = _trajectory_omega * (t + time_shift(2));

	reference.position = center + matrix::Vector3f(
		_trajectory_ax * sinf(sx),
		_trajectory_ay * sinf(sy),
		_trajectory_az * sinf(sz));
	reference.velocity = matrix::Vector3f(
		_trajectory_ax * _trajectory_omega * cosf(sx),
		_trajectory_ay * 2.f * _trajectory_omega * cosf(sy),
		_trajectory_az * _trajectory_omega * cosf(sz));
	reference.acceleration = matrix::Vector3f(
		-_trajectory_ax * _trajectory_omega * _trajectory_omega * sinf(sx),
		-_trajectory_ay * 4.f * _trajectory_omega * _trajectory_omega * sinf(sy),
		-_trajectory_az * _trajectory_omega * _trajectory_omega * sinf(sz));
	reference.jerk = matrix::Vector3f(
		-_trajectory_ax * _trajectory_omega * _trajectory_omega * _trajectory_omega * cosf(sx),
		-_trajectory_ay * 8.f * _trajectory_omega * _trajectory_omega * _trajectory_omega * cosf(sy),
		-_trajectory_az * _trajectory_omega * _trajectory_omega * _trajectory_omega * cosf(sz));
}

void MyController::trajectoryReference(float t, TrajectoryReference &reference) const
{
	const matrix::Vector3f center = _trajectory_origin_ned + matrix::Vector3f(0.f, 0.f, -0.9f);

	if (t < _spinup_duration) {
		reference.position = _trajectory_origin_ned;

	} else if (t < _spinup_duration + _takeoff_duration) {
		const matrix::Vector3f figure8_initial_velocity(
			_trajectory_ax * _trajectory_omega,
			_trajectory_ay * 2.f * _trajectory_omega,
			_trajectory_az * _trajectory_omega);
		minJerkReference(t - _spinup_duration, _takeoff_duration,
				 _trajectory_origin_ned, center,
				 figure8_initial_velocity, reference);

	} else {
		figure8Reference(t - _spinup_duration - _takeoff_duration, reference);
	}
}

void MyController::updatePositionLoop(float trajectory_time,
				      const matrix::Vector3f &position,
				      const matrix::Vector3f &velocity)
{
	TrajectoryReference reference{};
	TrajectoryReference shifted{};
	trajectoryReference(trajectory_time, reference);

	if (trajectory_time < _spinup_duration + _takeoff_duration) {
		shifted = reference;

	} else {
		figure8Reference(trajectory_time - _spinup_duration - _takeoff_duration,
				 shifted, _ff_time_shift);
	}

	const matrix::Vector3f position_error = reference.position - position;
	_state.position_integral = constrainElements(
		_state.position_integral + position_error * kPositionPeriod,
		_position_integral_limit);

	matrix::Vector3f velocity_correction = multiplyElements(_kp_position, position_error)
		+ multiplyElements(_ki_position, _state.position_integral);
	velocity_correction = constrainElements(velocity_correction, _velocity_correction_limit);

	_state.position_sp.reference = reference;
	_state.position_sp.accel_ff = multiplyElements(_accel_ff_gain, shifted.acceleration);
	_state.position_sp.jerk_ff = multiplyElements(_accel_ff_gain, shifted.jerk);
	_state.position_sp.velocity_sp = multiplyElements(_velocity_ff_gain, shifted.velocity)
		+ velocity_correction;
	_state.position_sp.velocity_sp_dot = multiplyElements(_velocity_ff_gain, shifted.acceleration)
		+ multiplyElements(_kp_position, reference.velocity - velocity)
		+ multiplyElements(_ki_position, position_error);
	_state.position_sp.position_error = position_error;
}

void MyController::updateVelocityLoop(const matrix::Vector3f &velocity,
				      const matrix::Vector3f &acceleration_estimate)
{
	// The MATLAB velocity loop reads translationalAcceleration() from the
	// plant. In SITL reconstruct the same free-flight quantity from the
	// identified rotor states; differentiating sampled position twice injects
	// a large artificial term into desired_down_axis_dot during takeoff.
	_state.acceleration_estimate = acceleration_estimate;
	const matrix::Vector3f velocity_error = _state.position_sp.velocity_sp - velocity;
	_state.velocity_integral = constrainElements(
		_state.velocity_integral + velocity_error * kVelocityPeriod,
		_velocity_integral_limit);

	const matrix::Vector3f acceleration_command = _state.position_sp.accel_ff
		+ multiplyElements(_kp_velocity, velocity_error)
		+ multiplyElements(_ki_velocity, _state.velocity_integral);
	const matrix::Vector3f force_desired = _mass
		* (matrix::Vector3f(0.f, 0.f, _gravity) - acceleration_command);
	const float force_magnitude = math::max(force_desired.norm(), 1e-9f);
	const matrix::Vector3f desired_down_axis = force_desired / force_magnitude;
	const matrix::Vector3f force_desired_dot = -_mass
		* (_state.position_sp.jerk_ff
		   + multiplyElements(_kp_velocity,
			_state.position_sp.velocity_sp_dot - _state.acceleration_estimate)
		   + multiplyElements(_ki_velocity, velocity_error));
	const matrix::Vector3f projected_force_dot = force_desired_dot
		- desired_down_axis * desired_down_axis.dot(force_desired_dot);

	_state.outer.reference = _state.position_sp.reference;
	_state.outer.velocity_sp = _state.position_sp.velocity_sp;
	_state.outer.acceleration_cmd = acceleration_command;
	_state.outer.desired_down_axis = desired_down_axis;
	_state.outer.desired_down_axis_dot = projected_force_dot / force_magnitude;
	_state.outer.position_error = _state.position_sp.position_error;
	_state.outer.velocity_error = velocity_error;
	_state.outer.thrust_sum_ref = force_magnitude;
}

void MyController::controllerStep(float dt, const matrix::Dcmf &rotation,
				  const matrix::Vector3f &body_rate,
				  const float rotor_feedback[2], ControllerOutput &output)
{
	const float step_dt = math::constrain(dt, 0.002f, 0.02f);
	const matrix::Vector3f e3(0.f, 0.f, 1.f);
	const matrix::Vector3f gamma = rotation * e3;
	matrix::Vector3f gamma_desired = _state.outer.desired_down_axis;

	if (gamma_desired.norm() > 1e-6f) {
		gamma_desired.normalize();

	} else {
		gamma_desired = e3;
	}

	const matrix::Vector3f omega_command_inertial =
		gamma_desired.cross(_state.outer.desired_down_axis_dot)
		+ _direction_gain * gamma.cross(gamma_desired);
	const matrix::Vector3f rate_sp_body = rotation.transpose() * omega_command_inertial;
	float rate_sp[2] {
		math::constrain(rate_sp_body(0), -_rate_sp_limit, _rate_sp_limit),
		math::constrain(rate_sp_body(1), -_rate_sp_limit, _rate_sp_limit)
	};

	if (!_state.rate_initialized) {
		_state.rate_sp_previous[0] = rate_sp[0];
		_state.rate_sp_previous[1] = rate_sp[1];
		_state.rate_initialized = true;

	} else {
		const float decay = expf(-2.f * M_PI_F * _rate_derivative_cutoff_hz * step_dt);

		for (int axis = 0; axis < 2; ++axis) {
			const float raw_derivative = (rate_sp[axis] - _state.rate_sp_previous[axis]) / step_dt;
			_state.rate_sp_dot[axis] = decay * _state.rate_sp_dot[axis]
				+ (1.f - decay) * raw_derivative;
			_state.rate_sp_previous[axis] = rate_sp[axis];
		}
	}

	const float rotor_momentum = _rotor_inertia
		* (math::max(rotor_feedback[0], 0.f) + math::max(rotor_feedback[1], 0.f));
	const float a12 = ((_jy - _jz) * body_rate(2) - rotor_momentum) / _jx;
	const float a21 = ((_jz - _jx) * body_rate(2) + rotor_momentum) / _jy;
	float virtual_acceleration[2] {
		-_rate_gain[0] * body_rate(0) - a12 * rate_sp[1]
			+ _rate_gain[0] * rate_sp[0] + _state.rate_sp_dot[0],
		-_rate_gain[1] * body_rate(1) - a21 * rate_sp[0]
			+ _rate_gain[1] * rate_sp[1] + _state.rate_sp_dot[1]
	};

	for (int axis = 0; axis < 2; ++axis) {
		if (!PX4_ISFINITE(virtual_acceleration[axis])) {
			virtual_acceleration[axis] = 0.f;
		}

		virtual_acceleration[axis] = math::constrain(
			virtual_acceleration[axis], -_accel_limit[axis], _accel_limit[axis]);
	}

	const float torque_sp[2] {_jx * virtual_acceleration[0], _jy * virtual_acceleration[1]};

	// Independent geometric spin phase chi from the attached MATLAB controller.
	const matrix::Vector3f b2_inertial = rotation * matrix::Vector3f(0.f, 1.f, 0.f);
	const matrix::Vector3f b3_inertial = gamma;
	matrix::Vector3f reference_axis(1.f, 0.f, 0.f);
	float projection = reference_axis.dot(b3_inertial);
	matrix::Vector3f phase_normal = reference_axis - projection * b3_inertial;
	float phase_normal_norm = phase_normal.norm();

	if (phase_normal_norm < 1e-4f) {
		reference_axis = matrix::Vector3f(0.f, 1.f, 0.f);
		projection = reference_axis.dot(b3_inertial);
		phase_normal = reference_axis - projection * b3_inertial;
		phase_normal_norm = math::max(phase_normal.norm(), 1e-4f);
	}

	const matrix::Vector3f tangent1 = phase_normal / phase_normal_norm;
	matrix::Vector3f tangent2 = b3_inertial.cross(tangent1);

	if (tangent2.norm() > 1e-6f) {
		tangent2.normalize();
	}

	const float chi = atan2f(b2_inertial.dot(tangent2), b2_inertial.dot(tangent1));
	const matrix::Vector3f b3_dot = rotation * body_rate.cross(e3);
	const float projection_dot = reference_axis.dot(b3_dot);
	const matrix::Vector3f phase_normal_dot =
		-projection_dot * b3_inertial - projection * b3_dot;
	const matrix::Vector3f tangent1_dot =
		(phase_normal_dot - tangent1 * tangent1.dot(phase_normal_dot)) / phase_normal_norm;
	const float chi_dot = body_rate(2) - tangent2.dot(tangent1_dot);
	const float phase_schedule = math::constrain(
		(fabsf(chi_dot) - _gz_phase_spin_start)
		/ (_gz_phase_spin_full - _gz_phase_spin_start), 0.f, 1.f);
	const float chi_modulated = chi + phase_schedule * copysignf(_gz_phase_lead, chi_dot);

	const matrix::Vector3f desired_torque_inertial =
		rotation * matrix::Vector3f(torque_sp[0], torque_sp[1], 0.f);
	const matrix::Vector3f desired_torque_perpendicular = desired_torque_inertial
		- b3_inertial * b3_inertial.dot(desired_torque_inertial);
	float alpha_raw[2] {
		(-2.f / _arm_length) * tangent1.dot(desired_torque_perpendicular),
		(-2.f / _arm_length) * tangent2.dot(desired_torque_perpendicular)
	};

	if (!PX4_ISFINITE(alpha_raw[0]) || !PX4_ISFINITE(alpha_raw[1])) {
		alpha_raw[0] = 0.f;
		alpha_raw[1] = 0.f;
	}

	const float alpha_decay = expf(-_alpha_filter_rate * step_dt);
	_state.alpha[0] = alpha_decay * _state.alpha[0] + (1.f - alpha_decay) * alpha_raw[0];
	_state.alpha[1] = alpha_decay * _state.alpha[1] + (1.f - alpha_decay) * alpha_raw[1];
	const float delta_raw = _state.alpha[0] * cosf(chi_modulated)
		+ _state.alpha[1] * sinf(chi_modulated);
	const float thrust_sum_max = 2.2f * _mass * _gravity;
	const float thrust_sum = math::min(
		math::max(_state.outer.thrust_sum_ref, fabsf(delta_raw) + 0.10f), thrust_sum_max);
	const float delta_limit = math::max(thrust_sum - 1e-6f, 0.f);
	const float delta = math::constrain(delta_raw, -delta_limit, delta_limit);
	const float thrust[2] {
		math::max(0.5f * (thrust_sum - delta), 0.f),
		math::max(0.5f * (thrust_sum + delta), 0.f)
	};

	const float motor_desired[2] {
		math::constrain(sqrtf(thrust[0] / _thrust_coefficient) - body_rate(2), 0.f, _motor_max),
		math::constrain(sqrtf(thrust[1] / _thrust_coefficient) - body_rate(2), 0.f, _motor_max)
	};
	const float motor_base = math::constrain(
		sqrtf(0.5f * thrust_sum / _thrust_coefficient) - body_rate(2), 0.f, _motor_max);
	const float motor_operating_point = sqrtf(_mass * _gravity / (2.f * _thrust_coefficient))
		- _body_spin_nominal;
	const float slow_delta = motor_base - motor_operating_point;

	if (!_state.motor_comp_initialized) {
		for (int motor = 0; motor < 2; ++motor) {
			_state.motor_slow_filter[motor] = slow_delta;
			_state.motor_command_previous[motor] = motor_desired[motor];
		}

		_state.motor_comp_initialized = true;

	} else {
		for (int motor = 0; motor < 2; ++motor) {
			const float decay = expf(-step_dt / _motor_inverse_lambda[motor]);
			_state.motor_slow_filter[motor] = decay * _state.motor_slow_filter[motor]
				+ (1.f - decay) * slow_delta;
		}
	}

	float motor_command[2] {};

	for (int motor = 0; motor < 2; ++motor) {
		const float slow_command = motor_operating_point
			+ (_state.motor_slow_filter[motor]
			   + (_motor_tau[motor] / _motor_inverse_lambda[motor])
			   * (slow_delta - _state.motor_slow_filter[motor])) / _motor_gain[motor];
		const float phase_ideal = atanf(chi_dot * _motor_tau[motor]);
		const float phase_lead = math::constrain(
			_motor_sync_blend * phase_ideal,
			-_motor_phase_lead_max[motor], _motor_phase_lead_max[motor]);
		const float gain_ideal = sqrtf(1.f + (fabsf(chi_dot) * _motor_tau[motor])
			* (fabsf(chi_dot) * _motor_tau[motor])) / _motor_gain[motor];
		const float sync_gain = math::min(
			1.f + _motor_sync_blend * (gain_ideal - 1.f), _motor_sync_gain_max[motor]);
		const float phase = chi_modulated + phase_lead;
		const float phase_delta = math::constrain(
			_state.alpha[0] * cosf(phase) + _state.alpha[1] * sinf(phase),
			-delta_limit, delta_limit);
		const float phase_thrust = motor == 0
			? 0.5f * (thrust_sum - phase_delta)
			: 0.5f * (thrust_sum + phase_delta);
		const float phase_motor = math::constrain(
			sqrtf(math::max(phase_thrust, 0.f) / _thrust_coefficient) - body_rate(2),
			0.f, _motor_max);
		const float unclipped = slow_command + sync_gain * (phase_motor - motor_base);
		const float max_step = _motor_slew_rate[motor] * step_dt;
		motor_command[motor] = math::constrain(
			_state.motor_command_previous[motor]
			+ math::constrain(unclipped - _state.motor_command_previous[motor], -max_step, max_step),
			0.f, _motor_max);
		_state.motor_command_previous[motor] = motor_command[motor];
	}

	output.outer = _state.outer;
	output.omega_command[0] = motor_command[0];
	output.omega_command[1] = motor_command[1];
	output.thrust_command[0] = thrust[0];
	output.thrust_command[1] = thrust[1];
	output.rate_sp[0] = rate_sp[0];
	output.rate_sp[1] = rate_sp[1];
	output.torque_sp[0] = torque_sp[0];
	output.torque_sp[1] = torque_sp[1];
	output.alpha_raw[0] = alpha_raw[0];
	output.alpha_raw[1] = alpha_raw[1];
	output.alpha[0] = _state.alpha[0];
	output.alpha[1] = _state.alpha[1];
	output.delta = delta;
	output.phase_chi = chi;
	output.phase_rate = chi_dot;
}

void MyController::Run()
{
	if (should_exit()) {
		_birotor_state_sub.unregisterCallback();
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	const uint64_t now_us = hrt_absolute_time();
	_birotor_state_sub.update(&_estimator);
	_armed_sub.update(&_armed);

	float dt = kAttitudePeriod;

	if (_last_run_us != 0) {
		dt = math::constrain((now_us - _last_run_us) * 1e-6f, 0.002f, 0.02f);
	}

	_last_run_us = now_us;

	if (!_armed.armed) {
		if (_was_armed) {
			PX4_INFO("MATLAB v5 figure-eight controller stopped");
		}

		resetControllerState();
		_trajectory_start_us = 0;
		_trajectory_origin_initialized = false;
		_last_motor_command[0] = 0.f;
		_last_motor_command[1] = 0.f;
		_was_armed = false;
		publishStoppedMotors(now_us);
		return;
	}

	const bool estimator_time_valid = _estimator.timestamp != 0
		&& now_us >= _estimator.timestamp
		&& now_us - _estimator.timestamp < kEstimatorMaxAgeUs;
	float quaternion_array[4] {
		_estimator.q[0], _estimator.q[1], _estimator.q[2], _estimator.q[3]
	};
	const float quaternion_norm = sqrtf(
		quaternion_array[0] * quaternion_array[0]
		+ quaternion_array[1] * quaternion_array[1]
		+ quaternion_array[2] * quaternion_array[2]
		+ quaternion_array[3] * quaternion_array[3]);
	bool finite_state = PX4_ISFINITE(quaternion_norm) && quaternion_norm > 0.5f && quaternion_norm < 1.5f;

	for (int i = 0; i < 3; ++i) {
		finite_state = finite_state && PX4_ISFINITE(_estimator.position[i])
			&& PX4_ISFINITE(_estimator.velocity[i])
			&& PX4_ISFINITE(_estimator.angular_velocity[i]);
	}

	const bool estimator_valid = _estimator.valid && _estimator.mocap_valid
		&& _estimator.gyro_valid && _estimator.bias_valid
		&& estimator_time_valid && finite_state;

	if (!estimator_valid) {
		resetControllerState();
		_trajectory_start_us = 0;
		publishStoppedMotors(now_us);

		if (now_us - _last_invalid_warning_us > 1000000) {
			PX4_WARN("estimator invalid; motors stopped (state=%d mocap=%d gyro=%d bias=%d)",
				 (int)_estimator.valid, (int)_estimator.mocap_valid,
				 (int)_estimator.gyro_valid, (int)_estimator.bias_valid);
			_last_invalid_warning_us = now_us;
		}

		return;
	}

	for (float &component : quaternion_array) {
		component /= quaternion_norm;
	}

	const matrix::Quatf attitude_quaternion(quaternion_array);
	const matrix::Dcmf rotation(attitude_quaternion);
	const matrix::Eulerf euler(attitude_quaternion);
	const matrix::Vector3f position(
		_estimator.position[0], _estimator.position[1], _estimator.position[2]);
	const matrix::Vector3f velocity(
		_estimator.velocity[0], _estimator.velocity[1], _estimator.velocity[2]);
	const matrix::Vector3f body_rate(
		_estimator.angular_velocity[0], _estimator.angular_velocity[1], _estimator.angular_velocity[2]);

	if (!_trajectory_origin_initialized) {
		_trajectory_origin_ned = position;
		_trajectory_origin_initialized = true;
		_trajectory_start_us = now_us;
		resetControllerState();
		PX4_INFO("MATLAB v5 full controller started: takeoff then 3D figure-eight");
	}

	_was_armed = true;
	const float trajectory_time = (now_us - _trajectory_start_us) * 1e-6f;

	// Exact zero-order-hold propagation of the same identified affine motor
	// model used by the Gazebo plant. This state substitutes for the generic
	// gz_bridge ESC topic, which echoes commands rather than actual rotor RPM.
	for (int motor = 0; motor < 2; ++motor) {
		const float motor_command = math::max(-_last_motor_command[motor], 0.f);
		const float motor_operating_point = sqrtf(
			_mass * _gravity / (2.f * _thrust_coefficient)) - _body_spin_nominal;
		const float motor_equilibrium = motor_command < 1e-6f ? 0.f
			: motor_operating_point
			  + _motor_gain[motor] * (motor_command - motor_operating_point);
		const float decay = expf(-dt / _motor_tau[motor]);
		_state.motor_speed_estimate[motor] = motor_equilibrium
			+ (_state.motor_speed_estimate[motor] - motor_equilibrium) * decay;
	}

	const float aero_speed_1 = _state.motor_speed_estimate[0] + body_rate(2);
	const float aero_speed_2 = _state.motor_speed_estimate[1] + body_rate(2);
	const float thrust_sum_estimate = _thrust_coefficient
		* (aero_speed_1 * aero_speed_1 + aero_speed_2 * aero_speed_2);
	const matrix::Vector3f acceleration_estimate =
		matrix::Vector3f(0.f, 0.f, _gravity)
		- (rotation * matrix::Vector3f(0.f, 0.f, 1.f))
		  * (thrust_sum_estimate / _mass);

	if ((_attitude_tick % 6u) == 0u) {
		updatePositionLoop(trajectory_time, position, velocity);
	}

	if ((_attitude_tick % 3u) == 0u) {
		updateVelocityLoop(velocity, acceleration_estimate);
	}

	++_attitude_tick;
	float rotor_feedback[2] {};

	for (int motor = 0; motor < 2; ++motor) {
		rotor_feedback[motor] = _state.motor_speed_estimate[motor];
	}

	ControllerOutput output{};
	controllerStep(dt, rotation, body_rate, rotor_feedback, output);
	const float signed_command[2] {-output.omega_command[0], -output.omega_command[1]};
	const float normalized_command[2] {
		math::constrain(signed_command[0] / _motor_max, -1.f, 0.f),
		math::constrain(signed_command[1] / _motor_max, -1.f, 0.f)
	};
	_last_motor_command[0] = signed_command[0];
	_last_motor_command[1] = signed_command[1];

	actuator_motors_s motors{};
	motors.timestamp = now_us;
	motors.timestamp_sample = _estimator.timestamp_sample;
	motors.reversible_flags = kMotor01ReversibleFlags;

	for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; ++i) {
		motors.control[i] = NAN;
	}

	motors.control[0] = normalized_command[0];
	motors.control[1] = normalized_command[1];
	_actuator_motors_pub.publish(motors);

	my_controller_status_s status{};
	status.timestamp = now_us;
	status.timestamp_sample = _estimator.timestamp_sample;
	status.estimator_timestamp = _estimator.timestamp;
	status.estimator_timestamp_sample = _estimator.timestamp_sample;
	status.estimator_valid = _estimator.valid;
	status.mocap_valid = _estimator.mocap_valid;
	status.gyro_valid = _estimator.gyro_valid;
	status.bias_valid = _estimator.bias_valid;
	status.estimator_reset_counter = _estimator.reset_counter;
	status.phi = euler.phi();
	status.theta = euler.theta();
	status.psi = euler.psi();
	status.rate_p = body_rate(0);
	status.rate_q = body_rate(1);
	status.rate_r = body_rate(2);
	status.mocap_age_s = _estimator.mocap_age_s;
	status.mocap_dt_s = _estimator.mocap_dt_s;
	status.attitude_residual_norm = _estimator.attitude_residual_norm;
	status.position_residual_norm = _estimator.position_residual_norm;
	status.gyro_device_id = _estimator.gyro_device_id;
	status.omega1_meas = rotor_feedback[0];
	status.omega2_meas = rotor_feedback[1];

	for (int i = 0; i < 3; ++i) {
		status.position[i] = position(i);
		status.velocity[i] = velocity(i);
		status.att_q[i + 1] = quaternion_array[i + 1];
		status.gyro_bias[i] = _estimator.gyro_bias[i];
		status.reference_position[i] = output.outer.reference.position(i);
		status.reference_velocity[i] = output.outer.reference.velocity(i);
		status.reference_acceleration[i] = output.outer.reference.acceleration(i);
	}

	status.att_q[0] = quaternion_array[0];
	status.zd_x = output.outer.desired_down_axis(0);
	status.zd_y = output.outer.desired_down_axis(1);
	status.zd_z = output.outer.desired_down_axis(2);
	status.zd_dot_x = output.outer.desired_down_axis_dot(0);
	status.zd_dot_y = output.outer.desired_down_axis_dot(1);
	status.zd_dot_z = output.outer.desired_down_axis_dot(2);
	status.u1_ref = output.outer.thrust_sum_ref;
	status.alpha_cf = output.alpha[0];
	status.alpha_sf = output.alpha[1];
	status.eta_u = 0.f;
	status.p_d = output.rate_sp[0];
	status.q_d = output.rate_sp[1];
	status.tau_x_d = output.torque_sp[0];
	status.tau_y_d = output.torque_sp[1];
	status.u1_cmd = output.thrust_command[0] + output.thrust_command[1];
	status.delta = output.delta;
	status.t1_cmd = output.thrust_command[0];
	status.t2_cmd = output.thrust_command[1];
	status.omega1_cmd = signed_command[0];
	status.omega2_cmd = signed_command[1];
	status.motor1_norm = normalized_command[0];
	status.motor2_norm = normalized_command[1];
	_controller_status_pub.publish(status);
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
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;
	PX4_ERR("allocation failed");
	return PX4_ERROR;
}

int MyController::print_status()
{
	PX4_INFO("MATLAB v5 full cascade: position 24 ms, velocity 12 ms, S2/SPC 4 ms");
	PX4_INFO("trajectory Ax=%.2f Ay=%.2f Az=%.2f omega=%.2f rad/s",
		 (double)_trajectory_ax, (double)_trajectory_ay,
		 (double)_trajectory_az, (double)_trajectory_omega);
	PX4_INFO("motors clockwise-from-above, PX4 command=(%.1f %.1f) rad/s",
		 (double)_last_motor_command[0], (double)_last_motor_command[1]);
	return 0;
}

int MyController::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int MyController::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Full controller ported from birotor_figure8_tracking_sim_tuned_v5.m:
- NED/FRD position PI and velocity PI cascade
- S2 geometric thrust-axis control
- structure-preserving transverse rate control with relative rotor momentum
- geometric spin phase and identified two-motor inverse compensation
- 3D figure-eight trajectory after a 5 s minimum-jerk takeoff

Both rotors rotate clockwise viewed from above and generate upward lift. The
controller keeps clockwise physical speed positive internally and converts it
to the negative reversible PX4/Gazebo command only at the actuator boundary.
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
