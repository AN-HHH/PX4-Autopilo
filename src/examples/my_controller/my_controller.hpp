#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/birotor_estimator_state.h>
#include <uORB/topics/my_controller_status.h>

#include <matrix/matrix/math.hpp>

class MyController :
	public ModuleBase<MyController>,
	public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	MyController();
	~MyController() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();
	int print_status() override;

private:
	void Run() override;
	void resetControllerState();
	void publishStoppedMotors(uint64_t now_us);

	struct TrajectoryReference {
		matrix::Vector3f position{};
		matrix::Vector3f velocity{};
		matrix::Vector3f acceleration{};
		matrix::Vector3f jerk{};
	};

	struct PositionSetpoint {
		TrajectoryReference reference{};
		matrix::Vector3f velocity_sp{};
		matrix::Vector3f velocity_sp_dot{};
		matrix::Vector3f accel_ff{};
		matrix::Vector3f jerk_ff{};
		matrix::Vector3f position_error{};
	};

	struct OuterLoopOutput {
		TrajectoryReference reference{};
		matrix::Vector3f velocity_sp{};
		matrix::Vector3f acceleration_cmd{};
		matrix::Vector3f desired_down_axis{0.f, 0.f, 1.f};
		matrix::Vector3f desired_down_axis_dot{};
		matrix::Vector3f position_error{};
		matrix::Vector3f velocity_error{};
		float thrust_sum_ref{0.f};
	};

	struct ControllerState {
		matrix::Vector3f position_integral{};
		matrix::Vector3f velocity_integral{};
		matrix::Vector3f acceleration_estimate{};
		PositionSetpoint position_sp{};
		OuterLoopOutput outer{};
		float alpha[2]{};
		float rate_sp_previous[2]{};
		float rate_sp_dot[2]{};
		float motor_slow_filter[2]{};
		float motor_command_previous[2]{};
		float motor_speed_estimate[2]{};
		bool rate_initialized{false};
		bool motor_comp_initialized{false};
	};

	struct ControllerOutput {
		OuterLoopOutput outer{};
		float omega_command[2]{}; // positive physical clockwise magnitudes
		float thrust_command[2]{};
		float rate_sp[2]{};
		float torque_sp[2]{};
		float alpha_raw[2]{};
		float alpha[2]{};
		float delta{0.f};
		float phase_chi{0.f};
		float phase_rate{0.f};
	};

	void minJerkReference(float t, float duration,
			      const matrix::Vector3f &start,
			      const matrix::Vector3f &finish,
			      const matrix::Vector3f &finish_velocity,
			      TrajectoryReference &reference) const;
	void figure8Reference(float t, TrajectoryReference &reference,
			      const matrix::Vector3f &time_shift = matrix::Vector3f{}) const;
	void trajectoryReference(float t, TrajectoryReference &reference) const;
	void updatePositionLoop(float trajectory_time, const matrix::Vector3f &position,
				const matrix::Vector3f &velocity);
	void updateVelocityLoop(const matrix::Vector3f &velocity,
				const matrix::Vector3f &acceleration_estimate);
	void controllerStep(float dt, const matrix::Dcmf &rotation,
			    const matrix::Vector3f &body_rate,
			    const float rotor_feedback[2], ControllerOutput &output);

	// uORB
	uORB::SubscriptionCallbackWorkItem _birotor_state_sub{this, ORB_ID(birotor_estimator_state)};
	uORB::Subscription _armed_sub{ORB_ID(actuator_armed)};
	uORB::Publication<actuator_motors_s> _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<my_controller_status_s> _controller_status_pub{ORB_ID(my_controller_status)};

	birotor_estimator_state_s _estimator{};
	actuator_armed_s _armed{};
	ControllerState _state{};

	float _last_motor_command[2]{}; // signed PX4 convention
	uint64_t _last_run_us{0};
	uint64_t _trajectory_start_us{0};
	uint64_t _last_invalid_warning_us{0};
	uint32_t _attitude_tick{0};
	bool _was_armed{false};
	bool _trajectory_origin_initialized{false};
	matrix::Vector3f _trajectory_origin_ned{};

	// MATLAB v5 physical parameters (NED/FRD).
	static constexpr float _mass{0.796f};
	static constexpr float _gravity{9.81f};
	static constexpr float _arm_length{0.14f};
	static constexpr float _jx{0.003508827191385f};
	static constexpr float _jy{0.004419378328961f};
	static constexpr float _jz{0.005180605686554f};
	static constexpr float _rotor_inertia{2.46e-5f};
	static constexpr float _thrust_coefficient{5.26799e-6f};
	static constexpr float _motor_max{1381.6f};
	static constexpr float _body_spin_nominal{-9.f};

	// MATLAB trajectory. Its NED center is anchored 0.9 m above the arming
	// position because the Gazebo world origin is at the ground plane.
	static constexpr float _spinup_duration{2.f};
	static constexpr float _takeoff_duration{5.f};
	static constexpr float _trajectory_ax{0.7f};
	static constexpr float _trajectory_ay{0.4f};
	static constexpr float _trajectory_az{0.50f};
	static constexpr float _trajectory_omega{0.20f};
	const matrix::Vector3f _ff_time_shift{0.05053242f, 0.11739268f, 0.f};
	const matrix::Vector3f _velocity_ff_gain{1.02680242f, 1.12442655f, 1.f};
	const matrix::Vector3f _accel_ff_gain{0.94353747f, 0.82164631f, 1.f};

	// Cascaded position and velocity PI gains and limits.
	const matrix::Vector3f _kp_position{1.58370289f, 1.30836099f, 2.f};
	const matrix::Vector3f _ki_position{0.002f, 0.003f, 0.100f};
	const matrix::Vector3f _kp_velocity{0.80558578f, 0.76258475f, 3.f};
	const matrix::Vector3f _ki_velocity{0.008f, 0.010f, 0.200f};
	const matrix::Vector3f _position_integral_limit{1.5f, 1.5f, 0.5f};
	const matrix::Vector3f _velocity_integral_limit{2.f, 2.f, 1.f};
	const matrix::Vector3f _velocity_correction_limit{2.f, 2.f, 2.f};

	// S2 direction controller, structure-preserving rate controller and motor inverse.
	static constexpr float _direction_gain{0.96664068f};
	const float _rate_gain[2]{1.33178664f, 4.30907331f};
	static constexpr float _rate_derivative_cutoff_hz{6.47907059f};
	static constexpr float _rate_sp_limit{8.f};
	const float _accel_limit[2]{150.f, 150.f};
	static constexpr float _alpha_filter_rate{47.39268788f};
	// Gazebo transport / zero-order-hold phase measured by demodulating actual
	// differential thrust in SITL. This corrects the interface only; the
	// supplied MATLAB gains and identified per-motor inverse remain unchanged.
	static constexpr float _gz_phase_lead{0.785398163f};
	static constexpr float _gz_phase_spin_start{5.f};
	static constexpr float _gz_phase_spin_full{9.f};
	const float _motor_gain[2]{12.2035f / 12.4125f, 10.1064f / 10.0871f};
	const float _motor_tau[2]{1.f / 12.4125f, 1.f / 10.0871f};
	const float _motor_inverse_lambda[2]{0.060f, 0.070f};
	static constexpr float _motor_sync_blend{0.63627033f};
	const float _motor_sync_gain_max[2]{1.65f, 1.75f};
	const float _motor_phase_lead_max[2]{0.95993109f, 1.04719755f};
	const float _motor_slew_rate[2]{450.f, 450.f};
};
