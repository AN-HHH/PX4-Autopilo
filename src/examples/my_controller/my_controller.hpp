#pragma once

#include <cmath>

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include <uORB/topics/birotor_estimator_state.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/motor_compensation_status.h>
#include <uORB/topics/my_controller_status.h>
#include <uORB/topics/vehicle_command.h>

#include <matrix/matrix/math.hpp>

class MyController :
	public ModuleBase<MyController>,
	public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	MyController();
	~MyController() override = default;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();
	int print_status() override;

private:
	void Run() override;

	// Snapshot of measured controller inputs. This is populated only from
	// birotor_estimator_state and DroneCAN telemetry; it is not a plant model.
	struct ControllerInput {
		float phi{0.f};
		float theta{0.f};
		float psi{0.f};
		float p{0.f};
		float q{0.f};
		float r{0.f};
		float omega1{0.f};
		float omega2{0.f};
	};

	struct ControllerCommand {
		matrix::Vector3f zd_cmd_E{0.f, 0.f, 1.f};
		matrix::Vector3f zd_dot_cmd_E{0.f, 0.f, 0.f};
		float u1_ref{0.f};
	};

	struct ControllerState {
		float alpha[2]{};
		float rate_sp_prev[2]{};
		float rate_sp_dot[2]{};
		bool rate_initialized{false};
	};

	struct ControllerOutput {
		float omega1_cmd{0.f};
		float omega2_cmd{0.f};
		float T1_cmd{0.f};
		float T2_cmd{0.f};

		float rate_sp[2]{};
		float rate_sp_dot[2]{};
		float virtual_accel_des[2]{};
		float virtual_accel_cmd[2]{};
		float gyro_coupling[2]{};
		float torque_sp[2]{};
		float alpha_raw[2]{};
		float thrust_sum_cmd{0.f};
		float delta_unadvanced{0.f};
		float delta_raw{0.f};
		float delta_cmd{0.f};
		float instantaneous_torque_y_cmd{0.f};
		matrix::Vector3f thrust_axis_error_E{0.f, 0.f, 0.f};
		float phase_chi{0.f};
		float phase_rate{0.f};
		float phase_chi_mod{0.f};
		float carrier_phase_lead{0.f};
		float carrier_phase_gain{1.f};
		bool rate_sp_limited[2]{};
		bool accel_limited[2]{};
		bool delta_limited{false};
		bool thrust_upper_limited{false};

		// Positive actuator-command magnitudes. The ESC maps positive commands
		// to counter-clockwise rotor rotation when viewed from above.
		float motor_target[2]{};
		float motor_common_target{0.f};
		float motor_sync_target[2]{};
		float motor_slow_inverse[2]{};
		float motor_slow_command[2]{};
		float motor_sync_command[2]{};
		float motor_prelimit[2]{};
		float motor_correction[2]{};
		float motor_phase_ideal[2]{};
		float motor_phase_command[2]{};
		float motor_gain_ideal[2]{1.f, 1.f};
		float motor_gain_command[2]{1.f, 1.f};
		float motor_compensation_blend{0.f};
		bool motor_hard_limited[2]{};
		bool motor_correction_rate_limited[2]{};
		bool motor_output_rate_limited[2]{};
	};

	struct MotorCompensationState {
		float slow_inverse_delta[2]{};
		float previous_slow_delta{0.f};
		float correction[2]{};
		float applied[2]{};
		bool inverse_initialized{false};
	};

	void controllerStep(float tk, float dt,
			    const ControllerInput &xp,
			    const ControllerCommand &cmd,
			    ControllerState &xc,
			    ControllerOutput &out);
	void resetControllerState();
	void resetMotorCompensationState();

	void publishStoppedMotors(uint64_t now_us);

	// ---------- uORB ----------
	uORB::Subscription _birotor_state_sub{ORB_ID(birotor_estimator_state)};
	uORB::Subscription _manual_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _esc_status_sub{ORB_ID(esc_status)};
	uORB::Subscription _armed_sub{ORB_ID(actuator_armed)};
	uORB::Subscription _battery_status_sub{ORB_ID(battery_status)};

	uORB::Publication<actuator_motors_s> _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<my_controller_status_s> _my_controller_status_pub{ORB_ID(my_controller_status)};
	uORB::Publication<motor_compensation_status_s> _motor_compensation_status_pub{ORB_ID(motor_compensation_status)};
	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ORB_ID(vehicle_command)};

	bool _attitude_disarm_sent{false};

	// ---------- cache ----------
	birotor_estimator_state_s _birotor_state{};
	manual_control_setpoint_s _manual{};
	actuator_armed_s _armed{};
	battery_status_s _battery_status{};

	float _motor1_rpm_meas{NAN};
	float _motor2_rpm_meas{NAN};
	uint64_t _motor1_rpm_timestamp_us{0};
	uint64_t _motor2_rpm_timestamp_us{0};
	float _esc_voltage[2]{NAN, NAN};
	float _esc_current[2]{NAN, NAN};
	float _esc_temperature[2]{NAN, NAN};
	uint8_t _esc_online_flags{0};

	// Negative FRD rotor-speed estimates used only when ESC RPM is unavailable.
	float _last_omega1_controller{0.f};
	float _last_omega2_controller{0.f};

	uint64_t _last_ctrl_time_us{0};
	uint64_t _last_invalid_warn_us{0};
	uint64_t _control_start_time_us{0};

	ControllerState _xc{};
	MotorCompensationState _motor_compensation_state{};

	matrix::Vector3f _zd_prev_E{0.f, 0.f, 1.f};
	matrix::Vector3f _zd_dot_prev_E{0.f, 0.f, 0.f};

	// ---------- parameters ----------
	// float _m{1.42668381f};
	float _m{0.796f};
	float _g{9.81f};
	float _l{0.14f};

	// float _Jx{0.00212844f};
	// float _Jy{0.01906274f};
	// float _Jz{0.01775539f};
	float _Jx{0.003508827191385f};
	float _Jy{0.004419378328961f};
	float _Jz{0.005180605686554f};
	float _Jr{2.46e-5f};

	float _b{5.26799e-6f};

	// MATLAB birotor_figure8_tracking_sim_tuned_v5 attitude-only controller.
	// The position/velocity loops and simulated plant are intentionally absent.
	float _sp_k_R{0.96664068f};
	float _sp_k_D[2]{1.33178664f, 4.30907331f};
	float _sp_rate_derivative_cutoff_hz{6.47907059f};
	float _sp_rate_des_limit{8.f};
	float _sp_accel_limit[2]{150.f, 150.f};
	float _sp_alpha_filter_rate{47.39268788f};
	float _phase_reference_min_norm{1e-4f};
	// MATLAB SPC carrier-phase compensation:
	// lead=sign(chi_dot)*min(atan(|chi_dot|*tau_hat), lead_max).
	bool _enable_sp_phase_lead_comp{true};
	float _sp_phase_tau_hat{0.032f};
	float _sp_phase_lead_max{0.436332313f}; // 25 deg
	float _sp_phase_gain_max{1.f};
	float _sp_phase_comp_min_rate{0.5f};

	// Collective-thrust allocation and numerical guards.
	float _u1_min_margin{0.10f};
	float _u1_controller_max_factor{2.2f};
	float _eps_norm{1e-12f};

	float _omega_max{1381.6f};

	// First-order magnitude models identified from the real CAN1/CAN2 ESC logs:
	// abs(omega_controller)(s) / omega_actuator(s) = K / (tau*s + 1).
	// CAN1 is at +x_B and CAN2 is at -x_B.
	float _motor_compensation_gain[2]{0.982f, 1.002f};
	float _motor_compensation_tau[2]{0.0787f, 0.0979f};
	bool _enable_sp_motor_compensation{true};
	float _motor_compensation_slow_beta{0.60f};
	float _motor_compensation_amplitude_beta{0.96f};//0.88
	float _motor_compensation_phase_beta{1.0f};//1
	float _motor_inverse_filter_tau{0.040f};
	float _motor_compensation_amplitude_max{1.45f};
	float _motor_compensation_phase_max{0.95993108f}; // 45 deg
	float _motor_compensation_spin_start{5.f};
	float _motor_compensation_spin_full{9.f};
	float _motor_compensation_correction_rate[2]{400.f, 300.f}; // rad/s^2
	float _motor_command_rate_limit{450.f}; // rad/s^2
	// Expected clockwise body spin in PX4 FRD (positive r).
	float _motor_operating_spin_rate{9.f};

	// ---------- manual mapping ----------
	float _max_tilt_angle{0.35f};     // rad, 左摇杆最大倾斜角，约 20 度
	float _u1_min_factor{0.0f};       // 右摇杆最低：0.0 mg
	float _u1_max_factor{2.5f};       // 右摇杆最高：2.57 mg

	float _zd_dot_lpf_hz{8.0f};

	// 如果 ESC 没有 RPM 回传，则用上一周期命令估计 omega
	float _min_rpm_for_feedback{300.f};

};
