#pragma once

#include <cmath>

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include <uORB/topics/birotor_estimator_state.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/rpm.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_armed.h>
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

	struct PlantState {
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
		matrix::Vector3f zd_ddot_cmd_E{0.f, 0.f, 0.f};
		matrix::Vector3f position_sp_E{0.f, 0.f, 0.f};
		matrix::Vector3f position_error_E{0.f, 0.f, 0.f};
		matrix::Vector3f position_accel_cmd_E{0.f, 0.f, 0.f};
		float u1_ref{0.f};
	};

	struct BiquadState {
		float x1{0.f};
		float x2{0.f};
		float y1{0.f};
		float y2{0.f};
		bool initialized{false};
	};

	struct ControllerState {
		// MATLAB xc = [alpha_cf; alpha_sf; eta_u; theta_p_hat(2);
		//              theta_q_hat(2); d_hat(2); rho_hat(2); beta_hat(2)].
		float alpha_control_cf{0.f};
		float alpha_control_sf{0.f};

		float alpha_gravity_cf{0.f};
		float alpha_gravity_sf{0.f};

		float alpha_cf{0.f};
		float alpha_sf{0.f};
		float eta_u{0.f};
		float theta_p_hat[2]{};
		float theta_q_hat[2]{};
		float d_hat[2]{};
		float rho_hat[2]{};
		float beta_hat[2]{1.f, 1.f};

		// Kept as raw-rate mirrors for internal diagnostics.
		float q_damping_filtered{0.f};
		float r_filtered{0.f};

		// Retained for compatibility with the previous controller state layout.
		BiquadState p_rate_notch{};
		BiquadState q_rate_notch{};

		// Retained under the old field names so existing log-analysis scripts
		// remain usable after replacing the LQR. Only lqr_last_torque_cmd is
		// active; the former LQR actuator states are held at zero.
		float lqr_tau_fast{0.f};
		float lqr_tau_slow{0.f};
		float lqr_last_torque_cmd{0.f};
	};

	struct ControllerOutput {
		float omega1_cmd{0.f};
		float omega2_cmd{0.f};

		float T1_cmd{0.f};
		float T2_cmd{0.f};

		float p_d{0.f};
		float q_d{0.f};
		float tau_x_d{0.f};
		float tau_y_d{0.f};
		float gimbal_tau_g_x{0.f};
		float gimbal_tau_g_y{0.f};
		float gimbal_gravity_blend{0.f};
		float tau_x_applied{0.f};
		float tau_y_applied{0.f};
		float u1_cmd{0.f};
		float delta{0.f};

		float lqr_tau_est{0.f};
		float lqr_tau_fast{0.f};
		float lqr_tau_slow{0.f};
		float lqr_torque_cmd_prev{0.f};
		float lqr_spin_schedule{0.f};
		float lqr_rotor_speed_schedule{0.f};
		float lqr_torque_effectiveness{0.f};
		float lqr_rate_p_notched{0.f};
		float lqr_rate_q_notched{0.f};
		float lqr_gain[7]{};

		matrix::Vector3f reduced_attitude_error_E{0.f, 0.f, 0.f};
		matrix::Vector3f angular_rate_sp_E{0.f, 0.f, 0.f};
		matrix::Vector3f angular_rate_error_E{0.f, 0.f, 0.f};
		matrix::Vector3f phase_sync_axis_E{0.f, 0.f, 0.f};
		float phase_sync_angle{0.f};
		float phase_sync_blend{0.f};
		float phase_sync_torque_unconstrained{0.f};

		// Adaptive-robust-backstepping diagnostics kept internally; the fixed-size
		// legacy uORB topic exposes a compact subset through its compatibility fields.
		float z_p{0.f};
		float z_q{0.f};
		float alpha_c_raw{0.f};
		float alpha_s_raw{0.f};
		float delta_raw{0.f};
		float tau_model[2]{};
		float tau_rob[2]{};
		float theta_p_hat[2]{};
		float theta_q_hat[2]{};
		float d_hat[2]{};
		float rho_hat[2]{};
		float beta_hat[2]{1.f, 1.f};
		float adapt_gain{0.f};
		float phase_lead{0.f};
		float phase_gain{1.f};
	};

	/*
	 * Identified command -> ESC/motor speed model around the hover point:
	 *
	 *   G(s) = k_fast / (tau_fast*s + 1)
	 *        + k_slow / (tau_slow*s + 1)
	 *
	 * The two states are kept in rad/s relative to the identified operating
	 * point.  The short prediction history lets a delayed ESC RPM sample be
	 * compared with the prediction at the same source timestamp.
	 */
	struct MotorActuatorModel {
		float command_op{0.f};
		float measured_op{0.f};
		float k_fast{0.f};
		float tau_fast{0.f};
		float k_slow{0.f};
		float tau_slow{0.f};
	};

	struct MotorPredictionSample {
		uint64_t timestamp_us{0};
		float omega{0.f};
	};

	static constexpr int kMotorPredictionHistoryLength = 16;

	struct MotorActuatorState {
		float fast{0.f};
		float slow{0.f};
		float last_applied_cmd{0.f};
		uint64_t last_measurement_timestamp_us{0};
		bool initialized{false};
		bool feedback_initialized{false};
		uint8_t history_head{0};
		MotorPredictionSample history[kMotorPredictionHistoryLength]{};
	};

	void controllerStep(float tk, float dt,
			    const PlantState &xp,
			    const ControllerCommand &cmd,
			    ControllerState &xc,
			    ControllerOutput &out);
	void adaptiveRobustControllerStep(float tk, float dt,
					  const PlantState &xp,
					  const ControllerCommand &cmd,
					  ControllerState &xc,
					  ControllerOutput &out);
	void resetControllerState();

	void publishStoppedMotors(uint64_t now_us);
	void resetMotorActuatorState(MotorActuatorState &state);
	void updateMotorActuatorState(MotorActuatorState &state,
				      const MotorActuatorModel &model,
				      float dt, uint64_t now_us,
				      float measured_omega,
				      uint64_t measurement_timestamp_us,
				      bool measurement_valid);
	float motorOmegaEstimate(const MotorActuatorState &state,
				 const MotorActuatorModel &model) const;
	float applyRateNotch(float input, BiquadState &state) const;

	// ---------- uORB ----------
	uORB::Subscription _birotor_state_sub{ORB_ID(birotor_estimator_state)};
	uORB::Subscription _manual_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _esc_status_sub{ORB_ID(esc_status)};
	uORB::Subscription _rpm_sub{ORB_ID(rpm)};
	uORB::Subscription _armed_sub{ORB_ID(actuator_armed)};

	uORB::Publication<actuator_motors_s> _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<my_controller_status_s> _my_controller_status_pub{ORB_ID(my_controller_status)};
	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ORB_ID(vehicle_command)};

	bool _attitude_disarm_sent{false};

	// ---------- cache ----------
	birotor_estimator_state_s _birotor_state{};
	manual_control_setpoint_s _manual{};
	actuator_armed_s _armed{};

	rpm_s _rpm{};

	float _motor1_rpm_meas{NAN};
	float _motor2_rpm_meas{NAN};
	uint64_t _motor1_rpm_timestamp_us{0};
	uint64_t _motor2_rpm_timestamp_us{0};

	float _last_omega1_cmd{0.f};
	float _last_omega2_cmd{0.f};

	uint64_t _last_ctrl_time_us{0};
	uint64_t _last_invalid_warn_us{0};
	uint64_t _control_start_time_us{0};

	ControllerState _xc{};
	MotorActuatorState _motor1_actuator_state{};
	MotorActuatorState _motor2_actuator_state{};

	matrix::Vector3f _zd_prev_E{0.f, 0.f, 1.f};
	matrix::Vector3f _zd_dot_prev_E{0.f, 0.f, 0.f};
	matrix::Vector3f _zd_ddot_prev_E{0.f, 0.f, 0.f};
	matrix::Vector3f _position_hold_E{0.f, 0.f, 0.f};
	matrix::Vector3f _position_accel_filtered_E{0.f, 0.f, 0.f};
	bool _position_hold_initialized{false};

	// ---------- parameters ----------
	// float _m{1.42668381f};
	float _m{0.82216768f};
	float _g{9.81f};
	float _l{0.14f};
	// The physical differential torque is geometric: tau_y=l*(T1-T2).
	// log_6 proved that treating motor lag as a static 0.30 effectiveness
	// created an unmodelled 3.33x plant gain, so the static factor is unity.
	float _differential_torque_effectiveness{1.0f};

	// float _Jx{0.00212844f};
	// float _Jy{0.01906274f};
	// float _Jz{0.01775539f};
	float _Jx{0.00318094204851f};
	float _Jy{0.007324239786423f};
	float _Jz{0.01008871013f};
	float _Jr{1.2e-4f};

	float _b{2.21e-5f};

	// Existing position/manual and hardware-interface settings are retained.
	// Retained for later position-loop restoration; inactive in attitude-only mode.
	float _k_position_xy_p{0.80f};                    // 1/s^2
	float _k_position_xy_d{1.60f};                    // 1/s
	float _max_position_accel_xy{1.50f};              // m/s^2
	float _position_accel_lpf_hz{3.0f};               // Hz
	float _k_reduced_attitude{1.200f};                // 1/s, reduced after log_10 precession
	float _k_angular_rate{0.200f};                    // N*m/(rad/s), log_7 anti-damping correction
	float _max_transverse_rate{0.40f};                // rad/s
	float _phase_projection_gain{2.0f};               // recovers rotating-axis average

	static constexpr int kPhaseSchedulePoints = 5;
	static constexpr int kLegacyDiagnosticCount = 7;
	float _phase_spin_grid[kPhaseSchedulePoints]{7.f, 9.f, 11.f, 13.f, 15.f};
	float _phase_angle_grid[kPhaseSchedulePoints]{
		0.3450516f, 0.4017748f, 0.2539454f, 0.2035054f, 0.1823869f
	}; // Magnitudes: 19.77, 23.02, 14.55, 11.66, 10.45 deg

	float _phase_sync_max_torque{0.070f};             // N*m
	float _attitude_control_start_spin{6.0f};         // rad/s
	float _attitude_control_full_spin{7.5f};          // rad/s

	// First-test limit: attitude demand may use at most 35% of collective.
	float _max_differential_collective_fraction{0.35f};

	/*
	 * The three release segments in log_5_2026-7-26-14-40-08 give an effective
	 * gravity scale of 0.43--0.54 relative to the previous 32 mm model. Use
	 * 14 mm for the closed-loop design. FRD +z points down, so a pivot below
	 * the CG gives a negative z component.
	 *
	 * This is a test-rig disturbance model, not a vehicle parameter. It is
	 * diagnostic only and is never added to the actuator command.
	 */
	matrix::Vector3f _gimbal_pivot_to_cg_B{0.f, 0.f, -0.014f};
	float _gimbal_gravity_comp_max_torque{0.12f};  // N*m, transverse norm

	// MATLAB nominal yaw model. Rotor acceleration reaction and all Ptrue
	// quantities are intentionally absent from the embedded controller.
	float _kq{5.2e-7f};
	float _yaw_drag_d1{1.684586747e-2f};
	float _yaw_drag_d2{2.365895109e-4f};

	// Direction backstepping and transverse-rate error gains.
	float _k_c1{3.50f};
	float _k_c2{3.50f};
	float _k_p{3.00f};
	float _k_q{3.00f};

	// Adaptive robust backstepping (Pctrl in the MATLAB source).
	bool _enable_adaptive_robust{true};
	float _adapt_reg_scale[2]{50.f, 1500.f};
	float _gamma_theta[2]{3.0e-4f, 3.0e-4f};
	float _sigma_theta{0.15f};
	float _theta_bound_factor{1.8f};
	float _gamma_d[2]{8.0e-4f, 8.0e-4f};
	float _sigma_d{0.08f};
	float _d_hat_max[2]{0.050f, 0.060f};
	float _gamma_rho[2]{2.0e-4f, 2.0e-4f};
	float _sigma_rho{0.15f};
	float _rho_min[2]{5.0e-4f, 7.0e-4f};
	float _rho_max[2]{0.020f, 0.025f};
	float _eps_rob[2]{0.60f, 0.60f};
	float _gamma_beta[2]{5.0e-4f, 5.0e-4f};
	float _sigma_beta{0.10f};
	float _beta_min[2]{0.85f, 0.85f};
	float _beta_max[2]{1.20f, 1.20f};
	float _adapt_deadzone[2]{0.08f, 0.08f};
	float _adapt_start_delay{1.0f};
	float _adapt_ramp_tau{2.0f};
	float _tau_xy_cmd_max[2]{0.140f, 0.180f};
	float _pq_d_max[2]{8.0f, 8.0f};
	float _pq_d_dot_max[2]{80.0f, 80.0f};
	float _alpha_max[2]{3.0f, 3.0f};

	// Phase modulation and nominal actuator phase lead.
	float _lambda_alpha{8.0f};
	bool _enable_phase_lead_comp{true};
	float _tau_m_hat{0.03f};
	float _phase_lead_max{0.610865238f}; // 35 deg
	float _phase_gain_max{1.00f};
	float _phase_comp_min_r{1.0f};

	// Collective-thrust loop and numerical guards.
	float _k_up{0.60f};
	float _k_ui{0.15f};
	float _k_aw{0.0f};
	float _u1_min_margin{0.10f};
	float _u1_controller_max_factor{2.2f};
	float _eta_u_max{8.0f};
	float _t_spinup{0.0f};
	float _c3_eps{0.20f};
	float _det_eps{1e-6f};
	float _eps_norm{1e-12f};

	float _b3z_eps{1e-3f};

	float _omega_max{1381.6f};

	// Identified at command ~= -427 rad/s (log_17_UnknownDate.ulg).
	MotorActuatorModel _motor1_actuator_model{
		-427.f, -426.43f, 0.46503675f, 0.0535f, 0.52098648f, 2.24f
	};
	MotorActuatorModel _motor2_actuator_model{
		-427.f, -427.25f, 0.45349622f, 0.0475f, 0.57389031f, 2.265f
	};

	float _motor_observer_correction_gain{0.18f};
	float _motor_observer_innovation_limit{80.f};  // rad/s

	// ---------- manual mapping ----------
	float _max_tilt_angle{0.35f};     // rad, 左摇杆最大倾斜角，约 20 度
	float _u1_min_factor{0.0f};       // 右摇杆最低：0.0 mg
	float _u1_max_factor{2.4f};       // 右摇杆最高：2.4 mg

	float _zd_dot_lpf_hz{8.0f};
	float _zd_ddot_lpf_hz{8.0f};

	// 如果 ESC 没有 RPM 回传，则用上一周期命令估计 omega
	float _min_rpm_for_feedback{300.f};

	bool _use_vertical_comp{false};
};
