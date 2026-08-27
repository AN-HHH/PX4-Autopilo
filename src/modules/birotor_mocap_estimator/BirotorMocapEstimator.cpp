/****************************************************************************
 *
 *   BirotorMocapEstimator.cpp
 *
 *   Mocap + gyro estimator for fast-spinning single-axis birotor.
 *
 *   Inputs:
 *     - sensor_gyro: raw gyro, board/body FRD, rad/s
 *     - vehicle_visual_odometry: mocap pose, assumed already converted to NED/FRD
 *
 *   Output:
 *     - birotor_estimator_state: custom state for your birotor controller
 *
 ****************************************************************************/

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/time.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/Publication.hpp>

#include <uORB/topics/vehicle_odometry.h>
// #include <uORB/topics/vehicle_visual_odometry.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <matrix/math.hpp>

#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/birotor_estimator_state.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_global_position.h>

#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/vehicle_command.h>

#include <uORB/topics/manual_control_setpoint.h>

#include <matrix/matrix/math.hpp>
#include <mathlib/mathlib.h>


#include <cmath>

using matrix::Vector3f;

extern "C" __EXPORT int birotor_mocap_estimator_main(int argc, char *argv[]);

namespace
{

static constexpr float GYRO_DT_MIN_S = 0.0001f;
static constexpr float GYRO_DT_MAX_S = 0.0200f;

static constexpr float MOCAP_DT_MIN_S = 0.0010f;
static constexpr float MOCAP_DT_MAX_S = 0.1000f;

// 这里放宽一点，避免 WiFi / MAVLink / OptiTrack 偶发抖动导致 mocap_valid 瞬间变 false
static constexpr float MOCAP_TIMEOUT_S = 0.200f;
static constexpr float MOCAP_AGE_GATE_S = 0.100f;

// 起飞前 OptiTrack 检查参数
// 每 50 ms 检查一次，连续检查 40 次，约等于 2 秒。
// 如果 2 秒内一直没有有效 mocap，则自动 disarm。
static constexpr uint64_t PREFLIGHT_MOCAP_CHECK_INTERVAL_US = 50000;
static constexpr uint32_t PREFLIGHT_MOCAP_CHECK_MAX_COUNT = 40;

static constexpr float STATIC_BIAS_INIT_TIME_S = 2.0f;

static constexpr float ALPHA_R = 0.08f;
static constexpr float ALPHA_P = 0.30f;
static constexpr float BETA_P  = 0.05f;

static constexpr float KB_X = 0.05f;
static constexpr float KB_Y = 0.05f;
static constexpr float KB_Z = 0.02f;

static constexpr float BIAS_MAX_XY = 0.20f; // rad/s
static constexpr float BIAS_MAX_Z  = 0.30f; // rad/s

// 这个门限现在只用于判断是否需要重置姿态，不再用于把 mocap_valid 置 false
static constexpr float THETA_GATE_RAD = 0.35f; // about 20 deg

static constexpr float POS_JUMP_MARGIN_M = 0.05f;
static constexpr float POS_JUMP_VMAX_MPS = 5.0f;
static constexpr double GLOBAL_REF_LAT_DEG = 47.397742;
static constexpr double GLOBAL_REF_LON_DEG = 8.545594;
static constexpr float GLOBAL_REF_ALT_M = 488.0f;
static constexpr double EARTH_RADIUS_M = 6378137.0;
static constexpr double PI_D = 3.14159265358979323846;
static constexpr float LOCAL_POSITION_STDDEV_M = 0.01f;
static constexpr float LOCAL_VELOCITY_STDDEV_MPS = 0.02f;
static constexpr float HEADING_STDDEV_RAD = 0.02f;
static constexpr uint64_t SIM_ANGULAR_RATE_MAX_AGE_US = 100000;
static constexpr bool USE_SIM_TRUTH = true;
static constexpr uint32_t SIM_ESTIMATOR_INTERVAL_US = 4000;

static inline float constrain_float(float x, float lo, float hi)
{
	return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static inline bool finite3(const float v[3])
{
	return PX4_ISFINITE(v[0]) && PX4_ISFINITE(v[1]) && PX4_ISFINITE(v[2]);
}

static inline bool finite4(const float v[4])
{
	return PX4_ISFINITE(v[0]) && PX4_ISFINITE(v[1]) && PX4_ISFINITE(v[2]) && PX4_ISFINITE(v[3]);
}

static inline float vec_norm(const Vector3f &v)
{
	return sqrtf(v(0) * v(0) + v(1) * v(1) + v(2) * v(2));
}

struct QuatSimple {
	float w{1.0f};
	float x{0.0f};
	float y{0.0f};
	float z{0.0f};
};

static inline float q_dot(const QuatSimple &a, const QuatSimple &b)
{
	return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline QuatSimple q_neg(const QuatSimple &q)
{
	return QuatSimple{-q.w, -q.x, -q.y, -q.z};
}

static inline QuatSimple q_normalize(QuatSimple q)
{
	const float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);

	if (n > 1.0e-8f && PX4_ISFINITE(n)) {
		const float inv = 1.0f / n;
		q.w *= inv;
		q.x *= inv;
		q.y *= inv;
		q.z *= inv;

	} else {
		q = QuatSimple{};
	}

	return q;
}

static inline QuatSimple q_mul(const QuatSimple &a, const QuatSimple &b)
{
	QuatSimple r;
	r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
	r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
	r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
	r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
	return q_normalize(r);
}

static inline QuatSimple q_inv(const QuatSimple &q)
{
	return QuatSimple{q.w, -q.x, -q.y, -q.z};
}

static inline QuatSimple q_exp(const Vector3f &dtheta)
{
	const float angle = vec_norm(dtheta);
	QuatSimple dq;

	if (angle < 1.0e-6f) {
		dq.w = 1.0f;
		dq.x = 0.5f * dtheta(0);
		dq.y = 0.5f * dtheta(1);
		dq.z = 0.5f * dtheta(2);
		return q_normalize(dq);
	}

	const float half = 0.5f * angle;
	const float s = sinf(half) / angle;

	dq.w = cosf(half);
	dq.x = dtheta(0) * s;
	dq.y = dtheta(1) * s;
	dq.z = dtheta(2) * s;

	return q_normalize(dq);
}

static inline Vector3f q_log(QuatSimple q)
{
	q = q_normalize(q);

	// shortest direction
	if (q.w < 0.0f) {
		q = q_neg(q);
	}

	const float vnorm = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z);

	if (vnorm < 1.0e-6f) {
		return Vector3f{2.0f * q.x, 2.0f * q.y, 2.0f * q.z};
	}

	const float angle = 2.0f * atan2f(vnorm, q.w);
	const float scale = angle / vnorm;

	return Vector3f{q.x * scale, q.y * scale, q.z * scale};
}

static inline void q_to_R_rowmajor(const QuatSimple &q_in, float R[9])
{
	const QuatSimple q = q_normalize(q_in);

	const float w = q.w;
	const float x = q.x;
	const float y = q.y;
	const float z = q.z;

	R[0] = 1.0f - 2.0f * (y * y + z * z);
	R[1] = 2.0f * (x * y - w * z);
	R[2] = 2.0f * (x * z + w * y);

	R[3] = 2.0f * (x * y + w * z);
	R[4] = 1.0f - 2.0f * (x * x + z * z);
	R[5] = 2.0f * (y * z - w * x);

	R[6] = 2.0f * (x * z - w * y);
	R[7] = 2.0f * (y * z + w * x);
	R[8] = 1.0f - 2.0f * (x * x + y * y);
}

static inline QuatSimple vo_to_quat(const vehicle_odometry_s &vo)
{
	return q_normalize(QuatSimple{vo.q[0], vo.q[1], vo.q[2], vo.q[3]});
}

static inline float yaw_from_quat(const float q[4])
{
	const QuatSimple qn = q_normalize(QuatSimple{q[0], q[1], q[2], q[3]});
	float R[9] {};
	q_to_R_rowmajor(qn, R);
	return atan2f(R[3], R[0]);
}

} // namespace

class BirotorMocapEstimator :
	public ModuleBase<BirotorMocapEstimator>,
	public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	BirotorMocapEstimator();
	~BirotorMocapEstimator() override;

	static int task_spawn(int argc, char *argv[]);
	static BirotorMocapEstimator *instantiate(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

private:
	void Run() override;

	void processGyro(const sensor_gyro_s &gyro);
	void processMocap(const vehicle_odometry_s &vo);
	void publishState();
	void publishStandardEstimate(const birotor_estimator_state_s &state);

	bool isMocapReadyForTakeoff(uint64_t now) const;//判断当前 OptiTrack 是否有效
	bool manualDisarmSwitchActive() const;
	void sendDisarmCommand(uint64_t now);//发布 disarm 指令
	void sendArmCommand(uint64_t now);//发布 arm 指令
	void updatePreflightMocapCheck();// 负责起飞前检查计数逻辑

	uORB::SubscriptionCallbackWorkItem _gyro_sub{ this, ORB_ID(sensor_gyro) };
	uORB::Subscription _mocap_sub{ ORB_ID(vehicle_visual_odometry) };
	uORB::Subscription _armed_sub{ ORB_ID(actuator_armed) };
	uORB::Subscription _manual_sub{ ORB_ID(manual_control_setpoint) };
	uORB::Subscription _vehicle_visual_odometry_sub{ORB_ID(vehicle_visual_odometry)};
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Publication<birotor_estimator_state_s> _state_pub{ ORB_ID(birotor_estimator_state) };
	uORB::Publication<vehicle_attitude_s> _vehicle_attitude_pub{ ORB_ID(vehicle_attitude) };
	uORB::Publication<vehicle_local_position_s> _vehicle_local_position_pub{ ORB_ID(vehicle_local_position) };
	uORB::Publication<vehicle_global_position_s> _vehicle_global_position_pub{ ORB_ID(vehicle_global_position) };
	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ ORB_ID(vehicle_command) };
	vehicle_odometry_s _sim_odometry{};
	bool _sim_odometry_valid{false};

	QuatSimple _q_hat{};
	QuatSimple _q_mocap_last{};

	Vector3f _pos_hat{};
	Vector3f _vel_hat{};
	Vector3f _omega_hat{};
	Vector3f _gyro_bias{};

	Vector3f _gyro_bias_sum{};
	uint32_t _gyro_bias_count{0};
	uint64_t _bias_init_start_us{0};

	Vector3f _last_mocap_pos{};

	uint64_t _last_gyro_time_us{0};
	uint64_t _last_mocap_time_us{0};
	uint64_t _last_publish_time_us{0};

	float _last_mocap_age_s{999.0f};
	float _last_mocap_dt_s{0.0f};
	float _last_att_res_norm{0.0f};
	float _last_pos_res_norm{0.0f};

	uint32_t _gyro_device_id{0};
	uint8_t _reset_counter{0};

	bool _q_initialized{false};
	bool _bias_initialized{false};
	bool _mocap_valid{false};
	bool _gyro_valid{false};

	bool _preflight_mocap_ready{ false };//标志位

	actuator_armed_s _armed{};
	manual_control_setpoint_s _manual{};
	bool _last_manual_disarm{false};


	bool _last_armed{false};

	// 记住用户曾经触发过 arm
	bool _arm_request_latched{false};

	// OptiTrack 未 ready 时，是否已经发送过 disarm
	bool _preflight_disarm_sent{false};

	// OptiTrack ready 后，是否已经发送过自动 arm
	bool _auto_arm_sent{false};

	// 标记：当前这次 disarm 是本模块自己 sendDisarmCommand() 发出的
	bool _internal_disarm_pending{false};

	uint32_t _preflight_mocap_check_count{ 0 };//已经检查了多少次
	uint64_t _last_preflight_mocap_check_us{ 0 };//上一次检查的时间
	uint64_t _global_ref_timestamp_us{0};
};

BirotorMocapEstimator::BirotorMocapEstimator() :
	ModuleParams(nullptr),
	px4::ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
}

BirotorMocapEstimator::~BirotorMocapEstimator()
{
	_gyro_sub.unregisterCallback();
}

bool BirotorMocapEstimator::init()
{
	if (USE_SIM_TRUTH) {
		// Run at the MATLAB attitude-loop rate. The Gazebo odometry stream is
		// cached and propagated to this time base below.
		ScheduleOnInterval(SIM_ESTIMATOR_INTERVAL_US);
		PX4_INFO("started (250 Hz propagated simulation truth)");
		return true;
	}

	if (!_gyro_sub.registerCallback()) {
		PX4_ERR("sensor_gyro callback registration failed");
		return false;
	}

	PX4_INFO("started");
	return true;
}

void BirotorMocapEstimator::processGyro(const sensor_gyro_s &gyro)
{
	const uint64_t t_sample = gyro.timestamp_sample > 0 ? gyro.timestamp_sample : gyro.timestamp;

	if (t_sample == 0) {
		return;
	}

	const Vector3f omega_raw{gyro.x, gyro.y, gyro.z};

	if (!PX4_ISFINITE(omega_raw(0)) || !PX4_ISFINITE(omega_raw(1)) || !PX4_ISFINITE(omega_raw(2))) {
		_gyro_valid = false;
		return;
	}

	_gyro_device_id = gyro.device_id;
	_gyro_valid = true;

	// Static gyro bias initialization.
	// Requirement: keep vehicle completely still for the first about 2 seconds after module starts.
	if (!_bias_initialized) {
		if (_bias_init_start_us == 0) {
			_bias_init_start_us = t_sample;
			_gyro_bias_sum.zero();
			_gyro_bias_count = 0;
		}

		_gyro_bias_sum += omega_raw;
		_gyro_bias_count++;

		const float init_time_s = (t_sample - _bias_init_start_us) * 1.0e-6f;

		if (init_time_s >= STATIC_BIAS_INIT_TIME_S) {
			if (_gyro_bias_count > 20) {
				_gyro_bias = _gyro_bias_sum / static_cast<float>(_gyro_bias_count);

			} else {
				_gyro_bias.zero();
			}

			_gyro_bias(0) = constrain_float(_gyro_bias(0), -BIAS_MAX_XY, BIAS_MAX_XY);
			_gyro_bias(1) = constrain_float(_gyro_bias(1), -BIAS_MAX_XY, BIAS_MAX_XY);
			_gyro_bias(2) = constrain_float(_gyro_bias(2), -BIAS_MAX_Z,  BIAS_MAX_Z);

			_bias_initialized = true;

			PX4_INFO("gyro bias initialized: %.5f %.5f %.5f",
				 (double)_gyro_bias(0), (double)_gyro_bias(1), (double)_gyro_bias(2));
		}

		_last_gyro_time_us = t_sample;
		_omega_hat.zero();
		return;
	}

	if (_last_gyro_time_us == 0) {
		_last_gyro_time_us = t_sample;
		return;
	}

	float dt = (t_sample - _last_gyro_time_us) * 1.0e-6f;
	_last_gyro_time_us = t_sample;

	if (!(dt > GYRO_DT_MIN_S && dt < GYRO_DT_MAX_S)) {
		return;
	}

	_omega_hat = omega_raw - _gyro_bias;

	if (_q_initialized) {
		const Vector3f dtheta = _omega_hat * dt;
		_q_hat = q_mul(_q_hat, q_exp(dtheta));

		// Constant-velocity propagation between mocap updates.
		_pos_hat += _vel_hat * dt;
	}
}

void BirotorMocapEstimator::processMocap(const vehicle_odometry_s &vo)
{
	const uint64_t now = hrt_absolute_time();

	uint64_t t_sample = vo.timestamp_sample > 0 ? vo.timestamp_sample : vo.timestamp;

	if (t_sample == 0 || t_sample > now) {
		t_sample = now;
	}

	_last_mocap_age_s = (now >= t_sample) ? ((now - t_sample) * 1.0e-6f) : 999.0f;

	// 数据过旧时，才认为 mocap 无效。
	if (_last_mocap_age_s > MOCAP_AGE_GATE_S) {
		_mocap_valid = false;
		return;
	}

	// mocap_valid 只检查 position 和 q 的基础有效性。
	// 不要因为 velocity / angular_velocity / variance / residual 异常就拒绝整帧 mocap。
	if (!finite3(vo.position) || !finite4(vo.q)) {
		_mocap_valid = false;
		return;
	}

	Vector3f pos_m{vo.position[0], vo.position[1], vo.position[2]};
	QuatSimple q_m = vo_to_quat(vo);

	const float qn = sqrtf(q_m.w * q_m.w + q_m.x * q_m.x + q_m.y * q_m.y + q_m.z * q_m.z);

	if (!PX4_ISFINITE(qn) || qn < 0.5f || qn > 1.5f) {
		_mocap_valid = false;
		return;
	}

	// Quaternion sign continuity.
	if (_q_initialized && q_dot(q_m, _q_mocap_last) < 0.0f) {
		q_m = q_neg(q_m);
	}

	if (!_q_initialized) {
		_q_hat = q_m;
		_q_mocap_last = q_m;

		_pos_hat = pos_m;
		_vel_hat.zero();

		_last_mocap_pos = pos_m;
		_last_mocap_time_us = t_sample;
		_last_mocap_dt_s = 0.0f;

		_q_initialized = true;
		_mocap_valid = true;
		_reset_counter++;

		PX4_INFO("initialized from mocap");
		return;
	}

	// 如果是重复帧或时间没有前进，不要把 mocap_valid 置 false。
	// 这类情况只是忽略当前帧，保持上一帧有效状态。
	if (_last_mocap_time_us != 0 && t_sample <= _last_mocap_time_us) {
		_q_mocap_last = q_m;
		_mocap_valid = true;
		return;
	}

	float dt_m = 0.0f;

	if (_last_mocap_time_us != 0) {
		dt_m = (t_sample - _last_mocap_time_us) * 1.0e-6f;
	}

	// dt 异常时，不认为 mocap 数据本身无效，而是重置位置/姿态到 mocap。
	if (!(dt_m > MOCAP_DT_MIN_S && dt_m < MOCAP_DT_MAX_S)) {
		_q_hat = q_m;
		_q_mocap_last = q_m;

		_pos_hat = pos_m;
		_vel_hat.zero();

		_last_mocap_pos = pos_m;
		_last_mocap_time_us = t_sample;
		_last_mocap_dt_s = 0.0f;

		_mocap_valid = true;
		_reset_counter++;

		return;
	}

	_last_mocap_dt_s = dt_m;

	const Vector3f pos_jump = pos_m - _last_mocap_pos;
	const float jump_norm = vec_norm(pos_jump);
	const float jump_gate = POS_JUMP_VMAX_MPS * dt_m + POS_JUMP_MARGIN_M;

	// 位置跳变过大时，认为估计器需要重置，而不是认为 mocap 无效。
	if (jump_norm > jump_gate) {
		_pos_hat = pos_m;
		_vel_hat.zero();

		_q_hat = q_m;
		_q_mocap_last = q_m;

		_last_mocap_pos = pos_m;
		_last_mocap_time_us = t_sample;

		_last_pos_res_norm = jump_norm;
		_last_att_res_norm = 0.0f;

		_mocap_valid = true;
		_reset_counter++;

		return;
	}

	const QuatSimple q_err = q_mul(q_inv(_q_hat), q_m);
	const Vector3f delta_theta = q_log(q_err);
	_last_att_res_norm = vec_norm(delta_theta);

	// 姿态残差过大时，直接重置姿态到 mocap。
	// 这说明 gyro 积分和 mocap 姿态差太大，但不代表 mocap 数据无效。
	if (_last_att_res_norm > THETA_GATE_RAD) {
		_q_hat = q_m;
		_q_mocap_last = q_m;

		const Vector3f ep = pos_m - _pos_hat;
		_last_pos_res_norm = vec_norm(ep);

		_pos_hat = pos_m;

		if (dt_m > 1.0e-4f) {
			_vel_hat = (pos_m - _last_mocap_pos) / dt_m;

		} else {
			_vel_hat.zero();
		}

		_last_mocap_pos = pos_m;
		_last_mocap_time_us = t_sample;

		_mocap_valid = true;
		_reset_counter++;

		return;
	}

	// Attitude correction: q_hat <- q_hat * Exp(alpha_R * delta_theta)
	_q_hat = q_mul(_q_hat, q_exp(delta_theta * ALPHA_R));

	// Gyro bias slow correction.
	if (_bias_initialized) {
		_gyro_bias(0) -= KB_X * delta_theta(0) * dt_m;
		_gyro_bias(1) -= KB_Y * delta_theta(1) * dt_m;
		_gyro_bias(2) -= KB_Z * delta_theta(2) * dt_m;

		_gyro_bias(0) = constrain_float(_gyro_bias(0), -BIAS_MAX_XY, BIAS_MAX_XY);
		_gyro_bias(1) = constrain_float(_gyro_bias(1), -BIAS_MAX_XY, BIAS_MAX_XY);
		_gyro_bias(2) = constrain_float(_gyro_bias(2), -BIAS_MAX_Z,  BIAS_MAX_Z);
	}

	// Position-velocity observer.
	const Vector3f ep = pos_m - _pos_hat;
	_last_pos_res_norm = vec_norm(ep);

	_pos_hat += ep * ALPHA_P;
	_vel_hat += ep * (BETA_P / dt_m);

	_q_mocap_last = q_m;
	_last_mocap_time_us = t_sample;
	_last_mocap_pos = pos_m;

	_mocap_valid = true;
}

bool BirotorMocapEstimator::isMocapReadyForTakeoff(uint64_t now) const
{
	if (_last_mocap_time_us == 0) {
		return false;
	}

	if (now < _last_mocap_time_us) {
		return false;
	}

	const float mocap_age_s = (now - _last_mocap_time_us) * 1.0e-6f;

	const bool mocap_fresh = mocap_age_s < MOCAP_TIMEOUT_S;

	return _q_initialized &&
		_mocap_valid &&
		mocap_fresh;
}
bool BirotorMocapEstimator::manualDisarmSwitchActive() const
{
	if (!_manual.valid) {
		return false;
	}

	// 假设遥控器 disarm 位置对应 aux1 < -0.5
	// 如果你的开关不是 aux1，要改成 aux2 / aux3 / aux4 等对应通道
	return PX4_ISFINITE(_manual.yaw) && (_manual.yaw < -0.9f);
}

void BirotorMocapEstimator::sendDisarmCommand(uint64_t now)
{
	vehicle_command_s vcmd{};
	vcmd.timestamp = now;

	vcmd.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
	vcmd.param1 = 0.0f;
	vcmd.param2 = 0.0f;

	vcmd.target_system = 1;
	vcmd.target_component = 1;
	vcmd.source_system = 1;
	vcmd.source_component = 1;
	vcmd.from_external = false;

	_vehicle_command_pub.publish(vcmd);
}

void BirotorMocapEstimator::sendArmCommand(uint64_t now)
{
	vehicle_command_s vcmd{};
	vcmd.timestamp = now;

	// MAV_CMD_COMPONENT_ARM_DISARM
	// param1 = 1 表示 arm
	vcmd.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
	vcmd.param1 = 1.0f;
	vcmd.param2 = 0.0f;

	vcmd.target_system = 1;
	vcmd.target_component = 1;
	vcmd.source_system = 1;
	vcmd.source_component = 1;
	vcmd.from_external = false;

	_vehicle_command_pub.publish(vcmd);
}

void BirotorMocapEstimator::updatePreflightMocapCheck()
{
	const uint64_t now = hrt_absolute_time();

	if (_armed_sub.updated()) {
		_armed_sub.copy(&_armed);
	}
	if (_manual_sub.updated()) {
	_manual_sub.copy(&_manual);
	}

	const bool armed_now = _armed.armed;
	const bool mocap_ready_now = isMocapReadyForTakeoff(now);

	const bool manual_disarm_now = manualDisarmSwitchActive();

	// 检测遥控器手动 disarm：
	// 只要遥控器处于 disarm 位置，就认为用户取消本轮 ARM 请求
	if (manual_disarm_now) {
		_arm_request_latched = false;
		_preflight_mocap_ready = false;
		_preflight_disarm_sent = false;
		_auto_arm_sent = false;
		_last_preflight_mocap_check_us = 0;

		if (!_last_manual_disarm) {
			PX4_INFO("manual disarm detected, reset arm request latch");
		}

		_last_manual_disarm = true;
		_last_armed = armed_now;
		return;
	}

	_last_manual_disarm = false;

	// 检测到从 disarmed -> armed，说明用户触发过 arm
	if (armed_now && !_last_armed) {
		_arm_request_latched = true;
		_preflight_disarm_sent = false;

		PX4_INFO("arm request latched, checking OptiTrack");
	}

	_last_armed = armed_now;

	// 情况 1：已经 armed，并且 OptiTrack 有效
	// 这是安全状态，允许控制器使用估计器状态
	if (armed_now && mocap_ready_now) {
		_preflight_mocap_ready = true;
		_arm_request_latched = false;
		_preflight_disarm_sent = false;
		return;
	}

	// 情况 2：已经 armed，但是 OptiTrack 无效
	// 这是危险状态，立刻 disarm，但保留 arm 请求锁存
	if (armed_now && !mocap_ready_now) {
		_preflight_mocap_ready = false;

		if (!_preflight_disarm_sent) {
			sendDisarmCommand(now);
			_preflight_disarm_sent = true;
			_internal_disarm_pending = true;   // 关键：标记这是程序自己发出的 disarm

			// PX4_WARN("armed but OptiTrack invalid: disarm and wait");
		}

		return;
	}

	// 情况 3：当前没有 armed，但之前用户请求过 arm
	// 等待 OptiTrack 有效；有效后只发送一次 arm，后续不再重复发送
	if (!armed_now && _arm_request_latched) {
		_preflight_mocap_ready = false;

		if (mocap_ready_now) {
			if (!_auto_arm_sent) {
				sendArmCommand(now);
				_auto_arm_sent = true;
				_last_preflight_mocap_check_us = now;

				// PX4_INFO("OptiTrack ready after arm request, auto arm command sent once");
			}

			return;
		}

		if ((now - _last_preflight_mocap_check_us) > 1000000) {
			// PX4_WARN("waiting OptiTrack after arm request: mocap_valid=%d age=%.3f",
			// 	(int)_mocap_valid,
			// 	(double)_last_mocap_age_s);

			_last_preflight_mocap_check_us = now;
		}

		return;
	}
	// 情况 4：没有 armed，也没有 arm 请求
	// 普通待机状态，不允许控制器放行
	_preflight_mocap_ready = false;
	_preflight_disarm_sent = false;
}


void BirotorMocapEstimator::publishState()
{
	const uint64_t now = hrt_absolute_time();

	// if (now - _last_publish_time_us < 2500) {
	// 	// publish <= 400 Hz
	// 	return;
	// }

	_last_publish_time_us = now;

	float mocap_age_s = 999.0f;

	if (_last_mocap_time_us > 0 && now >= _last_mocap_time_us) {
		mocap_age_s = (now - _last_mocap_time_us) * 1.0e-6f;
	}

	_last_mocap_age_s = mocap_age_s;

	const bool mocap_fresh =
		(_last_mocap_time_us > 0) &&
		(mocap_age_s < MOCAP_TIMEOUT_S);

	const bool mocap_valid = _mocap_valid && mocap_fresh;

	const bool estimator_core_valid =
		_q_initialized &&
		_bias_initialized &&
		_gyro_valid &&
		mocap_valid;

	const bool valid =
		estimator_core_valid &&
		_preflight_mocap_ready;

	birotor_estimator_state_s out{};
	out.timestamp = now;

	// 这里建议 timestamp_sample 表示当前状态主要对应的 mocap 采样时间。
	// 如果还没有 mocap，则退回 gyro 时间或 now。
	if (_last_mocap_time_us > 0) {
		out.timestamp_sample = _last_mocap_time_us;

	} else if (_last_gyro_time_us > 0) {
		out.timestamp_sample = _last_gyro_time_us;

	} else {
		out.timestamp_sample = now;
	}

	out.valid = valid;
	out.mocap_valid = mocap_valid;
	out.gyro_valid = _gyro_valid;
	out.bias_valid = _bias_initialized;

	out.reset_counter = _reset_counter;

	out.position[0] = _pos_hat(0);
	out.position[1] = _pos_hat(1);
	out.position[2] = _pos_hat(2);

	out.velocity[0] = _vel_hat(0);
	out.velocity[1] = _vel_hat(1);
	out.velocity[2] = _vel_hat(2);

	const QuatSimple qn = q_normalize(_q_hat);
	out.q[0] = qn.w;
	out.q[1] = qn.x;
	out.q[2] = qn.y;
	out.q[3] = qn.z;

	q_to_R_rowmajor(qn, out.rotation_matrix);

	out.angular_velocity[0] = _omega_hat(0);
	out.angular_velocity[1] = _omega_hat(1);
	out.angular_velocity[2] = _omega_hat(2);

	out.gyro_bias[0] = _gyro_bias(0);
	out.gyro_bias[1] = _gyro_bias(1);
	out.gyro_bias[2] = _gyro_bias(2);

	out.mocap_age_s = _last_mocap_age_s;
	out.mocap_dt_s = _last_mocap_dt_s;
	out.attitude_residual_norm = _last_att_res_norm;
	out.position_residual_norm = _last_pos_res_norm;

	out.gyro_device_id = _gyro_device_id;

	_state_pub.publish(out);
	publishStandardEstimate(out);
}

void BirotorMocapEstimator::publishStandardEstimate(const birotor_estimator_state_s &state)
{
	const bool position_valid = state.mocap_valid && finite3(state.position);
	const bool velocity_valid = state.mocap_valid && finite3(state.velocity);
	const bool attitude_valid = state.mocap_valid && finite4(state.q);
	const uint64_t timestamp_sample = state.timestamp_sample > 0 ? state.timestamp_sample : state.timestamp;

	if (_global_ref_timestamp_us == 0) {
		_global_ref_timestamp_us = timestamp_sample;
	}

	if (attitude_valid) {
		vehicle_attitude_s attitude{};
		attitude.timestamp = state.timestamp;
		attitude.timestamp_sample = timestamp_sample;
		attitude.q[0] = state.q[0];
		attitude.q[1] = state.q[1];
		attitude.q[2] = state.q[2];
		attitude.q[3] = state.q[3];
		attitude.delta_q_reset[0] = 0.0f;
		attitude.delta_q_reset[1] = 0.0f;
		attitude.delta_q_reset[2] = 0.0f;
		attitude.delta_q_reset[3] = 0.0f;
		attitude.quat_reset_counter = state.reset_counter;
		_vehicle_attitude_pub.publish(attitude);
	}

	vehicle_local_position_s lpos{};
	lpos.timestamp = state.timestamp;
	lpos.timestamp_sample = timestamp_sample;
	lpos.xy_valid = position_valid;
	lpos.z_valid = position_valid;
	lpos.v_xy_valid = velocity_valid;
	lpos.v_z_valid = velocity_valid;
	lpos.x = state.position[0];
	lpos.y = state.position[1];
	lpos.z = state.position[2];
	lpos.delta_xy[0] = 0.0f;
	lpos.delta_xy[1] = 0.0f;
	lpos.xy_reset_counter = state.reset_counter;
	lpos.delta_z = 0.0f;
	lpos.z_reset_counter = state.reset_counter;
	lpos.vx = state.velocity[0];
	lpos.vy = state.velocity[1];
	lpos.vz = state.velocity[2];
	lpos.z_deriv = state.velocity[2];
	lpos.delta_vxy[0] = 0.0f;
	lpos.delta_vxy[1] = 0.0f;
	lpos.vxy_reset_counter = state.reset_counter;
	lpos.delta_vz = 0.0f;
	lpos.vz_reset_counter = state.reset_counter;
	lpos.ax = 0.0f;
	lpos.ay = 0.0f;
	lpos.az = 0.0f;
	lpos.heading = attitude_valid ? yaw_from_quat(state.q) : NAN;
	lpos.heading_var = HEADING_STDDEV_RAD * HEADING_STDDEV_RAD;
	lpos.unaided_heading = lpos.heading;
	lpos.delta_heading = 0.0f;
	lpos.heading_reset_counter = state.reset_counter;
	lpos.heading_good_for_control = attitude_valid;
	lpos.tilt_var = HEADING_STDDEV_RAD * HEADING_STDDEV_RAD;
	lpos.xy_global = position_valid;
	lpos.z_global = position_valid;
	lpos.ref_timestamp = _global_ref_timestamp_us;
	lpos.ref_lat = GLOBAL_REF_LAT_DEG;
	lpos.ref_lon = GLOBAL_REF_LON_DEG;
	lpos.ref_alt = GLOBAL_REF_ALT_M;
	lpos.dist_bottom_valid = false;
	lpos.dist_bottom = NAN;
	lpos.dist_bottom_var = NAN;
	lpos.delta_dist_bottom = 0.0f;
	lpos.dist_bottom_reset_counter = 0;
	lpos.dist_bottom_sensor_bitfield = vehicle_local_position_s::DIST_BOTTOM_SENSOR_NONE;
	lpos.eph = position_valid ? LOCAL_POSITION_STDDEV_M : INFINITY;
	lpos.epv = position_valid ? LOCAL_POSITION_STDDEV_M : INFINITY;
	lpos.evh = velocity_valid ? LOCAL_VELOCITY_STDDEV_MPS : INFINITY;
	lpos.evv = velocity_valid ? LOCAL_VELOCITY_STDDEV_MPS : INFINITY;
	lpos.dead_reckoning = false;
	lpos.vxy_max = INFINITY;
	lpos.vz_max = INFINITY;
	lpos.hagl_min = INFINITY;
	lpos.hagl_max_z = INFINITY;
	lpos.hagl_max_xy = INFINITY;
	_vehicle_local_position_pub.publish(lpos);

	vehicle_global_position_s gpos{};
	gpos.timestamp = state.timestamp;
	gpos.timestamp_sample = timestamp_sample;

	if (position_valid) {
		const double ref_lat_rad = GLOBAL_REF_LAT_DEG * PI_D / 180.0;
		const double d_lat_rad = static_cast<double>(state.position[0]) / EARTH_RADIUS_M;
		const double cos_lat = cos(ref_lat_rad);
		const double d_lon_rad = (fabs(cos_lat) > 1.0e-6)
					 ? static_cast<double>(state.position[1]) / (EARTH_RADIUS_M * cos_lat)
					 : 0.0;

		gpos.lat = GLOBAL_REF_LAT_DEG + d_lat_rad * 180.0 / PI_D;
		gpos.lon = GLOBAL_REF_LON_DEG + d_lon_rad * 180.0 / PI_D;
		gpos.alt = GLOBAL_REF_ALT_M - state.position[2];
		gpos.alt_ellipsoid = gpos.alt;
		gpos.lat_lon_valid = true;
		gpos.alt_valid = true;
		gpos.eph = LOCAL_POSITION_STDDEV_M;
		gpos.epv = LOCAL_POSITION_STDDEV_M;

	} else {
		gpos.lat = NAN;
		gpos.lon = NAN;
		gpos.alt = NAN;
		gpos.alt_ellipsoid = NAN;
		gpos.lat_lon_valid = false;
		gpos.alt_valid = false;
		gpos.eph = INFINITY;
		gpos.epv = INFINITY;
	}

	gpos.delta_alt = 0.0f;
	gpos.delta_terrain = 0.0f;
	gpos.lat_lon_reset_counter = state.reset_counter;
	gpos.alt_reset_counter = state.reset_counter;
	gpos.terrain_reset_counter = 0;
	gpos.terrain_alt = NAN;
	gpos.terrain_alt_valid = false;
	gpos.dead_reckoning = false;
	_vehicle_global_position_pub.publish(gpos);
}

void BirotorMocapEstimator::Run()
{
	if (USE_SIM_TRUTH) {
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	const bool odometry_updated = _vehicle_visual_odometry_sub.update(&_sim_odometry);

	if (odometry_updated) {
		_sim_odometry_valid = true;
	}

	if (!_sim_odometry_valid) {
		return;
	}

	const vehicle_odometry_s &odom = _sim_odometry;

	birotor_estimator_state_s out{};

	const hrt_abstime now = hrt_absolute_time();

	const uint64_t t_sample = odom.timestamp_sample > 0 ? odom.timestamp_sample : odom.timestamp;
	const matrix::Vector3f position_ned{odom.position[0], odom.position[1], odom.position[2]};

	const bool pose_valid =
		(t_sample > 0) &&
		(odom.pose_frame == vehicle_odometry_s::POSE_FRAME_NED) &&
		finite3(odom.position) &&
		finite4(odom.q);

	if (!pose_valid) {
		return;
	}

	matrix::Quatf q_nb(odom.q);
	q_nb.normalize();

	out.timestamp = now;
	// This state is propagated to the 250 Hz controller time base below.
	out.timestamp_sample = now;
	out.valid = true;
	out.mocap_valid = true;
	out.gyro_valid = true;
	out.bias_valid = true;
	out.reset_counter = odom.reset_counter;

	out.position[0] = position_ned(0);
	out.position[1] = position_ned(1);
	out.position[2] = position_ned(2);

	float dt_s = 0.0f;

	if (_last_mocap_time_us != 0 && t_sample > _last_mocap_time_us) {
		dt_s = (t_sample - _last_mocap_time_us) * 1.0e-6f;

		if (dt_s > MOCAP_DT_MIN_S && dt_s < MOCAP_DT_MAX_S) {
			_vel_hat = (position_ned - _last_mocap_pos) / dt_s;
			_last_mocap_dt_s = dt_s;
		}

	} else if (_last_mocap_time_us == 0) {
		_vel_hat.zero();
		_last_mocap_dt_s = 0.0f;
	}

	_last_mocap_pos = position_ned;
	_last_mocap_time_us = t_sample;

	out.velocity[0] = _vel_hat(0);
	out.velocity[1] = _vel_hat(1);
	out.velocity[2] = _vel_hat(2);

	out.q[0] = q_nb(0);
	out.q[1] = q_nb(1);
	out.q[2] = q_nb(2);
	out.q[3] = q_nb(3);

	matrix::Dcmf R(q_nb);

	out.rotation_matrix[0] = R(0, 0);
	out.rotation_matrix[1] = R(0, 1);
	out.rotation_matrix[2] = R(0, 2);

	out.rotation_matrix[3] = R(1, 0);
	out.rotation_matrix[4] = R(1, 1);
	out.rotation_matrix[5] = R(1, 2);

	out.rotation_matrix[6] = R(2, 0);
	out.rotation_matrix[7] = R(2, 1);
	out.rotation_matrix[8] = R(2, 2);

	vehicle_angular_velocity_s angular_velocity{};
	const bool angular_rate_fresh =
		_vehicle_angular_velocity_sub.copy(&angular_velocity) &&
		(angular_velocity.timestamp_sample > 0) &&
		(now >= angular_velocity.timestamp_sample) &&
		((now - angular_velocity.timestamp_sample) < SIM_ANGULAR_RATE_MAX_AGE_US) &&
		finite3(angular_velocity.xyz);

	if (!angular_rate_fresh) {
		return;
	}

	// Gazebo truth pose can arrive slower than the 4 ms attitude loop. Use the
	// latest FRD body rate to remove that sample-and-hold spin-phase delay.
	const float propagation_dt = math::constrain((now - t_sample) * 1.0e-6f, 0.0f, 0.02f);
	const matrix::Vector3f body_rate(
		angular_velocity.xyz[0], angular_velocity.xyz[1], angular_velocity.xyz[2]);
	q_nb = q_nb * matrix::Quatf(matrix::AxisAnglef(body_rate * propagation_dt));
	q_nb.normalize();
	const matrix::Vector3f position_propagated = position_ned + _vel_hat * propagation_dt;
	out.position[0] = position_propagated(0);
	out.position[1] = position_propagated(1);
	out.position[2] = position_propagated(2);
	out.q[0] = q_nb(0);
	out.q[1] = q_nb(1);
	out.q[2] = q_nb(2);
	out.q[3] = q_nb(3);
	R = matrix::Dcmf(q_nb);

	for (int row = 0; row < 3; ++row) {
		for (int column = 0; column < 3; ++column) {
			out.rotation_matrix[3 * row + column] = R(row, column);
		}
	}

	out.angular_velocity[0] = angular_velocity.xyz[0];
	out.angular_velocity[1] = angular_velocity.xyz[1];
	out.angular_velocity[2] = angular_velocity.xyz[2];

	out.gyro_bias[0] = 0.0f;
	out.gyro_bias[1] = 0.0f;
	out.gyro_bias[2] = 0.0f;

	out.mocap_age_s = propagation_dt;
	out.mocap_dt_s = _last_mocap_dt_s;
	out.attitude_residual_norm = 0.0f;
	out.position_residual_norm = 0.0f;

	_state_pub.publish(out);
	publishStandardEstimate(out);

	return;
	}
	if (should_exit()) {
		_gyro_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	sensor_gyro_s gyro{};

	while (_gyro_sub.update(&gyro)) {
		processGyro(gyro);
	}

	vehicle_odometry_s vo{};

	while (_mocap_sub.update(&vo)) {
		processMocap(vo);
	}

	updatePreflightMocapCheck();

	publishState();
}

int BirotorMocapEstimator::print_status()
{
	PX4_INFO("q_init: %d bias_init: %d mocap_valid: %d gyro_valid: %d",
		 (int)_q_initialized, (int)_bias_initialized, (int)_mocap_valid, (int)_gyro_valid);

	PX4_INFO("pos: %.3f %.3f %.3f vel: %.3f %.3f %.3f",
		 (double)_pos_hat(0), (double)_pos_hat(1), (double)_pos_hat(2),
		 (double)_vel_hat(0), (double)_vel_hat(1), (double)_vel_hat(2));

	PX4_INFO("omega: %.3f %.3f %.3f bias: %.5f %.5f %.5f",
		 (double)_omega_hat(0), (double)_omega_hat(1), (double)_omega_hat(2),
		 (double)_gyro_bias(0), (double)_gyro_bias(1), (double)_gyro_bias(2));

	PX4_INFO("mocap age %.4f s dt %.4f s att_res %.4f pos_res %.4f reset=%u",
		 (double)_last_mocap_age_s, (double)_last_mocap_dt_s,
		 (double)_last_att_res_norm, (double)_last_pos_res_norm,
		 (unsigned)_reset_counter);

	return 0;
}

int BirotorMocapEstimator::task_spawn(int argc, char *argv[])
{
	BirotorMocapEstimator *instance = new BirotorMocapEstimator();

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

BirotorMocapEstimator *BirotorMocapEstimator::instantiate(int argc, char *argv[])
{
	return new BirotorMocapEstimator();
}

int BirotorMocapEstimator::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int BirotorMocapEstimator::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Mocap + gyro estimator for fast-spinning single-axis birotor.

Publishes:
- birotor_estimator_state

Subscribes:
- sensor_gyro
- vehicle_visual_odometry
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("birotor_mocap_estimator", "estimator");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND("stop");
	PRINT_MODULE_USAGE_COMMAND("status");

	return 0;
}

extern "C" __EXPORT int birotor_mocap_estimator_main(int argc, char *argv[])
{
	return BirotorMocapEstimator::main(argc, argv);
}
