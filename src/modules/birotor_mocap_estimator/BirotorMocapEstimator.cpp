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

#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/birotor_estimator_state.h>

#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/vehicle_command.h>

#include <matrix/matrix/math.hpp>
#include <lib/mathlib/math/filter/LowPassFilter2p.hpp>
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

static constexpr float STATIC_BIAS_INIT_TIME_S = 2.0f;
static constexpr uint32_t STATIC_BIAS_INIT_MIN_SAMPLES = 100;

// Arm 后静止初始化判定。不使用加速度计，而是要求 Mocap 位姿
// 在整个 2 s 窗口内都停留在起始位姿附近。
static constexpr float BIAS_INIT_MAX_POSITION_CHANGE_M = 0.01f;
static constexpr float BIAS_INIT_MAX_ATTITUDE_CHANGE_RAD = 0.03f;
static constexpr float BIAS_INIT_MAX_MOCAP_AGE_S = 0.05f;
static constexpr float BIAS_INIT_MAX_GYRO_STD_XY = 0.04f;
static constexpr float BIAS_INIT_MAX_GYRO_STD_Z = 0.06f;

// Give the 100 Hz controller a separate rate low-pass.  Attitude propagation
// still uses the unfiltered bias-corrected gyro.  log_9 showed that the old
// 10 Hz two-pole filter contributed about 23 ms delay at the 1.5--1.8 Hz spin
// frequency, while raw gyro energy above 20 Hz was small compared with the
// controlled p/q motion.  A 20 Hz cutoff roughly halves that delay.
static constexpr float GYRO_CONTROL_LP_CUTOFF_HZ = 20.0f;

// 256 个 sensor_gyro 消息足以覆盖当前 100 ms Mocap age gate，
// 用于把 Mocap 姿态从它的采样时刻前向积分到最新 gyro 时刻。
static constexpr uint16_t GYRO_HISTORY_LENGTH = 256;

// The original observer gains were tuned at 50 Hz.  Applying those gains once
// per frame at 240 Hz makes the mocap correction about 4.7 times faster and
// injects transport jitter directly into the state.  Express the same tuning
// as continuous correction rates and evaluate it using the actual frame dt.
static constexpr float MOCAP_REFERENCE_DT_S = 0.020f;
static constexpr float MOCAP_FUSION_DT_MAX_S = 0.010f;
static constexpr float ATTITUDE_CORRECTION_RATE = 4.16908f;  // -ln(1 - 0.08) / 0.02
static constexpr float POSITION_CORRECTION_RATE = 17.83375f; // -ln(1 - 0.30) / 0.02
static constexpr float VELOCITY_BETA_AT_50_HZ = 0.05f;

static constexpr float KB_X = 0.05f;
static constexpr float KB_Y = 0.05f;
static constexpr float KB_Z = 0.02f;

static constexpr float BIAS_MAX_XY = 0.20f; // rad/s
static constexpr float BIAS_MAX_Z  = 0.30f; // rad/s

// 这个门限现在只用于判断是否需要重置姿态，不再用于把 mocap_valid 置 false
static constexpr float THETA_GATE_RAD = 0.35f; // about 20 deg
static constexpr float ATTITUDE_RESET_PERSISTENCE_S = 0.50f;

static constexpr float POS_JUMP_MARGIN_M = 0.05f;
static constexpr float POS_JUMP_VMAX_MPS = 5.0f;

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
	void beginBiasInitialization();
	void resetBiasAccumulator();
	void updateBiasStationarity(const Vector3f &position, const QuatSimple &q, uint64_t timestamp_sample);
	void configureAngularVelocityFilter(float sample_rate_hz, const Vector3f &initial_value);
	void clearGyroHistory();
	void pushGyroHistory(uint64_t timestamp_sample, const Vector3f &omega_raw);
	bool alignMocapAttitudeToGyro(const QuatSimple &q_mocap, uint64_t mocap_timestamp,
				      QuatSimple &q_aligned) const;

	bool isMocapReadyForTakeoff(uint64_t now) const;
	void sendDisarmCommand(uint64_t now);
	void updateArmedState();

	uORB::SubscriptionCallbackWorkItem _gyro_sub{ this, ORB_ID(sensor_gyro) };
	uORB::Subscription _mocap_sub{ ORB_ID(vehicle_visual_odometry) };
	uORB::Subscription _armed_sub{ ORB_ID(actuator_armed) };

	uORB::Publication<birotor_estimator_state_s> _state_pub{ ORB_ID(birotor_estimator_state) };
	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ ORB_ID(vehicle_command) };

	QuatSimple _q_hat{};
	QuatSimple _q_mocap_last{};
	QuatSimple _bias_init_q_reference{};

	Vector3f _pos_hat{};
	Vector3f _vel_hat{};
	Vector3f _omega_hat{};
	Vector3f _omega_unfiltered{};
	Vector3f _gyro_bias{};

	Vector3f _gyro_bias_sum{};
	Vector3f _gyro_bias_sum_sq{};
	uint32_t _gyro_bias_count{0};
	uint64_t _bias_init_start_us{0};
	Vector3f _bias_init_position_reference{};
	uint64_t _bias_init_last_mocap_us{0};
	uint64_t _last_bias_motion_warn_us{0};

	math::LowPassFilter2p<float> _omega_filter[3] {};
	float _gyro_dt_mean_s{0.0f};
	bool _omega_filter_initialized{false};

	struct GyroHistorySample {
		uint64_t timestamp_sample{0};
		Vector3f omega_raw{};
	};

	GyroHistorySample _gyro_history[GYRO_HISTORY_LENGTH] {};
	uint16_t _gyro_history_head{0};
	uint16_t _gyro_history_count{0};

	Vector3f _last_mocap_pos{};

	uint64_t _last_gyro_time_us{0};
	uint64_t _last_mocap_time_us{0};
	uint64_t _last_publish_time_us{0};
	uint64_t _attitude_reject_start_us{0};

	float _last_mocap_age_s{999.0f};
	float _last_mocap_dt_s{0.0f};
	float _last_att_res_norm{0.0f};
	float _last_pos_res_norm{0.0f};

	uint32_t _gyro_device_id{0};
	uint8_t _reset_counter{0};

	bool _q_initialized{false};
	bool _bias_initialized{false};
	bool _bias_initializing{false};
	bool _bias_init_reference_valid{false};
	bool _bias_init_mocap_stationary{false};
	bool _mocap_valid{false};
	bool _gyro_valid{false};

	bool _preflight_mocap_ready{false};

	actuator_armed_s _armed{};
	bool _last_armed{false};
	bool _preflight_disarm_sent{false};
	bool _was_fully_ready_while_armed{false};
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
	if (!_gyro_sub.registerCallback()) {
		PX4_ERR("sensor_gyro callback registration failed");
		return false;
	}

	PX4_INFO("started");
	return true;
}

void BirotorMocapEstimator::resetBiasAccumulator()
{
	_bias_init_start_us = 0;
	_gyro_bias_sum.zero();
	_gyro_bias_sum_sq.zero();
	_gyro_bias_count = 0;
}

void BirotorMocapEstimator::clearGyroHistory()
{
	_gyro_history_head = 0;
	_gyro_history_count = 0;
}

void BirotorMocapEstimator::beginBiasInitialization()
{
	_bias_initialized = false;
	_bias_initializing = true;
	_bias_init_reference_valid = false;
	_bias_init_mocap_stationary = false;
	_bias_init_last_mocap_us = 0;
	_gyro_bias.zero();
	_omega_hat.zero();
	_omega_unfiltered.zero();
	_last_gyro_time_us = 0;
	_gyro_dt_mean_s = 0.0f;
	_omega_filter_initialized = false;

	for (auto &filter : _omega_filter) {
		filter.disable();
	}

	resetBiasAccumulator();
	clearGyroHistory();
	PX4_INFO("armed: hold still for 2 s gyro bias initialization");
}

void BirotorMocapEstimator::updateBiasStationarity(const Vector3f &position, const QuatSimple &q,
		uint64_t timestamp_sample)
{
	if (!_bias_initializing) {
		return;
	}

	if (!_bias_init_reference_valid) {
		_bias_init_position_reference = position;
		_bias_init_q_reference = q;
		_bias_init_reference_valid = true;
		_bias_init_mocap_stationary = true;
		_bias_init_last_mocap_us = timestamp_sample;
		resetBiasAccumulator();
		return;
	}

	const float position_change = vec_norm(position - _bias_init_position_reference);
	const float attitude_change = vec_norm(q_log(q_mul(q_inv(_bias_init_q_reference), q)));

	if (position_change > BIAS_INIT_MAX_POSITION_CHANGE_M
	    || attitude_change > BIAS_INIT_MAX_ATTITUDE_CHANGE_RAD) {
		// 从当前位姿重新开始计时，必须再连续静止 2 s。
		_bias_init_position_reference = position;
		_bias_init_q_reference = q;
		_bias_init_mocap_stationary = false;
		resetBiasAccumulator();

		const uint64_t now = hrt_absolute_time();

		if (now - _last_bias_motion_warn_us > 1000000) {
			PX4_WARN("gyro bias init restarted: motion dp=%.3f m dtheta=%.3f rad",
				 (double)position_change, (double)attitude_change);
			_last_bias_motion_warn_us = now;
		}

	} else {
		_bias_init_mocap_stationary = true;
	}

	_bias_init_last_mocap_us = timestamp_sample;
}

void BirotorMocapEstimator::configureAngularVelocityFilter(float sample_rate_hz,
		const Vector3f &initial_value)
{
	if (!PX4_ISFINITE(sample_rate_hz) || sample_rate_hz <= 2.0f * GYRO_CONTROL_LP_CUTOFF_HZ) {
		_omega_filter_initialized = false;
		return;
	}

	for (int axis = 0; axis < 3; axis++) {
		_omega_filter[axis].set_cutoff_frequency(sample_rate_hz, GYRO_CONTROL_LP_CUTOFF_HZ);
		_omega_hat(axis) = _omega_filter[axis].reset(initial_value(axis));
	}

	_omega_filter_initialized = true;
	PX4_INFO("controller gyro LPF: %.1f Hz cutoff, %.1f Hz sample rate",
		 (double)GYRO_CONTROL_LP_CUTOFF_HZ, (double)sample_rate_hz);
}

void BirotorMocapEstimator::pushGyroHistory(uint64_t timestamp_sample, const Vector3f &omega_raw)
{
	_gyro_history[_gyro_history_head].timestamp_sample = timestamp_sample;
	_gyro_history[_gyro_history_head].omega_raw = omega_raw;
	_gyro_history_head = (_gyro_history_head + 1) % GYRO_HISTORY_LENGTH;

	if (_gyro_history_count < GYRO_HISTORY_LENGTH) {
		_gyro_history_count++;
	}
}

bool BirotorMocapEstimator::alignMocapAttitudeToGyro(const QuatSimple &q_mocap, uint64_t mocap_timestamp,
		QuatSimple &q_aligned) const
{
	q_aligned = q_mocap;

	if (!_bias_initialized || _last_gyro_time_us == 0 || mocap_timestamp > _last_gyro_time_us) {
		return false;
	}

	if (mocap_timestamp == _last_gyro_time_us) {
		return true;
	}

	if (_gyro_history_count == 0) {
		return false;
	}

	const uint16_t oldest_index =
		(_gyro_history_head + GYRO_HISTORY_LENGTH - _gyro_history_count) % GYRO_HISTORY_LENGTH;
	uint64_t integration_time = mocap_timestamp;
	bool have_sample_at_or_before_mocap = false;
	bool integrated = false;

	for (uint16_t n = 0; n < _gyro_history_count; n++) {
		const uint16_t index = (oldest_index + n) % GYRO_HISTORY_LENGTH;
		const GyroHistorySample &sample = _gyro_history[index];

		if (sample.timestamp_sample <= mocap_timestamp) {
			have_sample_at_or_before_mocap = true;
			continue;
		}

		const float dt = (sample.timestamp_sample - integration_time) * 1.0e-6f;

		// 如果历史缓冲在 Mocap 时刻之后才开始，只允许缺失不超过一个 gyro 周期。
		if ((!have_sample_at_or_before_mocap && !integrated && dt >= GYRO_DT_MAX_S)
		    || !(dt > GYRO_DT_MIN_S && dt < GYRO_DT_MAX_S)) {
			return false;
		}

		const Vector3f omega = sample.omega_raw - _gyro_bias;
		q_aligned = q_mul(q_aligned, q_exp(omega * dt));
		integration_time = sample.timestamp_sample;
		integrated = true;
	}

	return integrated && integration_time == _last_gyro_time_us;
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

	float dt = 0.0f;

	if (_last_gyro_time_us != 0 && t_sample > _last_gyro_time_us) {
		dt = (t_sample - _last_gyro_time_us) * 1.0e-6f;

		if (dt > GYRO_DT_MIN_S && dt < GYRO_DT_MAX_S) {
			_gyro_dt_mean_s = (_gyro_dt_mean_s > 0.0f) ?
					  (0.995f * _gyro_dt_mean_s + 0.005f * dt) : dt;
		}
	}

	// 只在 arm 上升沿后进入初始化，并且要求 Mocap 连续静止 2 s。
	if (!_bias_initialized) {
		_last_gyro_time_us = t_sample;
		_omega_hat.zero();
		_omega_unfiltered.zero();

		if (!_bias_initializing || !_armed.armed || !_bias_init_reference_valid
		    || !_bias_init_mocap_stationary || _bias_init_last_mocap_us == 0
		    || t_sample < _bias_init_last_mocap_us
		    || (t_sample - _bias_init_last_mocap_us) * 1.0e-6f > BIAS_INIT_MAX_MOCAP_AGE_S) {
			resetBiasAccumulator();
			return;
		}

		if (_bias_init_start_us == 0) {
			_bias_init_start_us = t_sample;
		}

		_gyro_bias_sum += omega_raw;
		_gyro_bias_sum_sq(0) += omega_raw(0) * omega_raw(0);
		_gyro_bias_sum_sq(1) += omega_raw(1) * omega_raw(1);
		_gyro_bias_sum_sq(2) += omega_raw(2) * omega_raw(2);
		_gyro_bias_count++;

		const float init_time_s = (t_sample - _bias_init_start_us) * 1.0e-6f;

		if (init_time_s >= STATIC_BIAS_INIT_TIME_S
		    && _gyro_bias_count >= STATIC_BIAS_INIT_MIN_SAMPLES) {
			const float count_inv = 1.0f / static_cast<float>(_gyro_bias_count);
			const Vector3f mean = _gyro_bias_sum * count_inv;
			Vector3f stddev{};

			for (int axis = 0; axis < 3; axis++) {
				const float variance = math::max(_gyro_bias_sum_sq(axis) * count_inv - mean(axis) * mean(axis), 0.0f);
				stddev(axis) = sqrtf(variance);
			}

			if (stddev(0) > BIAS_INIT_MAX_GYRO_STD_XY
			    || stddev(1) > BIAS_INIT_MAX_GYRO_STD_XY
			    || stddev(2) > BIAS_INIT_MAX_GYRO_STD_Z) {
				PX4_WARN("gyro bias init restarted: std %.4f %.4f %.4f rad/s",
					 (double)stddev(0), (double)stddev(1), (double)stddev(2));
				resetBiasAccumulator();
				return;
			}

			_gyro_bias = mean;

			_gyro_bias(0) = constrain_float(_gyro_bias(0), -BIAS_MAX_XY, BIAS_MAX_XY);
			_gyro_bias(1) = constrain_float(_gyro_bias(1), -BIAS_MAX_XY, BIAS_MAX_XY);
			_gyro_bias(2) = constrain_float(_gyro_bias(2), -BIAS_MAX_Z,  BIAS_MAX_Z);

			_bias_initialized = true;
			_bias_initializing = false;
			_omega_unfiltered = omega_raw - _gyro_bias;
			clearGyroHistory();
			pushGyroHistory(t_sample, omega_raw);

			const float sample_rate_hz = (_gyro_dt_mean_s > 0.0f) ? (1.0f / _gyro_dt_mean_s) : 0.0f;
			configureAngularVelocityFilter(sample_rate_hz, _omega_unfiltered);

			PX4_INFO("gyro bias initialized after arm: %.5f %.5f %.5f, std %.4f %.4f %.4f",
				 (double)_gyro_bias(0), (double)_gyro_bias(1), (double)_gyro_bias(2),
				 (double)stddev(0), (double)stddev(1), (double)stddev(2));
		}

		return;
	}

	if (_last_gyro_time_us == 0) {
		_last_gyro_time_us = t_sample;
		clearGyroHistory();
		pushGyroHistory(t_sample, omega_raw);
		return;
	}

	_last_gyro_time_us = t_sample;

	if (!(dt > GYRO_DT_MIN_S && dt < GYRO_DT_MAX_S)) {
		clearGyroHistory();
		pushGyroHistory(t_sample, omega_raw);
		return;
	}

	_omega_unfiltered = omega_raw - _gyro_bias;
	pushGyroHistory(t_sample, omega_raw);

	if (!_omega_filter_initialized) {
		configureAngularVelocityFilter(1.0f / dt, _omega_unfiltered);
	}

	if (_omega_filter_initialized) {
		for (int axis = 0; axis < 3; axis++) {
			_omega_hat(axis) = _omega_filter[axis].apply(_omega_unfiltered(axis));
		}

	} else {
		_omega_hat = _omega_unfiltered;
	}

	if (_q_initialized) {
		const Vector3f dtheta = _omega_unfiltered * dt;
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

	// Reject only the current frame when it is too old.  _mocap_valid describes
	// whether at least one usable frame has been accepted; freshness of that
	// accepted frame is checked separately against MOCAP_TIMEOUT_S.  Clearing it
	// here made one delayed packet stop the motors and trigger an immediate
	// disarm even though the 240 Hz stream recovered on the next packet.
	if (_last_mocap_age_s > MOCAP_AGE_GATE_S) {
		return;
	}

	// mocap_valid 只检查 position 和 q 的基础有效性。
	// 不要因为 velocity / angular_velocity / variance / residual 异常就拒绝整帧 mocap。
	if (!finite3(vo.position) || !finite4(vo.q)) {
		return;
	}

	Vector3f pos_m{vo.position[0], vo.position[1], vo.position[2]};
	QuatSimple q_m = vo_to_quat(vo);

	const float qn = sqrtf(q_m.w * q_m.w + q_m.x * q_m.x + q_m.y * q_m.y + q_m.z * q_m.z);

	if (!PX4_ISFINITE(qn) || qn < 0.5f || qn > 1.5f) {
		return;
	}

	// Quaternion sign continuity.
	if (_q_initialized && q_dot(q_m, _q_mocap_last) < 0.0f) {
		q_m = q_neg(q_m);
	}

	updateBiasStationarity(pos_m, q_m, t_sample);

	if (!_q_initialized) {
		QuatSimple q_m_aligned = q_m;
		alignMocapAttitudeToGyro(q_m, t_sample, q_m_aligned);
		_q_hat = q_m_aligned;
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

	// A long transport gap in log_9 was commonly followed by one stale pose
	// stamped with the current receive time, then a large catch-up jump.  Do
	// not snap the propagated attitude to that first frame.  Re-baseline the
	// mocap stream and let the gyro-propagated state survive the gap.
	if (!(dt_m > MOCAP_DT_MIN_S && dt_m < MOCAP_DT_MAX_S)) {
		_q_mocap_last = q_m;
		_last_mocap_pos = pos_m;
		_last_mocap_time_us = t_sample;
		_last_mocap_dt_s = 0.0f;
		_mocap_valid = true;
		return;
	}

	_last_mocap_dt_s = dt_m;

	const Vector3f pos_jump = pos_m - _last_mocap_pos;
	const float jump_norm = vec_norm(pos_jump);
	const float jump_gate = POS_JUMP_VMAX_MPS * dt_m + POS_JUMP_MARGIN_M;
	const Vector3f mocap_velocity = pos_jump / dt_m;
	const float alignment_dt = (_last_gyro_time_us >= t_sample) ?
				   ((_last_gyro_time_us - t_sample) * 1.0e-6f) : 0.0f;
	const Vector3f pos_m_aligned = pos_m + mocap_velocity * alignment_dt;
	QuatSimple q_m_aligned = q_m;

	if (_bias_initialized && !alignMocapAttitudeToGyro(q_m, t_sample, q_m_aligned)) {
		if (alignment_dt < GYRO_DT_MAX_S) {
			q_m_aligned = q_mul(q_m, q_exp(_omega_unfiltered * alignment_dt));

		} else {
			// No gyro history covers this sample.  Ignore this one attitude
			// measurement and continue propagating the previous valid estimate;
			// do not turn a transient time-alignment miss into a Mocap outage.
			return;
		}
	}

	// 位置跳变过大时，认为估计器需要重置，而不是认为 mocap 无效。
	if (jump_norm > jump_gate) {
		_pos_hat = pos_m_aligned;
		_vel_hat.zero();

		_q_mocap_last = q_m;

		_last_mocap_pos = pos_m;
		_last_mocap_time_us = t_sample;

		_last_pos_res_norm = jump_norm;
		_last_att_res_norm = 0.0f;

		_mocap_valid = true;
		_reset_counter++;

		return;
	}

	const QuatSimple q_err = q_mul(q_inv(_q_hat), q_m_aligned);
	const Vector3f delta_theta = q_log(q_err);
	_last_att_res_norm = vec_norm(delta_theta);

	// Reject an isolated large innovation instead of copying it into the
	// control state.  At 240 Hz log_9 contained 20--64 deg pose catch-up jumps
	// over only 2.5--7 ms, which are physically impossible and caused 91 hard
	// resets.  A genuine gyro/mocap disagreement remains present and is still
	// allowed to reset the observer after 0.5 s.
	if (_last_att_res_norm > THETA_GATE_RAD) {
		if (_attitude_reject_start_us == 0) {
			_attitude_reject_start_us = t_sample;
		}

		const bool persistent_mismatch =
			t_sample > _attitude_reject_start_us
			&& (t_sample - _attitude_reject_start_us) * 1.0e-6f >= ATTITUDE_RESET_PERSISTENCE_S;

		if (!persistent_mismatch) {
			_q_mocap_last = q_m;
			_last_mocap_pos = pos_m;
			_last_mocap_time_us = t_sample;
			_mocap_valid = true;
			return;
		}

		_q_hat = q_m_aligned;
		_q_mocap_last = q_m;

		const Vector3f ep = pos_m_aligned - _pos_hat;
		_last_pos_res_norm = vec_norm(ep);

		_pos_hat = pos_m_aligned;

		if (dt_m > 1.0e-4f) {
			_vel_hat = mocap_velocity;

		} else {
			_vel_hat.zero();
		}

		_last_mocap_pos = pos_m;
		_last_mocap_time_us = t_sample;

		_mocap_valid = true;
		_reset_counter++;
		_attitude_reject_start_us = 0;

		return;
	}

	_attitude_reject_start_us = 0;

	// Keep the former 50 Hz observer bandwidth when mocap runs at 240 Hz.
	// Limit the correction dt so that a delayed frame cannot "catch up" all
	// missed correction in one update.
	const float fusion_dt = math::constrain(dt_m, MOCAP_DT_MIN_S, MOCAP_FUSION_DT_MAX_S);
	const float alpha_r = 1.0f - expf(-ATTITUDE_CORRECTION_RATE * fusion_dt);

	// Attitude correction: q_hat <- q_hat * Exp(alpha_r * delta_theta)
	_q_hat = q_mul(_q_hat, q_exp(delta_theta * alpha_r));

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
	const Vector3f ep = pos_m_aligned - _pos_hat;
	_last_pos_res_norm = vec_norm(ep);

	const float alpha_p = 1.0f - expf(-POSITION_CORRECTION_RATE * fusion_dt);
	const float beta_ratio = fusion_dt / MOCAP_REFERENCE_DT_S;
	const float beta_p = VELOCITY_BETA_AT_50_HZ * beta_ratio * beta_ratio;

	_pos_hat += ep * alpha_p;
	_vel_hat += ep * (beta_p / fusion_dt);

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

void BirotorMocapEstimator::updateArmedState()
{
	const uint64_t now = hrt_absolute_time();

	if (_armed_sub.updated()) {
		_armed_sub.copy(&_armed);
	}

	const bool armed_now = _armed.armed;
	const bool mocap_ready_now = isMocapReadyForTakeoff(now);
	float last_valid_mocap_age_s = 999.0f;

	if (_last_mocap_time_us > 0 && now >= _last_mocap_time_us) {
		last_valid_mocap_age_s = (now - _last_mocap_time_us) * 1.0e-6f;
	}

	const bool mocap_timed_out = last_valid_mocap_age_s >= MOCAP_TIMEOUT_S;

	// Commander 是 arm/disarm 的唯一权威。本模块只监听 arm 上升沿，
	// 不再锁存或自动重发 arm 指令。
	if (armed_now && !_last_armed) {
		_preflight_disarm_sent = false;
		_was_fully_ready_while_armed = false;
		beginBiasInitialization();

		PX4_INFO("armed: waiting for OptiTrack and 2 s gyro bias initialization");
	}

	if (!armed_now) {
		_preflight_mocap_ready = false;
		_preflight_disarm_sent = false;
		_was_fully_ready_while_armed = false;
		_last_armed = false;
		return;
	}

	_last_armed = true;
	_preflight_mocap_ready = mocap_ready_now;

	// arm 后初始化阶段即使 Mocap 还没 ready，也保持 armed；
	// publishState() 的 valid=false 会让控制器把两个电机保持为零。
	const bool fully_ready_now = mocap_ready_now && _q_initialized && _bias_initialized && _gyro_valid;

	if (fully_ready_now) {
		_was_fully_ready_while_armed = true;
		_preflight_disarm_sent = false;
		return;
	}

	// Only disarm after the last accepted Mocap frame has continuously been
	// absent for MOCAP_TIMEOUT_S.  A one-cycle validity/alignment rejection is
	// not a tracking loss and must not disarm a spinning vehicle.
	if (_was_fully_ready_while_armed && mocap_timed_out && !_preflight_disarm_sent) {
		sendDisarmCommand(now);
		_preflight_disarm_sent = true;
		PX4_WARN("OptiTrack timed out for %.3f s after estimator became ready: disarm",
			 (double)last_valid_mocap_age_s);
	}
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

	// 姿态和位置都已对齐/传播到最新 gyro 时刻。Mocap 延迟单独由 mocap_age_s 表示。
	if (_last_gyro_time_us > 0) {
		out.timestamp_sample = _last_gyro_time_us;

	} else if (_last_mocap_time_us > 0) {
		out.timestamp_sample = _last_mocap_time_us;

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
}

void BirotorMocapEstimator::Run()
{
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

	// 必须在本轮 gyro/Mocap 全部处理后再做解锁检查。
	// 若在处理 Mocap 之前检查，arm 上升沿恰好遇到待处理的新帧时，
	// 会误用旧状态发出 disarm。偏置初始化最多晚一个 gyro 调度周期开始。
	updateArmedState();

	publishState();
}

int BirotorMocapEstimator::print_status()
{
	PX4_INFO("q_init: %d bias_valid: %d bias_initializing: %d mocap_valid: %d gyro_valid: %d",
		 (int)_q_initialized, (int)_bias_initialized, (int)_bias_initializing,
		 (int)_mocap_valid, (int)_gyro_valid);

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
