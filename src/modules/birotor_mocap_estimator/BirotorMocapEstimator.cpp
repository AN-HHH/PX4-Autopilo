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
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/Publication.hpp>

#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/birotor_estimator_state.h>

#include <matrix/matrix/math.hpp>
#include <mathlib/mathlib.h>

using matrix::Vector3f;

extern "C" __EXPORT int birotor_mocap_estimator_main(int argc, char *argv[]);

namespace
{

static constexpr float GYRO_DT_MIN_S = 0.0001f;
static constexpr float GYRO_DT_MAX_S = 0.0200f;

static constexpr float MOCAP_DT_MIN_S = 0.0010f;
static constexpr float MOCAP_DT_MAX_S = 0.0500f;

static constexpr float MOCAP_TIMEOUT_S = 0.050f;
static constexpr float MOCAP_AGE_GATE_S = 0.030f;

static constexpr float STATIC_BIAS_INIT_TIME_S = 2.0f;

static constexpr float ALPHA_R = 0.08f;
static constexpr float ALPHA_P = 0.30f;
static constexpr float BETA_P  = 0.05f;

static constexpr float KB_X = 0.05f;
static constexpr float KB_Y = 0.05f;
static constexpr float KB_Z = 0.02f;

static constexpr float BIAS_MAX_XY = 0.20f; // rad/s
static constexpr float BIAS_MAX_Z  = 0.30f; // rad/s

static constexpr float THETA_GATE_RAD = 0.35f; // about 20 deg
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

	uORB::SubscriptionCallbackWorkItem _gyro_sub{this, ORB_ID(sensor_gyro)};
	uORB::Subscription _mocap_sub{ORB_ID(vehicle_visual_odometry)};

	uORB::Publication<birotor_estimator_state_s> _state_pub{ORB_ID(birotor_estimator_state)};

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
};

BirotorMocapEstimator::BirotorMocapEstimator() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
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

	if (_last_mocap_age_s > MOCAP_AGE_GATE_S) {
		_mocap_valid = false;
		return;
	}

	if (!finite3(vo.position) || !finite4(vo.q)) {
		_mocap_valid = false;
		return;
	}

	Vector3f pos_m{vo.position[0], vo.position[1], vo.position[2]};
	QuatSimple q_m = vo_to_quat(vo);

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

		_q_initialized = true;
		_mocap_valid = true;
		_reset_counter++;

		PX4_INFO("initialized from mocap");
		return;
	}

	if (_last_mocap_time_us == 0 || t_sample <= _last_mocap_time_us) {
		_q_mocap_last = q_m;
		return;
	}

	float dt_m = (t_sample - _last_mocap_time_us) * 1.0e-6f;

	if (!(dt_m > MOCAP_DT_MIN_S && dt_m < MOCAP_DT_MAX_S)) {
		_q_mocap_last = q_m;
		_last_mocap_time_us = t_sample;
		_last_mocap_pos = pos_m;
		_mocap_valid = false;
		return;
	}

	_last_mocap_dt_s = dt_m;

	const Vector3f pos_jump = pos_m - _last_mocap_pos;
	const float jump_norm = vec_norm(pos_jump);
	const float jump_gate = POS_JUMP_VMAX_MPS * dt_m + POS_JUMP_MARGIN_M;

	if (jump_norm > jump_gate) {
		_q_mocap_last = q_m;
		_last_mocap_time_us = t_sample;
		_last_mocap_pos = pos_m;
		_mocap_valid = false;
		return;
	}

	const QuatSimple q_err = q_mul(q_inv(_q_hat), q_m);
	const Vector3f delta_theta = q_log(q_err);
	_last_att_res_norm = vec_norm(delta_theta);

	if (_last_att_res_norm > THETA_GATE_RAD) {
		_q_mocap_last = q_m;
		_last_mocap_time_us = t_sample;
		_last_mocap_pos = pos_m;
		_mocap_valid = false;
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

void BirotorMocapEstimator::publishState()
{
	const uint64_t now = hrt_absolute_time();

	if (now - _last_publish_time_us < 2500) {
		// publish <= 400 Hz
		return;
	}

	_last_publish_time_us = now;

	const bool mocap_fresh =
		(_last_mocap_time_us > 0) &&
		(now > _last_mocap_time_us) &&
		((now - _last_mocap_time_us) * 1.0e-6f < MOCAP_TIMEOUT_S);

	const bool valid = _q_initialized && _bias_initialized && _gyro_valid && mocap_fresh;

	birotor_estimator_state_s out{};
	out.timestamp = now;
	out.timestamp_sample = _last_gyro_time_us > 0 ? _last_gyro_time_us : now;

	out.valid = valid;
	out.mocap_valid = _mocap_valid && mocap_fresh;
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

	PX4_INFO("mocap age %.4f s dt %.4f s att_res %.4f pos_res %.4f",
		 (double)_last_mocap_age_s, (double)_last_mocap_dt_s,
		 (double)_last_att_res_norm, (double)_last_pos_res_norm);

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

BirotorMocapEstimator::~BirotorMocapEstimator();

int birotor_mocap_estimator_main(int argc, char *argv[])
{
	return BirotorMocapEstimator::main(argc, argv);
}
