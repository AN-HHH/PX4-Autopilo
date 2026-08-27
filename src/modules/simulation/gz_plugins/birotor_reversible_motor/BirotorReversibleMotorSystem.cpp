/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include "BirotorReversibleMotorSystem.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <gz/plugin/Register.hh>

using namespace custom;

GZ_ADD_PLUGIN(
	BirotorReversibleMotorSystem,
	gz::sim::System,
	gz::sim::ISystemConfigure,
	gz::sim::ISystemPreUpdate
)

void BirotorReversibleMotorSystem::Configure(const gz::sim::Entity &entity,
		const std::shared_ptr<const sdf::Element> &sdf,
		gz::sim::EntityComponentManager &ecm,
		gz::sim::EventManager &event_mgr)
{
	(void)event_mgr;

	_entity = entity;
	_model = gz::sim::Model(entity);

	if (!_model.Valid(ecm)) {
		throw std::runtime_error("BirotorReversibleMotorSystem: invalid model entity");
	}

	const std::string base_link_name = sdf->Get<std::string>("baseLinkName", "base_link").first;
	_base_link_entity = _model.LinkByName(ecm, base_link_name);

	if (_base_link_entity == gz::sim::kNullEntity) {
		throw std::runtime_error("BirotorReversibleMotorSystem: base link \"" + base_link_name + "\" was not found");
	}

	_base_link = gz::sim::Link(_base_link_entity);
	_base_link.EnableVelocityChecks(ecm, true);
	_motor_number = sdf->Get<int>("motorNumber", 0).first;
	_max_rot_velocity = sdf->Get<double>("maxRotVelocity", 0.0).first;
	_motor_constant = sdf->Get<double>("motorConstant", 0.0).first;
	_moment_constant = sdf->Get<double>("momentConstant", 0.0).first;
	_motor_gain = sdf->Get<double>("motorGain", 1.0).first;
	_time_constant = sdf->Get<double>("timeConstant", 0.0).first;
	_operating_point = sdf->Get<double>("operatingPoint", 0.0).first;
	_rotor_inertia = sdf->Get<double>("rotorInertia", 0.0).first;
	_command_sub_topic = sdf->Get<std::string>("commandSubTopic", "command/motor_speed").first;
	_arm_position_B = sdf->Get<gz::math::Vector3d>("armPosition", gz::math::Vector3d::Zero).first;
	_force_axis_B = sdf->Get<gz::math::Vector3d>("forceAxis", gz::math::Vector3d(0.0, 0.0, 1.0)).first;

	if (_motor_number < 0) {
		throw std::runtime_error("BirotorReversibleMotorSystem: motorNumber must be non-negative");
	}

	if (_motor_constant < 0.0) {
		throw std::runtime_error("BirotorReversibleMotorSystem: motorConstant must be non-negative");
	}

	if (_motor_gain <= 0.0 || _time_constant < 0.0 || _rotor_inertia < 0.0) {
		throw std::runtime_error("BirotorReversibleMotorSystem: invalid motor dynamics parameters");
	}

	if (_force_axis_B.Length() < 1.0e-9) {
		throw std::runtime_error("BirotorReversibleMotorSystem: forceAxis must be non-zero");
	}

	_force_axis_B.Normalize();

	const std::string model_name = _model.Name(ecm);

	if (!_command_sub_topic.empty() && _command_sub_topic.front() == '/') {
		_command_topic = _command_sub_topic;

	} else {
		_command_topic = "/" + model_name + "/" + _command_sub_topic;
	}

	if (!_node.Subscribe(_command_topic, &BirotorReversibleMotorSystem::actuatorCallback, this)) {
		throw std::runtime_error("BirotorReversibleMotorSystem: failed to subscribe to " + _command_topic);
	}

	std::cerr << "BirotorReversibleMotorSystem motor=" << _motor_number
		  << " model=" << model_name
		  << " subscribed_topic=" << _command_topic
		  << " arm_position_B=" << _arm_position_B
		  << " force_axis_B=" << _force_axis_B
		  << " max_rot_velocity=" << _max_rot_velocity
		  << " gain=" << _motor_gain
		  << " tau=" << _time_constant
		  << std::endl;
}

void BirotorReversibleMotorSystem::PreUpdate(const gz::sim::UpdateInfo &info,
		gz::sim::EntityComponentManager &ecm)
{
	if (info.paused || _base_link_entity == gz::sim::kNullEntity) {
		return;
	}

	double motor_speed = 0.0;

	{
		std::lock_guard<std::mutex> lock(_command_mutex);
		motor_speed = _commanded_motor_speed;
	}

	if (_max_rot_velocity > 0.0) {
		motor_speed = std::clamp(motor_speed, -_max_rot_velocity, _max_rot_velocity);
	}

	const auto pose_world = _base_link.WorldPose(ecm);
	const auto angular_velocity_world = _base_link.WorldAngularVelocity(ecm);

	if (!pose_world.has_value() || !angular_velocity_world.has_value()) {
		return;
	}

	const double dt = std::chrono::duration<double>(info.dt).count();
	const double motor_equilibrium = std::abs(motor_speed) < 1.0e-6
		? 0.0 : _operating_point + _motor_gain * (motor_speed - _operating_point);
	const double previous_motor_speed = _actual_motor_speed;

	if (_time_constant > 1.0e-9 && dt > 0.0) {
		const double decay = std::exp(-dt / _time_constant);
		_actual_motor_speed = motor_equilibrium
			+ (previous_motor_speed - motor_equilibrium) * decay;

	} else {
		_actual_motor_speed = motor_equilibrium;
	}

	const double motor_acceleration = dt > 1.0e-9
		? (_actual_motor_speed - previous_motor_speed) / dt : 0.0;
	const gz::math::Vector3d thrust_axis_W = pose_world->Rot().RotateVector(_force_axis_B);
	const double body_axis_rate = angular_velocity_world->Dot(thrust_axis_W);

	// Gazebo uses FLU. A clockwise rotor viewed from above therefore has a
	// negative relative speed. Ground speed is relative speed + body yaw rate.
	const double effective_speed = _actual_motor_speed + body_axis_rate;
	const double signed_speed_sq = effective_speed * std::abs(effective_speed);
	const double thrust_scalar = -_motor_constant * signed_speed_sq;
	// The propeller reaction torque on the body opposes rotor rotation.
	const double reaction_torque_scalar = -_motor_constant * _moment_constant * signed_speed_sq;

	const gz::math::Vector3d arm_position_W = pose_world->Rot().RotateVector(_arm_position_B);
	const gz::math::Vector3d force_W = thrust_axis_W * thrust_scalar;
	const gz::math::Vector3d angular_velocity_body =
		pose_world->Rot().Inverse().RotateVector(angular_velocity_world.value());
	const gz::math::Vector3d rotor_momentum_body =
		_force_axis_B * (_rotor_inertia * _actual_motor_speed);
	const gz::math::Vector3d rotor_momentum_dot_body =
		_force_axis_B * (_rotor_inertia * motor_acceleration);
	// J already includes the locked rotor inertia. Add only relative rotor
	// momentum: -h_dot - omega x h, exactly as in the MATLAB rigid-body plant.
	const gz::math::Vector3d rotor_dynamic_torque_body =
		-rotor_momentum_dot_body - angular_velocity_body.Cross(rotor_momentum_body);
	const gz::math::Vector3d torque_W = arm_position_W.Cross(force_W)
		+ thrust_axis_W * reaction_torque_scalar
		+ pose_world->Rot().RotateVector(rotor_dynamic_torque_body);

	_base_link.AddWorldWrench(ecm, force_W, torque_W);
}

void BirotorReversibleMotorSystem::actuatorCallback(const gz::msgs::Actuators &actuators)
{
	const int motor_index = _motor_number;

	if (motor_index >= actuators.velocity_size()) {
		return;
	}

	std::lock_guard<std::mutex> lock(_command_mutex);
	_commanded_motor_speed = actuators.velocity(motor_index);

	if (!_received_first_nonzero_command && std::abs(_commanded_motor_speed) > 1.0e-3) {
		std::cerr << "BirotorReversibleMotorSystem motor=" << _motor_number
			  << " received_first_nonzero_speed=" << _commanded_motor_speed
			  << " on_topic=" << _command_topic
			  << std::endl;
		_received_first_nonzero_command = true;
	}
}
