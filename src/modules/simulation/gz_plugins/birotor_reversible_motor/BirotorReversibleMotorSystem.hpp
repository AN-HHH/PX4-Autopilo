/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include <gz/math/Vector3.hh>
#include <gz/msgs/actuators.pb.h>
#include <gz/sim/EventManager.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace custom
{
class BirotorReversibleMotorSystem :
	public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &entity,
		       const std::shared_ptr<const sdf::Element> &sdf,
		       gz::sim::EntityComponentManager &ecm,
		       gz::sim::EventManager &event_mgr) override;

	void PreUpdate(const gz::sim::UpdateInfo &info,
		       gz::sim::EntityComponentManager &ecm) final;

private:
	void actuatorCallback(const gz::msgs::Actuators &actuators);

	gz::sim::Entity _entity{gz::sim::kNullEntity};
	gz::sim::Entity _base_link_entity{gz::sim::kNullEntity};
	gz::sim::Model _model{gz::sim::kNullEntity};
	gz::sim::Link _base_link{gz::sim::kNullEntity};

	gz::transport::Node _node;
	std::mutex _command_mutex;

	std::string _command_sub_topic{"command/motor_speed"};
	std::string _command_topic{};

	int _motor_number{0};
	double _max_rot_velocity{0.0};
	double _motor_constant{0.0};
	double _moment_constant{0.0};
	double _motor_gain{1.0};
	double _time_constant{0.0};
	double _operating_point{0.0};
	double _rotor_inertia{0.0};
	double _commanded_motor_speed{0.0};
	double _actual_motor_speed{0.0};
	bool _received_first_nonzero_command{false};

	gz::math::Vector3d _arm_position_B{0.0, 0.0, 0.0};
	gz::math::Vector3d _force_axis_B{0.0, 0.0, 1.0};
};
} // namespace custom
