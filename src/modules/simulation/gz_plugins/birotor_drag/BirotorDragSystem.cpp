/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include "BirotorDragSystem.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <stdexcept>

#include <gz/plugin/Register.hh>

using namespace custom;

GZ_ADD_PLUGIN(
	BirotorDragSystem,
	gz::sim::System,
	gz::sim::ISystemConfigure,
	gz::sim::ISystemPreUpdate
)

void BirotorDragSystem::Configure(const gz::sim::Entity &entity,
				  const std::shared_ptr<const sdf::Element> &sdf,
				  gz::sim::EntityComponentManager &ecm,
				  gz::sim::EventManager &event_mgr)
{
	(void)event_mgr;

	_entity = entity;
	_model = gz::sim::Model(entity);

	const std::string link_name = sdf->Get<std::string>("link_name", "base_link").first;
	_link_entity = _model.LinkByName(ecm, link_name);

	if (_link_entity == gz::sim::kNullEntity) {
		throw std::runtime_error("BirotorDragSystem: link \"" + link_name + "\" was not found");
	}

	_link = gz::sim::Link(_link_entity);
	_link.EnableVelocityChecks(ecm, true);

	_linear_drag = sdf->Get<gz::math::Vector3d>("linear_drag", gz::math::Vector3d::Zero).first;
	_quadratic_drag = sdf->Get<gz::math::Vector3d>("quadratic_drag", gz::math::Vector3d::Zero).first;
	_angular_linear_drag = sdf->Get<gz::math::Vector3d>("angular_linear_drag", gz::math::Vector3d::Zero).first;
	_angular_quadratic_drag = sdf->Get<gz::math::Vector3d>("angular_quadratic_drag", gz::math::Vector3d::Zero).first;
	_wind_velocity = sdf->Get<gz::math::Vector3d>("wind_velocity", gz::math::Vector3d::Zero).first;

	_linear_drag.X(std::max(0.0, _linear_drag.X()));
	_linear_drag.Y(std::max(0.0, _linear_drag.Y()));
	_linear_drag.Z(std::max(0.0, _linear_drag.Z()));

	_quadratic_drag.X(std::max(0.0, _quadratic_drag.X()));
	_quadratic_drag.Y(std::max(0.0, _quadratic_drag.Y()));
	_quadratic_drag.Z(std::max(0.0, _quadratic_drag.Z()));

	_angular_linear_drag.X(std::max(0.0, _angular_linear_drag.X()));
	_angular_linear_drag.Y(std::max(0.0, _angular_linear_drag.Y()));
	_angular_linear_drag.Z(std::max(0.0, _angular_linear_drag.Z()));

	_angular_quadratic_drag.X(std::max(0.0, _angular_quadratic_drag.X()));
	_angular_quadratic_drag.Y(std::max(0.0, _angular_quadratic_drag.Y()));
	_angular_quadratic_drag.Z(std::max(0.0, _angular_quadratic_drag.Z()));
}

void BirotorDragSystem::PreUpdate(const gz::sim::UpdateInfo &info,
				  gz::sim::EntityComponentManager &ecm)
{
	if (info.paused || _link_entity == gz::sim::kNullEntity) {
		return;
	}

	const auto velocity_world = _link.WorldLinearVelocity(ecm);
	const auto angular_velocity_world = _link.WorldAngularVelocity(ecm);
	const auto pose_world = _link.WorldPose(ecm);

	if (!velocity_world.has_value() || !angular_velocity_world.has_value() || !pose_world.has_value()) {
		return;
	}

	const gz::math::Vector3d relative_velocity = velocity_world.value() - _wind_velocity;

	gz::math::Vector3d drag_force;
	drag_force.X(-_linear_drag.X() * relative_velocity.X()
		     - _quadratic_drag.X() * std::abs(relative_velocity.X()) * relative_velocity.X());
	drag_force.Y(-_linear_drag.Y() * relative_velocity.Y()
		     - _quadratic_drag.Y() * std::abs(relative_velocity.Y()) * relative_velocity.Y());
	drag_force.Z(-_linear_drag.Z() * relative_velocity.Z()
		     - _quadratic_drag.Z() * std::abs(relative_velocity.Z()) * relative_velocity.Z());

	const gz::math::Vector3d angular_velocity_body = pose_world->Rot().Inverse().RotateVector(angular_velocity_world.value());

	gz::math::Vector3d drag_torque_body;
	drag_torque_body.X(-_angular_linear_drag.X() * angular_velocity_body.X()
			   - _angular_quadratic_drag.X() * std::abs(angular_velocity_body.X()) * angular_velocity_body.X());
	drag_torque_body.Y(-_angular_linear_drag.Y() * angular_velocity_body.Y()
			   - _angular_quadratic_drag.Y() * std::abs(angular_velocity_body.Y()) * angular_velocity_body.Y());
	drag_torque_body.Z(-_angular_linear_drag.Z() * angular_velocity_body.Z()
			   - _angular_quadratic_drag.Z() * std::abs(angular_velocity_body.Z()) * angular_velocity_body.Z());

	const gz::math::Vector3d drag_torque_world = pose_world->Rot().RotateVector(drag_torque_body);

	_link.AddWorldWrench(ecm, drag_force, drag_torque_world);
}
