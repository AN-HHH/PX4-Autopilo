/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#pragma once

#include <memory>

#include <gz/math/Vector3.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

namespace custom
{
class BirotorDragSystem :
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
	gz::sim::Entity _entity{gz::sim::kNullEntity};
	gz::sim::Entity _link_entity{gz::sim::kNullEntity};
	gz::sim::Model _model{gz::sim::kNullEntity};
	gz::sim::Link _link{gz::sim::kNullEntity};

	gz::math::Vector3d _linear_drag{0.0, 0.0, 0.0};
	gz::math::Vector3d _quadratic_drag{0.0, 0.0, 0.0};
	gz::math::Vector3d _angular_linear_drag{0.0, 0.0, 0.0};
	gz::math::Vector3d _angular_quadratic_drag{0.0, 0.0, 0.0};
	gz::math::Vector3d _wind_velocity{0.0, 0.0, 0.0};
};
} // namespace custom
