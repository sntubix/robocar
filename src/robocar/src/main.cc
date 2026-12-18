/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/core/robocar.h"
#include "robocar/drivers/actuator/actuator_component.h"
#include "robocar/drivers/camera/camera_component.h"
#include "robocar/drivers/gnss/gsof_component.h"
#include "robocar/drivers/lidar/ouster_component.h"
#include "robocar/tod/tod_component.h"
#include "robocar/vehicle/vehicle_component.h"
#include "robocar/control/control_component.h"
#include "robocar/localization/localization_component.h"
#include "robocar/map/routing_component.h"
#include "robocar/map/map_component.h"
#include "robocar/map/mapping_component.h"
#include "robocar/perception/perception_component.h"
#include "robocar/planning/planning_component.h"
#include "robocar/hmi/hmi_component.h"
#include "robocar/logging/logging_component.h"
#include "robocar/simulation/sim_vehicle_component.h"
#include "robocar/simulation/sim_objects_component.h"

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	auto robocar = robocar::RoboCar();

	// check offscreen launch
	const auto launch_nodes = robocar.get_launch_nodes();
	if (std::find(launch_nodes.begin(), launch_nodes.end(), "robocar_hmi_component") == launch_nodes.end())
	{
		qputenv("QT_QPA_PLATFORM", "offscreen");
	}

	auto qt_app = QApplication(argc, argv);

	robocar.register_component<robocar::drivers::actuator::ActuatorComponent>("robocar_actuator_component");
	robocar.register_component<robocar::drivers::camera::CameraComponent>("robocar_camera_component");
	robocar.register_component<robocar::drivers::gnss::GsofComponent>("robocar_gsof_component");
	robocar.register_component<robocar::drivers::lidar::OusterComponent>("robocar_ouster_component");
	robocar.register_component<robocar::tod::TODComponent>("robocar_tod_component");
	robocar.register_component<robocar::vehicle::VehicleComponent>("robocar_vehicle_component");
	robocar.register_component<robocar::control::ControlComponent>("robocar_control_component");
	robocar.register_component<robocar::localization::LocalizationComponent>("robocar_localization_component");
	robocar.register_component<robocar::map::RoutingComponent>("robocar_routing_component");
	robocar.register_component<robocar::map::MapComponent>("robocar_map_component");
	robocar.register_component<robocar::map::MappingComponent>("robocar_mapping_component");
	robocar.register_component<robocar::perception::PerceptionComponent>("robocar_perception_component");
	robocar.register_component<robocar::planning::PlanningComponent>("robocar_planning_component");
	robocar.register_component<robocar::hmi::HMIComponent>("robocar_hmi_component", &qt_app);
	robocar.register_component<robocar::logging::LoggingComponent>("robocar_logging_component");
	robocar.register_component<robocar::simulation::SimVehicleComponent>("robocar_sim_vehicle_component");
	robocar.register_component<robocar::simulation::SimObjectsComponent>("robocar_sim_objects_component");

	rclcpp::on_shutdown([&qt_app, &robocar]() {
		robocar.stop();
		qt_app.quit();
	});

	robocar.spin(false);
	auto qt_res = qt_app.exec();

	rclcpp::shutdown();
	return qt_res;
}