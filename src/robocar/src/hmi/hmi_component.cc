/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/hmi/hmi_component.h"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <QHBoxLayout>
#include <QVBoxLayout>

#include <filesystem>

#include <cv_bridge/cv_bridge.hpp>

#include <opencv2/opencv.hpp>

using namespace robocar::hmi;

HMIComponent::HMIComponent(const std::string& name, QApplication *qt_app, QWidget *parent)
    : QWidget(parent), robocar::Component(name), _qt_app(qt_app)
{
    auto rviz_config = ament_index_cpp::get_package_share_directory("robocar") + "/robocar.rviz";
    if (!std::filesystem::exists(rviz_config))
    {
        throw std::invalid_argument("invalid rviz configuration file: '" + rviz_config + "'");
    }
    _vehicle_mesh = "file://" + std::filesystem::canonical(ament_index_cpp::get_package_share_directory("robocar") + "/low_poly_car.fbx").string();

    // init actuation input
    _act_input.header.stamp = this->get_clock()->now();
    _act_input.mode = ACT_OVERRIDE_NONE;
    _act_input.steering = 0.0;
    _act_input.throttle = 0.0;
    _act_input.brake = 0.0;

    // vehicle marker
    _vehicle_marker.id = 0;
    _vehicle_marker.header.stamp = this->get_clock()->now();
    _vehicle_marker.header.frame_id = "vehicle";
    _vehicle_marker.lifetime = rclcpp::Duration(0, 0);
    _vehicle_marker.action = visualization_msgs::msg::Marker::ADD;
    _vehicle_marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    _vehicle_marker.mesh_use_embedded_materials = true;
    _vehicle_marker.mesh_resource = _vehicle_mesh;
    _vehicle_marker.scale.x = 0.006;
    _vehicle_marker.scale.y = 0.006;
    _vehicle_marker.scale.z = 0.006;
    _vehicle_marker.pose.orientation.x = 0.5;
    _vehicle_marker.pose.orientation.y = 0.5;
    _vehicle_marker.pose.orientation.z = 0.5;
    _vehicle_marker.pose.orientation.w = 0.5;

    // publishers
    _pub_ad_toggle = this->create_publisher<msg::AdToggle>("vehicle/ad_toggle", 1);
    _pub_input = this->create_publisher<msg::ActCmd>("vehicle/input", 1);
    _pub_tfl = this->create_publisher<msg::TrafficLight>("planning/traffic_light/input", 1);
    _pub_mapping_toggle = this->create_publisher<msg::Mapping>("mapping/toggle", 1);

    // rviz publishers
    _pub_vehicle_marker = this->create_publisher<visualization_msgs::msg::Marker>("viz/vehicle/mesh", 1);
    _pub_cam_front = image_transport::create_publisher(*this, "viz/perception/camera/objects2d", 1);

    // subscribers
    _sub_vehicle = this->create_subscription<msg::Vehicle>("vehicle/status", 1,
                                                           std::bind(&HMIComponent::on_vehicle,
                                                                     this, std::placeholders::_1));
    _sub_vehicle_status = this->create_subscription<std_msgs::msg::Int32>("robocar_vehicle_component/status", 1,
                                                                          std::bind(&HMIComponent::on_vehicle_status,
                                                                                    this, std::placeholders::_1));
    _sub_loc_status = this->create_subscription<std_msgs::msg::Int32>("robocar_localization_component/status", 1,
																	  std::bind(&HMIComponent::on_loc_status,
																				this, std::placeholders::_1));
	_sub_perception_status = this->create_subscription<std_msgs::msg::Int32>("robocar_perception_component/status", 1,
																			 std::bind(&HMIComponent::on_perception_status,
																					   this, std::placeholders::_1));
    _sub_planning = this->create_subscription<msg::Planning>("planning/trajectory", 1,
                                                             std::bind(&HMIComponent::on_planning,
                                                                       this, std::placeholders::_1));
    _sub_tfl = this->create_subscription<msg::Object3d>("planning/traffic_light", 1,
                                                        std::bind(&HMIComponent::on_traffic_light,
                                                                  this, std::placeholders::_1));
    _sub_act_cmd = this->create_subscription<msg::ActCmd>("actuator/command", 1,
                                                          std::bind(&HMIComponent::on_act_cmd,
                                                                    this, std::placeholders::_1));
    _sub_loc = this->create_subscription<msg::Localization>("localization/localization", 1,
                                                            std::bind(&HMIComponent::on_localization,
                                                                      this, std::placeholders::_1));
    _sub_mapping_status = this->create_subscription<msg::Mapping>("mapping/status", 1,
                                                                  std::bind(&HMIComponent::on_mapping_status,
                                                                            this, std::placeholders::_1));

    // rviz subscribers
    rclcpp::SubscriptionOptions sub_options;
	_cg_cam_front = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    _sub_objects2d = this->create_subscription<msg::Objects2d>("perception/camera/objects2d", 1,
                                                               std::bind(&HMIComponent::on_objects2d,
                                                                         this, std::placeholders::_1));
    sub_options.callback_group = _cg_cam_front;
	_sub_cam_front = image_transport::create_subscription(*this, "sensors/cam_front",
                                                          std::bind(&HMIComponent::on_cam_front, this, std::placeholders::_1),
                                                          "raw", rclcpp::SensorDataQoS().keep_last(1), sub_options);

    // main window
    this->setWindowTitle("RoboCar");
    this->setLayout(new QVBoxLayout(this));
    this->resize(1800, 900);

    // rviz panel
    _rviz_node = std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>("rviz");
    _rviz_panel = new rviz_common::VisualizationFrame(_rviz_node);
    this->layout()->addWidget(_rviz_panel);
    _rviz_panel->setApp(_qt_app);
    _rviz_panel->setStyleSheet("background-color: rgb(255, 255, 255)");
    _rviz_panel->setObjectName(QString::fromUtf8("RvizViewer"));
    _rviz_panel->initialize(_rviz_node, QString(rviz_config.c_str()));
    _rviz_panel->activateWindow();
    _rviz_panel->lower();

    // dash panel
    auto dash_panel = new QWidget(this);
    auto dash_layout = new QHBoxLayout(dash_panel);
    dash_panel->setLayout(dash_layout);
    dash_panel->setMaximumHeight(150);
    this->layout()->addWidget(dash_panel);

    // status panel
    auto status_panel = new QWidget(dash_panel);
    status_panel->setLayout(new QHBoxLayout(status_panel));
    dash_layout->addWidget(status_panel, 33);

    // left status panel
    auto left_status = new QWidget(status_panel);
    left_status->setLayout(new QVBoxLayout(left_status));
    status_panel->layout()->addWidget(left_status);
    // AD status
    _ad_status = new QLabel("AD ENGAGED", left_status);
    _ad_status->setStyleSheet("font: 14pt; color: rgb(0, 0, 0)");
    _ad_status->setAlignment(Qt::AlignCenter);
    left_status->layout()->addWidget(_ad_status);
    connect(this, &HMIComponent::ad_status_changed, this, &HMIComponent::on_ad_status_changed);
    // mapping status
    _mapping_status = new QLabel("MAPPING", left_status);
    _mapping_status->setStyleSheet("font: 14pt; color: rgb(0, 0, 0)");
    _mapping_status->setAlignment(Qt::AlignCenter);
    left_status->layout()->addWidget(_mapping_status);
    connect(this, &HMIComponent::mapping_status_changed, this, &HMIComponent::on_mapping_status_changed);

    // right status panel
    auto right_status = new QWidget(status_panel);
    right_status->setLayout(new QVBoxLayout(right_status));
    status_panel->layout()->addWidget(right_status);

    // vehicle status panel
    auto vehicle_status_panel = new QWidget(right_status);
    vehicle_status_panel->setLayout(new QHBoxLayout(vehicle_status_panel));
    right_status->layout()->addWidget(vehicle_status_panel);
    // vehicle status label
    auto vehicle_status_l = new QLabel("VEHICLE : ", vehicle_status_panel);
    vehicle_status_l->setStyleSheet("color: rgb(255, 255, 255)");
    vehicle_status_panel->layout()->addWidget(vehicle_status_l);
    // vehicle status value
    _vehicle_status = new QLabel("N/A", vehicle_status_panel);
    _vehicle_status->setStyleSheet("color: rgb(175, 175, 175)");
    vehicle_status_panel->layout()->addWidget(_vehicle_status);
    connect(this, &HMIComponent::vehicle_status_changed, this, &HMIComponent::on_vehicle_status_changed);

    // localization status panel
    auto loc_status_panel = new QWidget(right_status);
    loc_status_panel->setLayout(new QHBoxLayout(loc_status_panel));
    right_status->layout()->addWidget(loc_status_panel);
    // localization status label
    auto localization_status_l = new QLabel("LOCALIZATION : ", loc_status_panel);
    localization_status_l->setStyleSheet("color: rgb(255, 255, 255)");
    loc_status_panel->layout()->addWidget(localization_status_l);
    // localization status value
    _localization_status = new QLabel("N/A", loc_status_panel);
    _localization_status->setStyleSheet("color: rgb(175, 175, 175)");
    loc_status_panel->layout()->addWidget(_localization_status);
    connect(this, &HMIComponent::localization_status_changed, this, &HMIComponent::on_localization_status_changed);

    // perception status panel
    auto perception_status_panel = new QWidget(right_status);
    perception_status_panel->setLayout(new QHBoxLayout(perception_status_panel));
    right_status->layout()->addWidget(perception_status_panel);
    // perception status label
    auto perception_status_l = new QLabel("PERCEPTION : ", perception_status_panel);
    perception_status_l->setStyleSheet("color: rgb(255, 255, 255)");
    perception_status_panel->layout()->addWidget(perception_status_l);
    // perception status value
    _perception_status = new QLabel("N/A", perception_status_panel);
    _perception_status->setStyleSheet("color: rgb(175, 175, 175)");
    perception_status_panel->layout()->addWidget(_perception_status);
    connect(this, &HMIComponent::perception_status_changed, this, &HMIComponent::on_perception_status_changed);

    // info panel
    auto info_panel = new QWidget(dash_panel);
    info_panel->setLayout(new QHBoxLayout(info_panel));
    dash_layout->addWidget(info_panel, 33);

    // speed limit panel
    auto speed_limit_panel = new QWidget(info_panel);
    speed_limit_panel->setLayout(new QHBoxLayout(speed_limit_panel));
    info_panel->layout()->addWidget(speed_limit_panel);
    // speed limit label
    auto speed_limit_l = new QLabel("SPEED LIMIT", speed_limit_panel);
    speed_limit_l->setStyleSheet("color: rgb(255, 255, 255)");
    speed_limit_l->setAlignment(Qt::AlignCenter);
    speed_limit_panel->layout()->addWidget(speed_limit_l);
    // speed limit value
    _speed_limit = new QLabel("N/A", speed_limit_panel);
    _speed_limit->setStyleSheet("font: 11pt; color: rgb(175, 175, 175)");
    _speed_limit->setAlignment(Qt::AlignCenter);
    speed_limit_panel->layout()->addWidget(_speed_limit);

    // center panel
    auto center_panel = new QWidget(info_panel);
    center_panel->setLayout(new QVBoxLayout(center_panel));
    info_panel->layout()->addWidget(center_panel);

    // planning
    _planning = new QLabel("N/A", center_panel);
    _planning->setStyleSheet("font: 18pt; color: rgb(175, 175, 175)");
    _planning->setAlignment(Qt::AlignCenter);
    center_panel->layout()->addWidget(_planning);
    connect(this, &HMIComponent::planning_changed, this, &HMIComponent::on_planning_changed);

    // speed panel
    auto speed_panel = new QWidget(center_panel);
    speed_panel->setLayout(new QVBoxLayout(speed_panel));
    center_panel->layout()->addWidget(speed_panel);
    // speed value
    _speed = new QLabel("N/A", speed_panel);
    _speed->setStyleSheet("font: 17pt; color: rgb(175, 175, 175)");
    _speed->setAlignment(Qt::AlignCenter);
    speed_panel->layout()->addWidget(_speed);
    connect(this, &HMIComponent::localization_changed, this, &HMIComponent::on_localization_changed);
    // speed unit
    auto speed_unit = new QLabel("km/h", speed_panel);
    speed_unit->setStyleSheet("font: 9pt; color: rgb(255, 255, 255)");
    speed_unit->setAlignment(Qt::AlignCenter);
    speed_panel->layout()->addWidget(speed_unit);

    // traffic light panel
    auto traffic_light_panel = new QWidget(info_panel);
    traffic_light_panel->setLayout(new QVBoxLayout(traffic_light_panel));
    info_panel->layout()->addWidget(traffic_light_panel);
    connect(this, &HMIComponent::traffic_light_changed, this, &HMIComponent::on_traffic_light_changed);
    // traffic light label
    auto traffic_light_l = new QLabel("TRAFFIC LIGHT", traffic_light_panel);
    traffic_light_l->setStyleSheet("color: rgb(255, 255, 255)");
    traffic_light_l->setAlignment(Qt::AlignCenter);
    traffic_light_panel->layout()->addWidget(traffic_light_l);
    // green light
    _green_light = new QLabel("G", traffic_light_panel);
    _green_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
    _green_light->setAlignment(Qt::AlignCenter);
    traffic_light_panel->layout()->addWidget(_green_light);
    // yellow light
    _yellow_light = new QLabel("Y", traffic_light_panel);
    _yellow_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
    _yellow_light->setAlignment(Qt::AlignCenter);
    traffic_light_panel->layout()->addWidget(_yellow_light);
    // red light
    _red_light = new QLabel("R", traffic_light_panel);
    _red_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
    _red_light->setAlignment(Qt::AlignCenter);
    traffic_light_panel->layout()->addWidget(_red_light);

    // actuation panel
    auto actuation_panel = new QWidget(dash_panel);
    actuation_panel->setLayout(new QVBoxLayout(actuation_panel));
    dash_layout->addWidget(actuation_panel, 33);
    connect(this, &HMIComponent::actuation_changed, this, &HMIComponent::on_actuation_changed);

    // command panel
    auto command_panel = new QWidget(actuation_panel);
    command_panel->setLayout(new QHBoxLayout(command_panel));
    actuation_panel->layout()->addWidget(command_panel);

    // steering panel
    auto steering_panel = new QWidget(command_panel);
    steering_panel->setLayout(new QHBoxLayout(steering_panel));
    command_panel->layout()->addWidget(steering_panel);
    // steering label
    auto steering_l = new QLabel("STEERING : ", steering_panel);
    steering_l->setStyleSheet("color: rgb(255, 255, 255)");
    steering_panel->layout()->addWidget(steering_l);
    // steering value
    _steering = new QLabel("N/A", steering_panel);
    _steering->setStyleSheet("color: rgb(175, 175, 175)");
    steering_panel->layout()->addWidget(_steering);

    // throttle panel
    auto throttle_panel = new QWidget(command_panel);
    throttle_panel->setLayout(new QHBoxLayout(throttle_panel));
    command_panel->layout()->addWidget(throttle_panel);
    // throttle label
    auto throttle_l = new QLabel("THROTTLE : ", throttle_panel);
    throttle_l->setStyleSheet("color: rgb(255, 255, 255)");
    throttle_panel->layout()->addWidget(throttle_l);
    // throttle value
    _throttle = new QLabel("N/A", throttle_panel);
    _throttle->setStyleSheet("color: rgb(175, 175, 175)");
    throttle_panel->layout()->addWidget(_throttle);

    // brake panel
    auto brake_panel = new QWidget(command_panel);
    brake_panel->setLayout(new QHBoxLayout(brake_panel));
    command_panel->layout()->addWidget(brake_panel);
    // brake label
    auto brake_l = new QLabel("BRAKE : ", brake_panel);
    brake_l->setStyleSheet("color: rgb(255, 255, 255)");
    brake_panel->layout()->addWidget(brake_l);
    // brake value
    _brake = new QLabel("N/A", brake_panel);
    _brake->setStyleSheet("color: rgb(175, 175, 175)");
    brake_panel->layout()->addWidget(_brake);

    // override panel
    auto override_panel = new QWidget(actuation_panel);
    auto override_layout = new QHBoxLayout(override_panel);
    override_panel->setLayout(override_layout);
    actuation_panel->layout()->addWidget(override_panel);
    // override label
    auto override_l = new QLabel("OVERRIDE : ", override_panel);
    override_l->setStyleSheet("color: rgb(255, 255, 255)");
    override_layout->addStretch(25);
    override_layout->addWidget(override_l, 15);
    // override none
    _override_none = new QLabel("NONE", override_panel);
    _override_none->setStyleSheet("color: rgb(0, 0, 0)");
    override_layout->addWidget(_override_none, 9);
    // override partial
    _override_partial = new QLabel("PARTIAL", override_panel);
    _override_partial->setStyleSheet("color: rgb(0, 0, 0)");
    override_layout->addWidget(_override_partial, 11);
    // override full
    _override_full = new QLabel("FULL", override_panel);
    _override_full->setStyleSheet("color: rgb(0, 0, 0)");
    override_layout->addWidget(_override_full, 12);
    override_layout->addStretch(28);

    // show main window
    this->setStyleSheet("background-color: rgb(30, 30, 30)");
    this->show();
    this->grabKeyboard();
}

void HMIComponent::serve()
{
    // publish vehicle marker
    _vehicle_marker.header.stamp = this->get_clock()->now();
    _pub_vehicle_marker->publish(_vehicle_marker);

    // publish actuation input
    std::lock_guard<std::mutex> lock(_m_ai);
    if ((_act_input.mode == ACT_OVERRIDE_PARTIAL) || (_prev_act_mode == ACT_OVERRIDE_PARTIAL))
    {
        _act_input.header.stamp = this->get_clock()->now();
        _pub_input->publish(_act_input);
    }
    _prev_act_mode = _act_input.mode;
}

void HMIComponent::on_vehicle(const msg::Vehicle &vehicle)
{
    _ad_engaged = vehicle.ad_engaged;
    emit ad_status_changed(vehicle.ad_engaged);
}

void HMIComponent::on_vehicle_status(const std_msgs::msg::Int32 &status)
{
    emit vehicle_status_changed(status.data);
}

void HMIComponent::on_loc_status(const std_msgs::msg::Int32 &status)
{
    emit localization_status_changed(status.data);
}

void HMIComponent::on_perception_status(const std_msgs::msg::Int32 &status)
{
    emit perception_status_changed(status.data);
}

void HMIComponent::on_localization(const msg::Localization &loc)
{
    emit localization_changed(loc.pose.position.x, loc.pose.position.y, loc.pitch, loc.yaw, loc.vel * 3.6);
}

void HMIComponent::on_planning(const msg::Planning &planning)
{
    emit planning_changed(planning.state, planning.target_velocity * 3.6,
                          planning.obstacle_type);
}

void HMIComponent::on_traffic_light(const msg::Object3d &tfl)
{
    emit traffic_light_changed(tfl.type);
}

void HMIComponent::on_act_cmd(const msg::ActCmd &act_cmd)
{
    emit actuation_changed(act_cmd.mode, act_cmd.steering * 180.0 / M_PI,
                           act_cmd.throttle, act_cmd.brake);
}

void HMIComponent::on_mapping_status(const msg::Mapping &mapping)
{
    _mapping = mapping.status;
    emit mapping_status_changed(mapping.status);
}

void HMIComponent::on_ad_status_changed(bool ad_engaged)
{
    if (_ad_engaged)
        _ad_status->setStyleSheet("font: 14pt; color: rgb(0, 255, 0)");
    else
        _ad_status->setStyleSheet("font: 14pt; color: rgb(0, 0, 0)");
}

void HMIComponent::on_vehicle_status_changed(int status)
{
    if (status == STATUS_OK)
    {
        _vehicle_status->setStyleSheet("color: rgb(0, 255, 0)");
        _vehicle_status->setText("OK");
    }
    else if (status == STATUS_WARNING)
    {
        _vehicle_status->setStyleSheet("color: rgb(255, 127, 0)");
        _vehicle_status->setText("WARN");
    }
    else
    {
        _vehicle_status->setStyleSheet("color: rgb(255, 0, 0)");
        _vehicle_status->setText("ERROR");
    }
}

void HMIComponent::on_localization_status_changed(int status)
{
    if (status == STATUS_OK)
    {
        _localization_status->setStyleSheet("color: rgb(0, 255, 0)");
        _localization_status->setText("OK");
    }
    else if (status == STATUS_WARNING)
    {
        _localization_status->setStyleSheet("color: rgb(255, 127, 0)");
        _localization_status->setText("WARN");
    }
    else
    {
        _localization_status->setStyleSheet("color: rgb(255, 0, 0)");
        _localization_status->setText("ERROR");
    }
}

void HMIComponent::on_perception_status_changed(int status)
{
    if (status == STATUS_OK)
    {
        _perception_status->setStyleSheet("color: rgb(0, 255, 0)");
        _perception_status->setText("OK");
    }
    else if (status == STATUS_WARNING)
    {
        _perception_status->setStyleSheet("color: rgb(255, 127, 0)");
        _perception_status->setText("WARN");
    }
    else
    {
        _perception_status->setStyleSheet("color: rgb(255, 0, 0)");
        _perception_status->setText("ERROR");
    }
}

void HMIComponent::on_mapping_status_changed(bool mapping)
{
    if (mapping)
    {
        _mapping_status->setStyleSheet("font: 14pt; color: rgb(0, 255, 0)");
    }
    else
    {
        _mapping_status->setStyleSheet("font: 14pt; color: rgb(0, 0, 0)");
    }
}

void HMIComponent::on_localization_changed(double x, double y, double pitch,
                                           double yaw, double speed)
{
    auto speed_str = robocar::utils::round_str(speed, 0);
    _speed->setText(speed_str.c_str());
}

void HMIComponent::on_planning_changed(int state, double target_speed, int obstacle_type)
{
    if (state == STATE_STANDBY)
    {
        _planning->setStyleSheet("font: 18pt; color: rgb(0, 255, 0)");
        _planning->setText("STANDBY");
    }
    if (state == STATE_DRIVE)
    {
        _planning->setStyleSheet("font: 18pt; color: rgb(0, 255, 255)");
        _planning->setText("DRIVE");
    }
    if (state == STATE_KEEP_DIST)
    {
        if ((obstacle_type == OBJ_TFL_RED) || (obstacle_type == OBJ_TFL_YELLOW) || (obstacle_type == OBJ_TFL_NONE))
        {
            _planning->setStyleSheet("font: 18pt; color: rgb(255, 0, 0)");
            _planning->setText("STOP");
        }
        else
        {
            _planning->setStyleSheet("font: 18pt; color: rgb(255, 127, 0)");
            _planning->setText("KEEP DIST");
        }
    }
    auto speed_limit_str = robocar::utils::round_str(target_speed, 0);
    _speed_limit->setText(speed_limit_str.c_str());
}

void HMIComponent::on_traffic_light_changed(int status)
{
    if (status == robocar::OBJ_NONE)
    {
        _green_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
        _yellow_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
        _red_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
    }
    if (status == robocar::OBJ_TFL_NONE)
    {
        _green_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
        _yellow_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
        _red_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
    }
    if (status == robocar::OBJ_TFL_GREEN)
    {
        _green_light->setStyleSheet("font: 12pt; color: rgb(0, 255, 0)");
        _yellow_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
        _red_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
    }
    if (status == robocar::OBJ_TFL_YELLOW)
    {
        _green_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
        _yellow_light->setStyleSheet("font: 12pt; color: rgb(255, 255, 0)");
        _red_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
    }
    if (status == robocar::OBJ_TFL_RED)
    {
        _green_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
        _yellow_light->setStyleSheet("font: 12pt; color: rgb(0, 0, 0)");
        _red_light->setStyleSheet("font: 12pt; color: rgb(255, 0, 0)");
    }
}

void HMIComponent::on_actuation_changed(int mode, double steering, double throttle, double brake)
{
    auto steering_str = robocar::utils::round_str(steering, 2);
    _steering->setText(steering_str.c_str());
    auto throttle_str = robocar::utils::round_str(throttle, 2);
    _throttle->setText(throttle_str.c_str());
    auto brake_str = robocar::utils::round_str(brake, 2);
    _brake->setText(brake_str.c_str());

    if (mode == ACT_OVERRIDE_NONE)
    {
        _override_none->setStyleSheet("color: rgb(0, 255, 0)");
        _override_partial->setStyleSheet("color: rgb(0, 0, 0)");
        _override_full->setStyleSheet("color: rgb(0, 0, 0)");
    }
    if (mode == ACT_OVERRIDE_PARTIAL)
    {
        _override_none->setStyleSheet("color: rgb(0, 0, 0)");
        _override_partial->setStyleSheet("color: rgb(255, 127, 0)");
        _override_full->setStyleSheet("color: rgb(0, 0, 0)");
    }
    if (mode == ACT_OVERRIDE_FULL)
    {
        _override_none->setStyleSheet("color: rgb(0, 0, 0)");
        _override_partial->setStyleSheet("color: rgb(0, 0, 0)");
        _override_full->setStyleSheet("color: rgb(255, 127, 0)");
    }
}

void HMIComponent::on_tfl_timer()
{
    std::lock_guard<std::mutex> lock(_m_tfl);

    _tfl_counter--;
    if (_tfl_counter < 1)
    {
        msg::TrafficLight tfl;
        tfl.header.stamp = this->get_clock()->now();
        tfl.type = OBJ_TFL_NONE;
        _pub_tfl->publish(tfl);
    }
}

void HMIComponent::closeEvent(QCloseEvent *event)
{
    msg::AdToggle ad_toggle;
    ad_toggle.toggle = false;
    // disengage autonomous driving
    while (_ad_engaged)
    {
        _pub_ad_toggle->publish(ad_toggle);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    // stop mapping
    while (_mapping)
    {
        msg::Mapping mapping;
        mapping.header.stamp = this->get_clock()->now();
        mapping.status = false;
        mapping.filename.data = "";
        _pub_mapping_toggle->publish(mapping);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    // close
    event->accept();
}

void HMIComponent::on_objects2d(const msg::Objects2d &objects)
{
    std::lock_guard<std::mutex> lock(_m_o);
    _objects2d = objects;
}

void HMIComponent::on_cam_front(const sensor_msgs::msg::Image::ConstSharedPtr &image)
{
    // check image
    if (image->data.empty())
    {
        return;
    }

    // retrieve 2D objects
    msg::Objects2d objects2d;
    {
        std::lock_guard<std::mutex> lock(_m_o);
        objects2d = _objects2d;
    }

    // convert to cv image
    auto cv_mat = cv_bridge::toCvCopy(*image, sensor_msgs::image_encodings::BGR8);

    // draw objects
    for (auto &obj : objects2d.objects) {
        auto p1 = cv::Point(obj.x1, obj.y1);
        auto p2 = cv::Point(obj.x2, obj.y2);
        cv::Scalar color;
        std::string label;

        switch (obj.type) {
            case OBJ_TFL_NONE:
                color = cv::Scalar(255, 0, 0); // blue
                label = "traffic light";
                break;

            case OBJ_TFL_GREEN:
                color = cv::Scalar(0, 255, 0); // green
                label = "green light";
                break;

            case OBJ_TFL_YELLOW:
                color = cv::Scalar(0, 255, 255); // yellow
                label = "yellow light";
                break;

            case OBJ_TFL_RED:
                color = cv::Scalar(0, 0, 255); // red
                label = "red light";
                break;

            case OBJ_VEHICLE:
                color = cv::Scalar(255, 0, 0); // blue
                label = "vehicle";
                break;

            case OBJ_PEDESTRIAN:
                color = cv::Scalar(255, 0, 255); // magenta
                label = "pedestrian";
                break;

            default:
                continue;
        }

        // draw the bounding box
        cv::rectangle(cv_mat->image, p1, p2, color, 2, cv::LINE_8);

        // create label text
        const int font = cv::FONT_HERSHEY_SIMPLEX;
        const double scale = 0.7;
        const int thickness = 2;
        int baseline = 0;
        std::string text = robocar::utils::round_str(obj.conf, 2);
        cv::Size text_size = cv::getTextSize(text, font, scale, thickness, &baseline);

        // draw label text
        auto origin = cv::Point(p1.x, p1.y - baseline);
        cv::rectangle(cv_mat->image, origin,
                      cv::Point(origin.x + text_size.width, origin.y - text_size.height),
                      color, cv::FILLED);
        cv::putText(cv_mat->image, text, cv::Point(p1.x, p1.y - baseline),
                    font, scale, cv::Scalar(255, 255, 255), thickness);
    }

    // convert to ROS msg
    auto img_bridge = cv_bridge::CvImage(image->header,
                                         sensor_msgs::image_encodings::BGR8,
                                         cv_mat->image);
    auto img = img_bridge.toImageMsg();

    _pub_cam_front.publish(*img);
}
