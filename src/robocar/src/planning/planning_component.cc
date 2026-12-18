/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/planning/planning_component.h"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

using namespace robocar::utils;

namespace robocar
{
    namespace planning
    {

        PlanningComponent::PlanningComponent(const std::string& name) : robocar::Component(name)
        {
            // params
            this->declare_parameter("target_speed", 35.0);
            this->declare_parameter("vehicle_length", 4.14);
            this->declare_parameter("vehicle_width", 1.8);
            this->declare_parameter("vehicle_height", 1.593);
            this->declare_parameter("wheel_base", 2.57);
            this->declare_parameter("margin_up", 0.30);
            this->declare_parameter("margin_down", 0.25);
            this->declare_parameter("objects_window", 15);
            this->declare_parameter("obdv_window", 20);
            this->declare_parameter("rss_min_dist", 8.0);
            this->declare_parameter("rss_reaction_time", 0.3);
            this->declare_parameter("rss_max_accel", 2.5);
            this->declare_parameter("rss_min_brake", 1.5);
            this->declare_parameter("rss_max_brake", 9.0);
            this->declare_parameter("cl_platform_id", 0);
            this->declare_parameter("local_size", 256);
            this->declare_parameter("multiplier", 10);
            this->declare_parameter("N", 18);
            this->declare_parameter("delta", 0.25);
            this->declare_parameter("lambda", 100.0);
            this->declare_parameter("sigma_s", 0.03);
            this->declare_parameter("sigma_a", 0.85);
            this->declare_parameter("max_steering", 0.55);
            this->declare_parameter("max_steering_rate", 0.14);
            this->declare_parameter("max_accel", 1.1);
            this->declare_parameter("min_accel", -1.5);
            this->declare_parameter("diverge_threshold", 1.0);
            this->declare_parameter("diverge_left", 0.5);
            this->declare_parameter("diverge_right", 0.5);
            this->declare_parameter("stop_velocity", 1.5);

            _target_velocity = this->get_parameter("target_speed").as_double() / 3.6;
            if (_target_velocity <= 0.0)
            {
                throw std::invalid_argument("'target_speed' must be > 0.0");
            }
            _vehicle_length = this->get_parameter("vehicle_length").as_double();
            if (_vehicle_length <= 0.0)
            {
                throw std::invalid_argument("'vehicle_length' must be > 0.0");
            }
            _vehicle_width = this->get_parameter("vehicle_width").as_double();
            if (_vehicle_width <= 0.0)
            {
                throw std::invalid_argument("'vehicle_width' must be > 0.0");
            }
            _vehicle_height = this->get_parameter("vehicle_height").as_double();
            if (_vehicle_height <= 0.0)
            {
                throw std::invalid_argument("'vehicle_height' must be > 0.0");
            }
            _wheel_base = this->get_parameter("wheel_base").as_double();
            if (_wheel_base <= 0.0)
            {
                throw std::invalid_argument("'wheel_base' must be > 0.0");
            }
            _margin_up = this->get_parameter("margin_up").as_double();
            if (_margin_up <= 0.0)
            {
                throw std::invalid_argument("'margin_up' must be > 0.0");
            }
            _margin_down = this->get_parameter("margin_down").as_double();
            if (_margin_down <= 0.0)
            {
                throw std::invalid_argument("'margin_down' must be > 0.0");
            }
            if (_margin_up <= _margin_down)
            {
                throw std::invalid_argument("'margin_up' must be greater than 'margin_down'");
            }
            _objects_window_size = this->get_parameter("objects_window").as_int();
            if (_objects_window_size <= 0)
            {
                throw std::invalid_argument("'objects_window' must be > 0");
            }
            _objects_window.resize(_objects_window_size);
            _obdv_window = this->get_parameter("obdv_window").as_int();
            if (_obdv_window <= 0)
            {
                throw std::invalid_argument("'obdv_window' must be > 0");
            }
            for (size_t i = 0; i < _obdv_window; i++)
            {
                _prev_obdv.push_back(0.0);
            }
            _max_accel = this->get_parameter("max_accel").as_double();
            if (_max_accel <= 0.0)
            {
                throw std::invalid_argument("'max_accel' must be > 0.0");
            }
            _min_accel = this->get_parameter("min_accel").as_double();
            if (_min_accel >= 0.0)
            {
                throw std::invalid_argument("'min_accel' must be < 0.0");
            }
            _rss_min_dist = this->get_parameter("rss_min_dist").as_double();
            if (_rss_min_dist <= 0.0)
            {
                throw std::invalid_argument("'rss_min_dist' must be > 0.0");
            }
            _rss_reaction_time = this->get_parameter("rss_reaction_time").as_double();
            if (_rss_reaction_time <= 0.0)
            {
                throw std::invalid_argument("'rss_reaction_time' must be > 0.0");
            }
            _rss_max_accel = this->get_parameter("rss_max_accel").as_double();
            if (_rss_max_accel <= 0.0)
            {
                throw std::invalid_argument("'rss_max_accel' must be > 0.0");
            }
            _rss_min_brake = this->get_parameter("rss_min_brake").as_double();
            if (_rss_min_brake <= 0.0)
            {
                throw std::invalid_argument("'rss_min_brake' must be > 0.0");
            }
            _rss_max_brake = this->get_parameter("rss_max_brake").as_double();
            if (_rss_max_brake <= 0.0)
            {
                throw std::invalid_argument("'rss_max_brake' must be > 0.0");
            }

            // init MPPI
            mppi::Params mppi_params;
            mppi_params.cl_file = ament_index_cpp::get_package_share_directory("robocar") + "/mppi.cl";
            mppi_params.cl_platform_id = this->get_parameter("cl_platform_id").as_int();
            mppi_params.local_size = this->get_parameter("local_size").as_int();
            mppi_params.multiplier = this->get_parameter("multiplier").as_int();
            mppi_params.N = this->get_parameter("N").as_int();
            mppi_params.delta = this->get_parameter("delta").as_double();
            mppi_params.lambda = this->get_parameter("lambda").as_double();
            mppi_params.sigma_s = this->get_parameter("sigma_s").as_double();
            mppi_params.sigma_a = this->get_parameter("sigma_a").as_double();
            mppi_params.wheel_base = _wheel_base;
            mppi_params.max_steering = this->get_parameter("max_steering").as_double();
            mppi_params.max_steering_rate = this->get_parameter("max_steering_rate").as_double();
            mppi_params.max_accel = _max_accel;
            mppi_params.min_accel = _min_accel;
            mppi_params.diverge_threshold = this->get_parameter("diverge_threshold").as_double();
            mppi_params.diverge_left = this->get_parameter("diverge_left").as_double();
            mppi_params.diverge_right = this->get_parameter("diverge_right").as_double();
            mppi_params.rss_min_dist = this->get_parameter("rss_min_dist").as_double();
            mppi_params.rss_reaction_time = this->get_parameter("rss_reaction_time").as_double();
            mppi_params.rss_max_accel = this->get_parameter("rss_max_accel").as_double();
            mppi_params.rss_min_brake = this->get_parameter("rss_min_brake").as_double();
            mppi_params.rss_max_brake = this->get_parameter("rss_max_brake").as_double();
            mppi_params.stop_velocity = this->get_parameter("stop_velocity").as_double();
            _mppi.reset(new mppi::MPPI(mppi_params));

            _prev_planning.header.stamp = rclcpp::Time(0);
            _prev_planning.header.frame_id = "map";
            _prev_planning.state = STATE_STANDBY;
            _prev_planning.target_velocity = _target_velocity;
            _prev_planning.obstacle_type = OBJ_NONE;
            _prev_planning.obstacle_d = -1.0;
            _prev_planning.obstacle_dv = 0.0;

            _prev_tfl.header.stamp = rclcpp::Time(0);
            _prev_tfl.header.frame_id = "vehicle";
            _prev_tfl.type = OBJ_NONE;
            _prev_tfl.ground_center.x = 0.0;
            _prev_tfl.ground_center.y = 0.0;
            _prev_tfl.ground_center.z = 0.0;
            _prev_tfl.direction.x = 1.0;
            _prev_tfl.direction.y = 0.0;
            _prev_tfl.direction.z = 0.0;
            _prev_tfl.dims.x = 0.0;
            _prev_tfl.dims.y = 0.0;
            _prev_tfl.dims.z = 0.0;
            _prev_tfl.velocity = 0.0;

            _tfl_input.header.stamp = rclcpp::Time(0);
            _tfl_input.type = OBJ_TFL_NONE;

            // trajectory marker
            _trajectory_marker.id = 1;
            _trajectory_marker.header.stamp = this->get_clock()->now();
            _trajectory_marker.header.frame_id = "map";
            _trajectory_marker.action = visualization_msgs::msg::Marker::ADD;
            _trajectory_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
            _trajectory_marker.pose.orientation.w = 1.0;
            _trajectory_marker.scale.x = 0.5;
            _trajectory_marker.scale.y = 0.5;
            _trajectory_marker.color.a = 0.5f;
            _trajectory_marker.color.r = 0.2f;
            _trajectory_marker.color.g = 1.0f;
            _trajectory_marker.color.b = 0.2f;

            // publishers
            _pub_trajectory = this->create_publisher<msg::Planning>("planning/trajectory", 1);
            _pub_tfl = this->create_publisher<msg::Object3d>("planning/traffic_light", 1);
            _pub_trajectory_marker = this->create_publisher<visualization_msgs::msg::Marker>("viz/planning/trajectory", 1);
            _pub_obj_circles_markers = this->create_publisher<visualization_msgs::msg::MarkerArray>("viz/planning/objects_circles", 2);
            // subscribers
            _sub_status = this->create_subscription<msg::Vehicle>("vehicle/status", 1,
                                                                  std::bind(&PlanningComponent::on_vehicle_status,
                                                                            this, std::placeholders::_1));
            _sub_loc = this->create_subscription<msg::Localization>("localization/localization", 1,
                                                                    std::bind(&PlanningComponent::on_localization,
                                                                              this, std::placeholders::_1));
            _sub_waypoints = this->create_subscription<msg::Path>("map/waypoints", 1,
                                                                  std::bind(&PlanningComponent::on_waypoints,
                                                                            this, std::placeholders::_1));
            _sub_objects3d = this->create_subscription<msg::Objects3d>("perception/objects", 1,
                                                                       std::bind(&PlanningComponent::on_objects3d,
                                                                                 this, std::placeholders::_1));
            _sub_objects2d = this->create_subscription<msg::Objects2d>("perception/camera/objects2d", 1,
                                                                       std::bind(&PlanningComponent::on_objects2d,
                                                                                 this, std::placeholders::_1));
            _sub_tfl_input = this->create_subscription<msg::TrafficLight>("planning/traffic_light/input", 1,
                                                                          std::bind(&PlanningComponent::on_tfl_input,
                                                                                    this, std::placeholders::_1));
            _sub_target_speed = this->create_subscription<msg::TargetSpeed>("voice/target_speed", 1,
                                                                            std::bind(&PlanningComponent::on_target_speed,
                                                                                      this, std::placeholders::_1));
        }

        void PlanningComponent::serve()
        {
            auto status = STATUS_OK;

            _mtx.lock();
            auto loc = _loc;
            auto loc_stamp = loc.header.stamp;
            auto vehicle_steering = _vehicle_steering;
            auto waypoints = _waypoints;
            auto objects3d = _objects3d;
            auto objects2d = _objects2d;
            auto tfl_input = _tfl_input;
            auto target_velocity = _target_velocity;
            _mtx.unlock();

            msg::Planning planning;
            planning.header.stamp = loc_stamp;
            planning.header.frame_id = "map";
            planning.state = _state;
            planning.target_velocity = target_velocity;
            planning.obstacle_type = OBJ_NONE;
            planning.obstacle_d = -1.0;
            planning.obstacle_dv = 0.0;

            // compute dt
            uint64_t now = ros_to_unix_ms_time(loc_stamp);
            double dt = (now - _prev_time) / 1000.0;
            _prev_time = now;

            // match traffic light to map and apply FSM
            auto tfl = traffic_light_match(now, tfl_input, objects2d, waypoints);
            tfl = traffic_light_fsm(loc, _prev_tfl, tfl);
            // transform traffic light into vehicle frame
            auto v_tfl = tfl;
            v_tfl.header.frame_id = "vehicle";
            double cos_theta = cos(loc.yaw);
            double sin_theta = sin(loc.yaw);
            double v_tfl_x = cos_theta * tfl.ground_center.x + sin_theta * tfl.ground_center.y - cos_theta * loc.pose.position.x - sin_theta * loc.pose.position.y;
            double v_tfl_y = -sin_theta * tfl.ground_center.x + cos_theta * tfl.ground_center.y + sin_theta * loc.pose.position.x - cos_theta * loc.pose.position.y;
            double v_tfl_yaw = atan2(tfl.direction.y, tfl.direction.x) + M_PI_2 - loc.yaw;
            v_tfl.ground_center.x = v_tfl_x;
            v_tfl.ground_center.y = v_tfl_y;
            v_tfl.direction.x = cos(v_tfl_yaw);
            v_tfl.direction.y = sin(v_tfl_yaw);
            // add to 3D objects
            objects3d.objects.push_back(v_tfl);

            // build objects circles
            auto objects = get_objects_circles(loc, objects3d, waypoints);

            // objects window
            std::vector<float> __objects;
            _objects_window[_objects_window_index] = std::move(objects);
            if (_objects_window_index < (_objects_window.size() - 1))
            {
                _objects_window_index++;
            }
            else
            {
                _objects_window_index = 0;
            }
            for (size_t i = 0; i < _objects_window.size(); i++)
            {
                if (!_objects_window[i].empty())
                {
                    __objects.reserve(__objects.size() + _objects_window[i].size());
                    __objects.insert(__objects.end(), _objects_window[i].begin(),
                                     _objects_window[i].end());
                }
            }
            size_t nb_objects = __objects.size() / _object_dim;

            // MPPI state
            std::vector<float> __state = {static_cast<float>(loc.pose.position.x),
                                          static_cast<float>(loc.pose.position.y),
                                          static_cast<float>(loc.yaw),
                                          static_cast<float>(vehicle_steering),
                                          static_cast<float>(loc.vel),
                                          static_cast<float>(dt)};

            // MPPI waypoints
            size_t offset_w = 0;
            size_t waypoint_dim = 4;
            std::vector<float> __waypoints;
            __waypoints.resize(waypoints.waypoints.size() * waypoint_dim);
            for (auto &waypoint : waypoints.waypoints)
            {
                __waypoints[offset_w] = waypoint.pos.x;
                __waypoints[offset_w + 1] = waypoint.pos.y;
                __waypoints[offset_w + 2] = waypoint.yaw;
                __waypoints[offset_w + 3] = waypoint.vel;
                offset_w += waypoint_dim;
            }

            // run MPPI
            std::vector<mppi::Waypoint> trajectory = _mppi->run(__state, __waypoints,
                                                                __objects);
            for (auto &w : trajectory)
            {
                nav_msgs::msg::TrajectoryPoint waypoint;
                waypoint.pose.position.x = w.x();
                waypoint.pose.position.y = w.y();
                waypoint.pose.position.z = 0.0;
                auto q = tf2::Quaternion(0.0, 0.0, w.yaw());
                waypoint.pose.orientation.x = q.x();
                waypoint.pose.orientation.y = q.y();
                waypoint.pose.orientation.z = q.z();
                waypoint.pose.orientation.w = q.w();
                waypoint.velocity.linear.x = cos(w.yaw()) * w.vel();
                waypoint.velocity.linear.y = sin(w.yaw()) * w.vel();
                waypoint.velocity.linear.z = 0.0;
                waypoint.acceleration.linear.x = cos(w.yaw()) * w.accel();
                waypoint.acceleration.linear.y = sin(w.yaw()) * w.accel();
                waypoint.acceleration.linear.z = 0.0;
                planning.trajectory.points.push_back(waypoint);
            }

            // TODO use kalman filter for obstacle distance estimation

            // collision checker using direction
            double dir_x = loc.pose.position.x;
            double dir_y = loc.pose.position.y;
            double dir_yaw = loc.yaw;
            if (planning.trajectory.points.size() > 1)
            {
                size_t index = planning.trajectory.points.size() - 1;
                dir_x = planning.trajectory.points[index].pose.position.x;
                dir_y = planning.trajectory.points[index].pose.position.y;
                dir_yaw = tf2::getYaw(planning.trajectory.points[index].pose.orientation);
            }
            size_t offset_o = 0;
            for (size_t i = 0; i < nb_objects; i++)
            {
                double obj_x = __objects[offset_o];
                double obj_y = __objects[offset_o + 1];
                double obj_r = __objects[offset_o + 2];
                double dx = obj_x - loc.pose.position.x;
                double dy = obj_y - loc.pose.position.y;
                double dist = std::sqrt(dx * dx + dy * dy);

                // check collision using direction
                double dir_dist = dir_obj_dist(dir_x, dir_y, dir_yaw, obj_x, obj_y, obj_r);
                if ((dir_dist != -1.0f) && (dir_dist <= obj_r))
                {
                    if ((dist < planning.obstacle_d) || (planning.obstacle_d == -1.0))
                    {
                        planning.obstacle_type = __objects[offset_o + 3];
                        planning.obstacle_d = dist;
                    }
                }

                offset_o += _object_dim;
            }

            // collision checker on trajectory
            for (auto &waypoint : planning.trajectory.points)
            {
                size_t offset_o = 0;
                for (size_t i = 0; i < nb_objects; i++)
                {
                    double dx = __objects[offset_o] - waypoint.pose.position.x;
                    double dy = __objects[offset_o + 1] - waypoint.pose.position.y;
                    double dist = std::sqrt(dx * dx + dy * dy) - __objects[offset_o + 2];

                    if (dist <= 0.0)
                    {
                        dx = __objects[offset_o] - loc.pose.position.x;
                        dy = __objects[offset_o + 1] - loc.pose.position.y;
                        dist = std::sqrt(dx * dx + dy * dy);

                        if ((dist < planning.obstacle_d) || (planning.obstacle_d == -1.0))
                        {
                            planning.obstacle_type = __objects[offset_o + 3];
                            planning.obstacle_d = dist;
                        }
                    }

                    offset_o += _object_dim;
                }
            }

            // compute obstacle dv
            double obstacle_dv = 0.0;
            if ((_prev_planning.obstacle_d != -1.0) && (planning.obstacle_d != -1.0) && (dt > 0.0))
            {
                obstacle_dv = (planning.obstacle_d - _prev_planning.obstacle_d) / dt;
            }

            // moving average of obstacle dv
            _prev_obdv.push_back(obstacle_dv);
            _prev_obdv_sum += obstacle_dv;
            _prev_obdv_sum -= _prev_obdv.front();
            _prev_obdv.pop_front();
            obstacle_dv = _prev_obdv_sum / _obdv_window;
            planning.obstacle_dv = obstacle_dv;

            // check trajectory validity
            bool trajectory_valid = true;
            if (planning.trajectory.points.size() < 1)
            {
                trajectory_valid = false;
                status = STATUS_WARNING;
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 60000, "motion planner produced empty trajectory");
            }

            // compute state
            bool obstacle = planning.obstacle_d != -1.0;
            if (_state == STATE_STANDBY)
            {
                if (trajectory_valid && obstacle)
                {
                    _state = STATE_KEEP_DIST;
                }
                else if (trajectory_valid && !obstacle)
                {
                    _state = STATE_DRIVE;
                }
            }
            else if (_state == STATE_DRIVE)
            {
                if (!trajectory_valid)
                {
                    _state = STATE_STANDBY;
                }
                else if (obstacle)
                {
                    _state = STATE_KEEP_DIST;
                }
            }
            else if (_state == STATE_KEEP_DIST)
            {
                if (trajectory_valid && !obstacle)
                {
                    _state = STATE_DRIVE;
                }
                else if (!trajectory_valid)
                {
                    _state = STATE_STANDBY;
                }
            }
            planning.state = _state;

            // publish planning and traffic light
            _pub_trajectory->publish(planning);
            _pub_tfl->publish(tfl);
            _prev_planning = planning;
            _prev_tfl = tfl;

            // publish trajectory marker
            if (planning.trajectory.points.size() > 0)
            {
                _trajectory_marker.header.stamp = loc_stamp;

                if (planning.trajectory.points.size() > 1)
                {
                    _trajectory_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
                }
                else
                {
                    _trajectory_marker.type = visualization_msgs::msg::Marker::POINTS;
                }

                _trajectory_marker.points.clear();
                for (auto &waypoint : planning.trajectory.points)
                {
                    geometry_msgs::msg::Point point;
                    point.x = waypoint.pose.position.x;
                    point.y = waypoint.pose.position.y;
                    _trajectory_marker.points.push_back(point);
                }

                _pub_trajectory_marker->publish(_trajectory_marker);
            }

            // publish objects circles markers
            _pub_obj_circles_markers->publish(get_obj_circles_markers(__objects, loc));

            // update status
            this->set_status(status);
        }

        msg::Object3d PlanningComponent::traffic_light_match(uint64_t now,
                                                             const msg::TrafficLight &tfl_input,
                                                             const msg::Objects2d &objects,
                                                             const msg::Path &waypoints)
        {
            uint64_t tfl_stamp = now;
            int tfl_type = OBJ_NONE;
            bool tfl_right = true;
            double tfl_x = 0.0;
            double tfl_y = 0.0;
            double tfl_yaw = 0.0;
            double tfl_dim_x = 0.0;
            double tfl_dim_y = 0.0;
            double tfl_dim_z = 0.0;

            // search for closest traffic light from map
            for (auto &waypoint : waypoints.waypoints)
            {
                if (waypoint.tfl)
                {
                    tfl_right = waypoint.tfl_right;
                    tfl_type = OBJ_TFL_NONE;
                    tfl_x = waypoint.pos.x;
                    tfl_y = waypoint.pos.y;
                    tfl_yaw = waypoint.yaw;
                    tfl_dim_x = 4.0;
                    tfl_dim_y = 2.0;
                    tfl_dim_z = 3.0;
                    break;
                }
            }

            // get traffic light status from perception
            double last_img_x = 0.0;
            uint64_t obj_stamp = 0;
            if (objects.objects.size() > 0)
            {
                last_img_x = objects.objects[0].x1;
                obj_stamp = ros_to_unix_ms_time(objects.objects[0].header.stamp);
            }
            for (auto &obj : objects.objects)
            {
                bool relevant = (tfl_type != OBJ_NONE) && ((obj.type == OBJ_TFL_GREEN) || (obj.type == OBJ_TFL_YELLOW) || (obj.type == OBJ_TFL_RED));
                bool match = (tfl_right && (obj.x1 >= last_img_x)) || (!tfl_right && (obj.x1 <= last_img_x));
                if (relevant && match)
                {
                    last_img_x = obj.x1;
                    tfl_stamp = obj_stamp;
                    tfl_type = obj.type;
                }
            }

            // traffic light input override
            if (((tfl_input.type == OBJ_TFL_GREEN) || (tfl_input.type == OBJ_TFL_YELLOW) || (tfl_input.type == OBJ_TFL_RED)) && (tfl_type != OBJ_NONE))
            {
                tfl_stamp = now;
                tfl_type = tfl_input.type;
            }

            msg::Object3d tfl;
            tfl.header.stamp = unix_ms_to_ros_time(tfl_stamp);
            tfl.header.frame_id = "map";
            tfl.type = tfl_type;
            tfl.ground_center.x = tfl_x;
            tfl.ground_center.y = tfl_y;
            tfl.ground_center.z = 0.0;
            tfl.direction.x = cos(tfl_yaw);
            tfl.direction.y = sin(tfl_yaw);
            tfl.direction.z = 0.0;
            tfl.dims.x = tfl_dim_x;
            tfl.dims.y = tfl_dim_y;
            tfl.dims.z = tfl_dim_z;
            tfl.velocity = 0.0;
            return tfl;
        }

        msg::Object3d PlanningComponent::traffic_light_fsm(const msg::Localization &loc,
                                                           const msg::Object3d &p_tfl,
                                                           const msg::Object3d &n_tfl)
        {
            auto time_diff = ros_to_unix_ms_time(n_tfl.header.stamp) - ros_to_unix_ms_time(p_tfl.header.stamp);

            // was none
            if (p_tfl.type == OBJ_NONE)
            {
                return n_tfl;
            }
            // was unknown
            if (p_tfl.type == OBJ_TFL_NONE)
            {
                return n_tfl;
            }
            // was green
            else if (p_tfl.type == OBJ_TFL_GREEN)
            {
                // to green
                if (n_tfl.type == OBJ_TFL_GREEN)
                {
                    return n_tfl;
                }
                // to yellow
                if ((n_tfl.type == OBJ_TFL_YELLOW) && (time_diff > 1000))
                {
                    return n_tfl;
                }
                // to red
                if ((n_tfl.type == OBJ_TFL_RED) && (time_diff > 100))
                {
                    return n_tfl;
                }
                // to unknown
                if ((n_tfl.type == OBJ_TFL_NONE) && (time_diff > 2000))
                {
                    return n_tfl;
                }
                // to none
                if (n_tfl.type == OBJ_NONE)
                {
                    return n_tfl;
                }
            }
            // was yellow
            else if (p_tfl.type == OBJ_TFL_YELLOW)
            {
                // to green
                if ((n_tfl.type == OBJ_TFL_GREEN) && (time_diff > 500))
                {
                    return n_tfl;
                }
                // to yellow
                if (n_tfl.type == OBJ_TFL_YELLOW)
                {
                    return n_tfl;
                }
                // to red
                if ((n_tfl.type == OBJ_TFL_RED) && (time_diff > 100))
                {
                    return n_tfl;
                }
                // to unknown
                if ((n_tfl.type == OBJ_TFL_NONE) && (time_diff > 1500))
                {
                    return n_tfl;
                }
                // to none
                if (n_tfl.type == OBJ_NONE)
                {
                    return n_tfl;
                }
            }
            // was red
            else if (p_tfl.type == OBJ_TFL_RED)
            {
                // to green
                if ((n_tfl.type == OBJ_TFL_GREEN) && (time_diff > 500))
                {
                    return n_tfl;
                }
                // to yellow
                if ((n_tfl.type == OBJ_TFL_YELLOW) && (time_diff > 500))
                {
                    return n_tfl;
                }
                // to red
                if (n_tfl.type == OBJ_TFL_RED)
                {
                    return n_tfl;
                }
                // to unknown
                if ((n_tfl.type == OBJ_TFL_NONE) && (time_diff > 1500))
                {
                    return n_tfl;
                }
                // to none
                if (n_tfl.type == OBJ_NONE)
                {
                    return n_tfl;
                }
            }

            return p_tfl;
        }

        std::vector<float> PlanningComponent::get_objects_circles(const msg::Localization &loc,
                                                                  const msg::Objects3d &objects,
                                                                  const msg::Path &waypoints)
        {
            std::vector<float> obj_circles;
            obj_circles.reserve(objects.objects.size() * 2 * _object_dim);

            for (auto &object : objects.objects)
            {
                if (object.type == OBJ_NONE)
                {
                    continue;
                }
                if (object.type == OBJ_TFL_GREEN)
                {
                    continue;
                }

                // direction angle along max dimension
                double min_dim = 0.0;
                double max_dim = 0.0;
                double theta = 0.0;
                if (object.dims.x > object.dims.y)
                {
                    min_dim = object.dims.y;
                    max_dim = object.dims.x;
                    theta = atan2(object.direction.y, object.direction.x);
                }
                else
                {
                    min_dim = object.dims.x;
                    max_dim = object.dims.y;
                    theta = atan2(object.direction.y, object.direction.x) + M_PI_2;
                }

                // dimensions bounds
                min_dim = std::min(min_dim, 0.1);
                max_dim = std::min(max_dim, 3.5);

                // circle radius
                double R = (min_dim / 2.0) + (_vehicle_width / 2.0) + _margin_up;
                // minimum height covered by the circle
                double h = (min_dim / 2.0) + (_vehicle_width / 2.0) + _margin_down;
                // interdistance between circles centers
                double l = 2.0 * std::sqrt(R * R - h * h);

                // edge point margin
                double edge_m = (min_dim / 2.0) + _margin_up - _margin_down;
                // edge offset for circle center
                double edge_l = std::sqrt((edge_m * edge_m) - (min_dim / 2.0) * (min_dim / 2.0));

                // bottom edge circle center
                double d = 0.0;
                double c_x = object.ground_center.x - (max_dim / 2.0) * cos(theta) + edge_l * cos(theta);
                double c_y = object.ground_center.y - (max_dim / 2.0) * sin(theta) + edge_l * sin(theta);
                d += edge_l;

                while (d < max_dim)
                {
                    // rotation and translation into map frame
                    double x = c_x * cos(loc.yaw) - c_y * sin(loc.yaw) + loc.pose.position.x;
                    double y = c_x * sin(loc.yaw) + c_y * cos(loc.yaw) + loc.pose.position.y;

                    // for (auto& waypoint : waypoints.waypoint()) {
                    //     double dx = x - waypoint.pos.x;
                    //     double dy = y - waypoint.pos.y;
                    //     double dist = std::sqrt(dx * dx + dy * dy) - R;

                    //     if (dist <= 0.0) {
                    //         obj_circles.push_back(x);
                    //         obj_circles.push_back(y);
                    //         obj_circles.push_back(R);
                    //         obj_circles.push_back(object.type);
                    //         break;
                    //     }
                    // }

                    obj_circles.push_back(x);
                    obj_circles.push_back(y);
                    obj_circles.push_back(R);
                    obj_circles.push_back(object.type);

                    c_x += l * cos(theta);
                    c_y += l * sin(theta);
                    d += l;
                }

                if (d >= max_dim)
                {
                    // top edge circle center
                    c_x = object.ground_center.x + (max_dim / 2.0) * cos(theta) - edge_l * cos(theta);
                    c_y = object.ground_center.y + (max_dim / 2.0) * sin(theta) - edge_l * sin(theta);

                    // rotation and translation into map frame
                    double x = c_x * cos(loc.yaw) - c_y * sin(loc.yaw) + loc.pose.position.x;
                    double y = c_x * sin(loc.yaw) + c_y * cos(loc.yaw) + loc.pose.position.y;

                    // for (auto& waypoint : waypoints.waypoint()) {
                    //     double dx = x - waypoint.pos.x;
                    //     double dy = y - waypoint.pos.y;
                    //     double dist = std::sqrt(dx * dx + dy * dy) - R;

                    //     if (dist <= 0.0) {
                    //         obj_circles.push_back(x);
                    //         obj_circles.push_back(y);
                    //         obj_circles.push_back(R);
                    //         obj_circles.push_back(object.type);
                    //         break;
                    //     }
                    // }

                    obj_circles.push_back(x);
                    obj_circles.push_back(y);
                    obj_circles.push_back(R);
                    obj_circles.push_back(object.type);
                }
            }

            return obj_circles;
        }

        visualization_msgs::msg::MarkerArray PlanningComponent::get_obj_circles_markers(const std::vector<float> &objects_circles,
                                                                                        const msg::Localization &loc)
        {
            auto now = loc.header.stamp;
            size_t object_dim = 4;
            size_t nb_circles = objects_circles.size() / object_dim;
            _circles_markers.markers.clear();

            if (_prev_nb_circles > nb_circles)
            {
                visualization_msgs::msg::Marker marker;
                marker.id = -1;
                marker.header.stamp = now;
                marker.header.frame_id = "map";
                marker.ns = "object_circle";
                marker.action = visualization_msgs::msg::Marker::DELETEALL;
                _circles_markers.markers.push_back(marker);
            }
            _prev_nb_circles = nb_circles;

            size_t offset = 0;
            for (size_t i = 0; i < nb_circles; i++)
            {
                visualization_msgs::msg::Marker marker;
                marker.id = i;
                marker.header.stamp = now;
                marker.header.frame_id = "map";
                marker.ns = "object_circle";
                marker.action = visualization_msgs::msg::Marker::ADD;
                marker.type = visualization_msgs::msg::Marker::CYLINDER;
                marker.pose.position.x = objects_circles[offset];
                marker.pose.position.y = objects_circles[offset + 1];
                marker.pose.position.z = 0.0;
                marker.pose.orientation.x = 0.0;
                marker.pose.orientation.y = 0.0;
                marker.pose.orientation.z = 0.0;
                marker.pose.orientation.w = 1.0;
                marker.scale.x = 2.0 * objects_circles[offset + 2]; // diameter of the circle
                marker.scale.y = 2.0 * objects_circles[offset + 2]; // diameter of the circle
                marker.scale.z = 0.05;                              // thickness of the circle
                marker.color.a = 0.7f;
                marker.color.r = 0.95f;
                marker.color.g = 0.95f;
                marker.color.b = 0.95f;
                _circles_markers.markers.push_back(marker);

                offset += object_dim;
            }

            return _circles_markers;
        }

        double PlanningComponent::dir_obj_dist(double x, double y, double yaw,
                                               double obj_x, double obj_y, double obj_r)
        {
            // check object is in front
            double cos_theta = cos(yaw);
            double sin_theta = sin(yaw);
            double w_x = cos_theta * obj_x + sin_theta * obj_y - cos_theta * x - sin_theta * y;
            if (w_x < -obj_r)
            {
                return -1.0f;
            }

            // distance between direction line and object
            double x_0 = x;
            double y_0 = y;
            double x_1 = x + cos_theta;
            double y_1 = y + sin_theta;
            double a = y_0 - y_1;
            double b = x_1 - x_0;
            double c = x_0 * y_1 - x_1 * y_0;
            double dist = std::abs(a * obj_x + b * obj_y + c) / std::sqrt(a * a + b * b);

            return dist;
        }

        void PlanningComponent::on_tfl_input(const msg::TrafficLight &tfl)
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _tfl_input = tfl;
        }

        void PlanningComponent::on_vehicle_status(const msg::Vehicle &status)
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _vehicle_steering = status.steering;
        }

        void PlanningComponent::on_localization(const msg::Localization &loc)
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _loc = loc;
        }

        void PlanningComponent::on_waypoints(const msg::Path &waypoints)
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _waypoints = waypoints;
        }

        void PlanningComponent::on_objects3d(const msg::Objects3d &objects)
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _objects3d = objects;
        }

        void PlanningComponent::on_objects2d(const msg::Objects2d &objects)
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _objects2d = objects;
        }

        void PlanningComponent::on_target_speed(const msg::TargetSpeed &target_speed)
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _target_velocity = target_speed.speed;
        }

    } // namespace planning
} // namespace robocar