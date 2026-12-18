/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/simulation/sim_objects_component.h"

namespace robocar
{
    namespace simulation
    {

        SimObjectsComponent::SimObjectsComponent(const std::string& name) : robocar::Component(name)
        {
            // params
            this->declare_parameter("follow_enable", true);
            this->declare_parameter("follow_dim_x", 4.2);
            this->declare_parameter("follow_dim_y", 2.0);
            this->declare_parameter("follow_dim_z", 1.5);
            this->declare_parameter("follow_speed", 10.0);
            this->declare_parameter("follow_accel", 2.0);
            this->declare_parameter("follow_max_dist", 100.0);
            this->declare_parameter("follow_drive_period", 15.0);
            this->declare_parameter("follow_brake_period", 9.0);

            this->declare_parameter("close_enable", false);
            this->declare_parameter("close_dim_x", 4.2);
            this->declare_parameter("close_dim_y", 2.0);
            this->declare_parameter("close_dim_z", 1.5);
            this->declare_parameter("close_offset_x", 14.0);
            this->declare_parameter("close_offset_y", 4.0);
            this->declare_parameter("close_speed", 8.5);
            this->declare_parameter("close_accel", 2.0);
            this->declare_parameter("close_max_dist", 100.0);
            this->declare_parameter("close_wait_period", 10.0);
            this->declare_parameter("close_drive_period", 10.0);

            this->declare_parameter("static_enable", false);
            this->declare_parameter("static_dim_x", 4.2);
            this->declare_parameter("static_dim_y", 2.0);
            this->declare_parameter("static_dim_z", 1.5);
            this->declare_parameter("static_x", 0.0);
            this->declare_parameter("static_y", -0.5);
            this->declare_parameter("static_max_dist", 100.0);

            bool follow_enable = this->get_parameter("follow_enable").as_bool();
            double follow_dim_x = this->get_parameter("follow_dim_x").as_double();
            double follow_dim_y = this->get_parameter("follow_dim_y").as_double();
            double follow_dim_z = this->get_parameter("follow_dim_z").as_double();
            double follow_speed = this->get_parameter("follow_speed").as_double();
            double follow_accel = this->get_parameter("follow_accel").as_double();
            double follow_max_dist = this->get_parameter("follow_max_dist").as_double();
            uint64_t follow_drive_period = this->get_parameter("follow_drive_period").as_double();
            uint64_t follow_brake_period = this->get_parameter("follow_brake_period").as_double();

            bool close_enable = this->get_parameter("close_enable").as_bool();
            double close_dim_x = this->get_parameter("close_dim_x").as_double();
            double close_dim_y = this->get_parameter("close_dim_y").as_double();
            double close_dim_z = this->get_parameter("close_dim_z").as_double();
            double close_offset_x = this->get_parameter("close_offset_x").as_double();
            double close_offset_y = this->get_parameter("close_offset_y").as_double();
            double close_speed = this->get_parameter("close_speed").as_double();
            double close_accel = this->get_parameter("close_accel").as_double();
            double close_max_dist = this->get_parameter("close_max_dist").as_double();
            uint64_t close_wait_period = this->get_parameter("close_wait_period").as_double();
            uint64_t close_drive_period = this->get_parameter("close_drive_period").as_double();

            bool static_enable = this->get_parameter("static_enable").as_bool();
            double static_dim_x = this->get_parameter("static_dim_x").as_double();
            double static_dim_y = this->get_parameter("static_dim_y").as_double();
            double static_dim_z = this->get_parameter("static_dim_z").as_double();
            double static_x = this->get_parameter("static_x").as_double();
            double static_y = this->get_parameter("static_y").as_double();
            double static_max_dist = this->get_parameter("static_max_dist").as_double();

            // init object agents
            if (follow_enable)
            {
                _agents.push_back(std::shared_ptr<SimObjectAgent>{
                    new SimObjectFollow(follow_dim_x, follow_dim_y, follow_dim_z, 0.0, 0.0,
                                        follow_speed, follow_accel, follow_max_dist,
                                        follow_drive_period, follow_brake_period)});
            }
            if (close_enable)
            {
                _agents.push_back(std::shared_ptr<SimObjectAgent>{
                    new SimObjectClose(close_dim_x, close_dim_y, close_dim_z, 0.0, 0.0,
                                       close_offset_x, close_offset_y,
                                       close_speed, close_accel, close_max_dist,
                                       close_wait_period, close_drive_period)});
            }
            if (static_enable)
            {
                _agents.push_back(std::shared_ptr<SimObjectAgent>{
                    new SimObjectStatic(static_dim_x, static_dim_y, static_dim_z,
                                        static_x, static_y, static_max_dist)});
            }

            // publishers
            _pub_objects = this->create_publisher<msg::Objects3d>("perception/objects", 1);
            _pub_objects_markers = this->create_publisher<visualization_msgs::msg::MarkerArray>("viz/perception/objects", 2);
            // subscribers
            _sub_loc = this->create_subscription<msg::Localization>("localization/localization", 1,
                                                                    std::bind(&SimObjectsComponent::on_localization,
                                                                              this, std::placeholders::_1));
            _sub_waypoints = this->create_subscription<msg::Path>("map/waypoints", 1,
                                                                  std::bind(&SimObjectsComponent::on_waypoints,
                                                                            this, std::placeholders::_1));
        }

        void SimObjectsComponent::serve()
        {
            std::unique_lock<std::mutex> lock(_mtx);

            uint64_t now = robocar::utils::ros_to_unix_ms_time(this->get_clock()->now());
            double dt = (now - _prev_time) / 1000.0;
            _prev_time = now;

            // get updated objects from agents
            msg::Objects3d objects;
            size_t i = 0;
            for (auto &agent : _agents)
            {
                auto obj = agent->update(_loc, _waypoints, dt);
                obj.header.stamp = robocar::utils::unix_ms_to_ros_time(now);
                objects.objects.push_back(obj);
                i++;
            }

            // transform into vehicle frame
            for (msg::Object3d &object : objects.objects)
            {
                // header
                object.header.frame_id = "vehicle";

                double cos_theta = cos(-_loc.yaw);
                double sin_theta = sin(-_loc.yaw);

                // direction
                double dir_x = object.direction.x * cos_theta - object.direction.y * sin_theta;
                double dir_y = object.direction.x * sin_theta + object.direction.y * cos_theta;
                object.direction.x = dir_x;
                object.direction.y = dir_y;

                cos_theta = cos(_loc.yaw);
                sin_theta = sin(_loc.yaw);

                // ground center
                double gc_x = cos_theta * object.ground_center.x + sin_theta * object.ground_center.y - cos_theta * _loc.pose.position.x - sin_theta * _loc.pose.position.y;
                double gc_y = -sin_theta * object.ground_center.x + cos_theta * object.ground_center.y + sin_theta * _loc.pose.position.x - cos_theta * _loc.pose.position.y;
                object.ground_center.x = gc_x;
                object.ground_center.y = gc_y;

                // bbox points
                for (geometry_msgs::msg::Vector3 &point : object.points)
                {
                    double x = cos_theta * point.x + sin_theta * point.y - cos_theta * _loc.pose.position.x - sin_theta * _loc.pose.position.y;
                    double y = -sin_theta * point.x + cos_theta * point.y + sin_theta * _loc.pose.position.x - cos_theta * _loc.pose.position.y;
                    point.x = x;
                    point.y = y;
                }
            }

            // publish objects
            _pub_objects->publish(objects);

            // publish objects markers
            _pub_objects_markers->publish(get_objects_markers(objects, _prev_nb_objects));
            _prev_nb_objects = objects.objects.size();
        }

        visualization_msgs::msg::MarkerArray SimObjectsComponent::get_objects_markers(const msg::Objects3d &objects,
                                                                                      size_t prev_nb_objects)
        {
            auto now = this->get_clock()->now();
            size_t nb_objects = objects.objects.size();
            size_t max_nb_objects = std::max(prev_nb_objects, nb_objects);
            visualization_msgs::msg::MarkerArray object_markers;

            for (size_t i = 0; i < max_nb_objects; i++)
            {
                visualization_msgs::msg::Marker bbox;
                bbox.id = i;
                bbox.header.stamp = now;
                bbox.header.frame_id = "vehicle";
                bbox.ns = "objects3d";

                if (i < nb_objects)
                {
                    auto &object = objects.objects[i];
                    bbox.header = object.header;

                    // create bbox
                    geometry_msgs::msg::Point p[24];
                    // ground area
                    // p0 -> p1
                    p[0].x = object.points[0].x;
                    p[0].y = object.points[0].y;
                    p[0].z = object.points[0].z;
                    p[1].x = object.points[1].x;
                    p[1].y = object.points[1].y;
                    p[1].z = object.points[1].z;
                    // p1 -> p2
                    p[2].x = object.points[1].x;
                    p[2].y = object.points[1].y;
                    p[2].z = object.points[1].z;
                    p[3].x = object.points[2].x;
                    p[3].y = object.points[2].y;
                    p[3].z = object.points[2].z;
                    // p2 -> p3
                    p[4].x = object.points[2].x;
                    p[4].y = object.points[2].y;
                    p[4].z = object.points[2].z;
                    p[5].x = object.points[3].x;
                    p[5].y = object.points[3].y;
                    p[5].z = object.points[3].z;
                    // p3 -> p0
                    p[6].x = object.points[3].x;
                    p[6].y = object.points[3].y;
                    p[6].z = object.points[3].z;
                    p[7].x = object.points[0].x;
                    p[7].y = object.points[0].y;
                    p[7].z = object.points[0].z;

                    // top area
                    // p4 -> p5
                    p[8].x = object.points[4].x;
                    p[8].y = object.points[4].y;
                    p[8].z = object.points[4].z;
                    p[9].x = object.points[5].x;
                    p[9].y = object.points[5].y;
                    p[9].z = object.points[5].z;
                    // p5 -> p6
                    p[10].x = object.points[5].x;
                    p[10].y = object.points[5].y;
                    p[10].z = object.points[5].z;
                    p[11].x = object.points[6].x;
                    p[11].y = object.points[6].y;
                    p[11].z = object.points[6].z;
                    // p6 -> p7
                    p[12].x = object.points[6].x;
                    p[12].y = object.points[6].y;
                    p[12].z = object.points[6].z;
                    p[13].x = object.points[7].x;
                    p[13].y = object.points[7].y;
                    p[13].z = object.points[7].z;
                    // p7 -> p4
                    p[14].x = object.points[7].x;
                    p[14].y = object.points[7].y;
                    p[14].z = object.points[7].z;
                    p[15].x = object.points[4].x;
                    p[15].y = object.points[4].y;
                    p[15].z = object.points[4].z;

                    // side areas
                    // p0 -> p4
                    p[16].x = object.points[0].x;
                    p[16].y = object.points[0].y;
                    p[16].z = object.points[0].z;
                    p[17].x = object.points[4].x;
                    p[17].y = object.points[4].y;
                    p[17].z = object.points[4].z;
                    // p3 -> p7
                    p[18].x = object.points[3].x;
                    p[18].y = object.points[3].y;
                    p[18].z = object.points[3].z;
                    p[19].x = object.points[7].x;
                    p[19].y = object.points[7].y;
                    p[19].z = object.points[7].z;
                    // p2 -> p6
                    p[20].x = object.points[2].x;
                    p[20].y = object.points[2].y;
                    p[20].z = object.points[2].z;
                    p[21].x = object.points[6].x;
                    p[21].y = object.points[6].y;
                    p[21].z = object.points[6].z;
                    // p1 -> p5
                    p[22].x = object.points[1].x;
                    p[22].y = object.points[1].y;
                    p[22].z = object.points[1].z;
                    p[23].x = object.points[5].x;
                    p[23].y = object.points[5].y;
                    p[23].z = object.points[5].z;

                    // marker
                    bbox.type = visualization_msgs::msg::Marker::LINE_LIST;
                    bbox.scale.x = 0.2;
                    bbox.color = std_msgs::msg::ColorRGBA();
                    bbox.color.a = 1.0f;
                    bbox.color.r = 0.2f;
                    bbox.color.g = 0.6f;
                    bbox.color.b = 1.0f;
                    for (int j = 0; j < 24; ++j)
                        bbox.points.push_back(p[j]);
                    bbox.pose.orientation.x = 0;
                    bbox.pose.orientation.y = 0;
                    bbox.pose.orientation.z = 0;
                    bbox.pose.orientation.w = 1;
                }
                else
                {
                    bbox.action = bbox.DELETE;
                }

                object_markers.markers.push_back(bbox);
            }

            return object_markers;
        }

        void SimObjectsComponent::on_localization(const msg::Localization &loc)
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _loc = loc;
        }

        void SimObjectsComponent::on_waypoints(const msg::Path &waypoints)
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _waypoints = waypoints;
        }

    } // namespace simulation
} // namespace robocar