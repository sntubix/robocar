/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/simulation/sim_objects_agent.h"

namespace robocar
{
    namespace simulation
    {

        SimObjectAgent::SimObjectAgent(double dim_x, double dim_y, double dim_z,
                                       double gc_x, double gc_y)
        {
            // header
            _object.header.stamp = robocar::utils::unix_ms_to_ros_time(0);
            _object.header.frame_id = "map";
            // type
            _object.type = OBJ_OBSTACLE;
            // ground center
            _object.ground_center.x = gc_x;
            _object.ground_center.y = gc_y;
            _object.ground_center.z = 0.0;
            // direction
            _object.direction.x = 1.0;
            _object.direction.y = 0.0;
            _object.direction.z = 0.0;
            // dims
            _object.dims.x = dim_x;
            _object.dims.y = dim_y;
            _object.dims.z = dim_z;
            // velocity
            _object.velocity = 0.0;

            // distances from ground center
            double l_2 = _object.dims.x / 2;
            double w_2 = _object.dims.y / 2;
            double h = _object.dims.z;
            // bbox points in object frame
            _bbox = std::vector<Eigen::Vector3d>(8);
            _bbox[0] = {l_2, w_2, 0};
            _bbox[1] = {-l_2, w_2, 0};
            _bbox[2] = {-l_2, -w_2, 0};
            _bbox[3] = {l_2, -w_2, 0};
            _bbox[4] = {l_2, w_2, h};
            _bbox[5] = {-l_2, w_2, h};
            _bbox[6] = {-l_2, -w_2, h};
            _bbox[7] = {l_2, -w_2, h};

            // direction angle
            double theta = atan2(_object.direction.y, _object.direction.x);
            double cos_theta = cos(theta);
            double sin_theta = sin(theta);
            // bbox points in map frame
            for (int j = 0; j < _bbox.size(); j++)
            {
                geometry_msgs::msg::Vector3 point;
                point.x = (_bbox[j][0] * cos_theta) - (_bbox[j][1] * sin_theta) + _object.ground_center.x;
                point.y = (_bbox[j][0] * sin_theta) + (_bbox[j][1] * cos_theta) + _object.ground_center.y;
                point.z = _bbox[j][2] + _object.ground_center.z;
                _object.points.push_back(point);
            }
        }

        void SimObjectAgent::update_bbox()
        {
            // normalize direction vector
            double dx = _object.direction.x;
            double dy = _object.direction.y;
            double dz = _object.direction.z;
            double h_len = std::sqrt(dx * dx + dy * dy);
            double len = std::sqrt(dx * dx + dy * dy + dz * dz);

            if (len < 1e-9)
            {
                return;
            }

            double yaw = atan2(dy, dx);
            double pitch = atan2(-dz, h_len);
            double cy = cos(yaw);
            double sy = sin(yaw);
            double cp = cos(pitch);
            double sp = sin(pitch);

            for (int j = 0; j < _bbox.size(); j++)
            {
                double x = _bbox[j][0];
                double y = _bbox[j][1];
                double z = _bbox[j][2];

                // combined rotation matrix R = Rz(yaw) * Ry(pitch)
                double rx = x * (cy * cp) - y * sy + z * (cy * sp);
                double ry = x * (sy * cp) + y * cy + z * (sy * sp);
                double rz = x * (-sp) + z * cp;

                _object.points[j].x = rx + _object.ground_center.x;
                _object.points[j].y = ry + _object.ground_center.y;
                _object.points[j].z = rz + _object.ground_center.z;
            }
        }

        msg::Object3d SimObjectFollow::update(msg::Localization loc, msg::Path waypoints, double dt)
        {
            double dx = _object.ground_center.x - loc.pose.position.x;
            double dy = _object.ground_center.y - loc.pose.position.y;
            double dz = _object.ground_center.z - loc.pose.position.z;
            double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
            double vel = _object.velocity;

            _state_dt += dt;

            if (_state == 0)
            {
                vel = std::min(vel + _accel * dt, _vel);

                // reset if too far
                if (dist >= _max_dist)
                {
                    _object.ground_center.x = loc.pose.position.x;
                    _object.ground_center.y = loc.pose.position.y;
                    _object.ground_center.z = loc.pose.position.z;
                }

                // state fsm
                if (_state_dt > _state_0_period)
                {
                    _state_dt = 0.0;
                    _state = 1;
                }
            }

            else if (_state == 1)
            {
                vel = std::max(vel - _accel * dt, 0.0);

                // state fsm
                if (_state_dt > _state_1_period)
                {
                    _state_dt = 0.0;
                    _state = 0;
                }
            }
            _object.velocity = vel;

            if (waypoints.waypoints.size() > 0)
            {
                double gc_x = _object.ground_center.x;
                double gc_y = _object.ground_center.y;
                double gc_z = _object.ground_center.z;

                // find closest waypoint
                size_t index = 0;
                double min_dist = -1.0;
                for (int i = 0; i < waypoints.waypoints.size(); i++)
                {
                    dx = gc_x - waypoints.waypoints[i].pos.x;
                    dy = gc_y - waypoints.waypoints[i].pos.y;
                    dz = gc_z - waypoints.waypoints[i].pos.z;
                    dist = std::sqrt(dx * dx + dy * dy + dz * dz);

                    if ((dist < min_dist) || (min_dist == -1.0))
                    {
                        min_dist = dist;
                        index = i;
                    }
                }

                // always aim at the next closest waypoint
                if ((index + 1) < waypoints.waypoints.size())
                {
                    index++;
                }

                // move along waypoints
                dx = 0.0;
                dy = 0.0;
                dz = 0.0;
                double disp = 0.0;
                double max_disp = _object.velocity * dt;
                for (size_t i = index; i < waypoints.waypoints.size(); i++)
                {
                    if (i == index)
                    {
                        dx = waypoints.waypoints[index].pos.x - gc_x;
                        dy = waypoints.waypoints[index].pos.y - gc_y;
                        dz = waypoints.waypoints[index].pos.z - gc_z;
                    }
                    else
                    {
                        dx = waypoints.waypoints[i].pos.x - waypoints.waypoints[i - 1].pos.x;
                        dy = waypoints.waypoints[i].pos.y - waypoints.waypoints[i - 1].pos.y;
                        dz = waypoints.waypoints[i].pos.z - waypoints.waypoints[i - 1].pos.z;
                    }
                    dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                    disp += dist;

                    if (disp >= max_disp)
                    {
                        double theta = atan2(dy, dx);
                        double diff = max_disp - (disp - dist);
                        gc_x += std::cos(theta) * diff;
                        gc_y += std::sin(theta) * diff;
                        gc_z += (dist > 0.0) ? (dz * (diff / dist)) : 0.0;
                        break;
                    }

                    gc_x += dx;
                    gc_y += dy;
                    gc_z += dz;
                }

                // update direction
                if ((dx != 0.0) || (dy != 0.0))
                {
                    _object.direction.x = dx;
                    _object.direction.y = dy;
                    _object.direction.z = dz;
                }
                // update ground center
                _object.ground_center.x = gc_x;
                _object.ground_center.y = gc_y;
                _object.ground_center.z = gc_z;

                // update bbox
                this->update_bbox();
            }

            return _object;
        }

        msg::Object3d SimObjectClose::update(msg::Localization loc, msg::Path waypoints, double dt)
        {
            _state_dt += dt;

            if (_state == 0)
            {
                if (waypoints.waypoints.size() > 0)
                {
                    double dx = 0.0;
                    double dy = 0.0;
                    double dz = 0.0;
                    double dist = 0.0;

                    // find closest waypoint to vehicle
                    size_t index_c = 0;
                    double min_dist = -1.0;
                    for (int i = 0; i < waypoints.waypoints.size(); i++)
                    {
                        dx = loc.pose.position.x - waypoints.waypoints[i].pos.x;
                        dy = loc.pose.position.y - waypoints.waypoints[i].pos.y;
                        dz = loc.pose.position.z - waypoints.waypoints[i].pos.z;
                        dist = std::sqrt(dx * dx + dy * dy + dz * dz);

                        if ((dist < min_dist) || (min_dist == -1.0))
                        {
                            min_dist = dist;
                            index_c = i;
                        }
                    }

                    // find waypoint at correct offset distance from vehicle
                    size_t index_o = 0;
                    double prev_x = loc.pose.position.x;
                    double prev_y = loc.pose.position.y;
                    double prev_z = loc.pose.position.z;
                    dist = 0.0;
                    for (int i = index_c; i < waypoints.waypoints.size(); i++)
                    {
                        dx = waypoints.waypoints[i].pos.x - prev_x;
                        dy = waypoints.waypoints[i].pos.y - prev_y;
                        dz = waypoints.waypoints[i].pos.z - prev_z;
                        dist += std::sqrt(dx * dx + dy * dy + dz * dz);

                        if (dist >= _offset_x)
                        {
                            index_o = i;
                            break;
                        }

                        prev_x = waypoints.waypoints[i].pos.x;
                        prev_y = waypoints.waypoints[i].pos.y;
                        prev_z = waypoints.waypoints[i].pos.z;
                    }

                    // align to waypoint direction and vehicle speed
                    _object.direction.x = cos(waypoints.waypoints[index_o].yaw);
                    _object.direction.y = sin(waypoints.waypoints[index_o].yaw);
                    _object.direction.z = 0.0;
                    _object.velocity = std::max(0.0, loc.vel);

                    // move to offset position
                    double pos_yaw = waypoints.waypoints[index_o].yaw + M_PI_2;
                    _object.ground_center.x = waypoints.waypoints[index_o].pos.x + _offset_y * cos(pos_yaw);
                    _object.ground_center.y = waypoints.waypoints[index_o].pos.y + _offset_y * sin(pos_yaw);
                    _object.ground_center.z = waypoints.waypoints[index_o].pos.z;

                    // update bbox
                    this->update_bbox();

                    // state fsm
                    if (_state_dt > _state_0_period)
                    {
                        _state_dt = 0.0;
                        _state = 1;
                    }
                }
            }

            else if (_state == 1)
            {
                double dx = _object.ground_center.x - loc.pose.position.x;
                double dy = _object.ground_center.y - loc.pose.position.y;
                double dz = _object.ground_center.z - loc.pose.position.z;
                double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

                // reset if too far
                if (dist >= _max_dist)
                {
                    _object.ground_center.x = loc.pose.position.x;
                    _object.ground_center.y = loc.pose.position.y;
                    _object.ground_center.z = loc.pose.position.z;
                    _object.velocity = 0.0;
                }

                if (waypoints.waypoints.size() > 0)
                {
                    double gc_x = _object.ground_center.x;
                    double gc_y = _object.ground_center.y;
                    double gc_z = _object.ground_center.z;

                    // find closest waypoint
                    size_t index_c = 0;
                    double min_dist = -1.0;
                    for (int i = 0; i < waypoints.waypoints.size(); i++)
                    {
                        dx = gc_x - waypoints.waypoints[i].pos.x;
                        dy = gc_y - waypoints.waypoints[i].pos.y;
                        dz = gc_z - waypoints.waypoints[i].pos.z;
                        dist = std::sqrt(dx * dx + dy * dy + dz * dz);

                        if ((dist < min_dist) || (min_dist == -1.0))
                        {
                            min_dist = dist;
                            index_c = i;
                        }
                    }

                    // find waypoint at correct offset distance
                    size_t index_o = 0;
                    double prev_x = waypoints.waypoints[index_c].pos.x;
                    double prev_y = waypoints.waypoints[index_c].pos.y;
                    double prev_z = waypoints.waypoints[index_c].pos.z;
                    dist = 0.0;
                    for (int i = index_c; i < waypoints.waypoints.size(); i++)
                    {
                        dx = waypoints.waypoints[i].pos.x - prev_x;
                        dy = waypoints.waypoints[i].pos.y - prev_y;
                        dz = waypoints.waypoints[i].pos.z - prev_z;
                        dist += std::sqrt(dx * dx + dy * dy + dz * dz);
                        index_o = i;

                        if (dist >= _offset_x)
                        {
                            break;
                        }

                        prev_x = waypoints.waypoints[i].pos.x;
                        prev_y = waypoints.waypoints[i].pos.y;
                        prev_z = waypoints.waypoints[i].pos.z;
                    }

                    // check object is near closest waypoint and adjust speed
                    dx = _object.ground_center.x - waypoints.waypoints[index_c].pos.x;
                    dy = _object.ground_center.y - waypoints.waypoints[index_c].pos.y;
                    dz = _object.ground_center.z - waypoints.waypoints[index_c].pos.z;
                    dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                    if (dist < 1.0)
                    {
                        _object.velocity = std::min(_object.velocity + _accel * dt, _vel);
                    }
                    else
                    {
                        _object.velocity = std::max(0.0, loc.vel * 1.2);
                    }

                    // move along waypoints
                    dx = 0.0;
                    dy = 0.0;
                    dz = 0.0;
                    double disp = 0.0;
                    double max_disp = _object.velocity * dt;
                    for (size_t i = index_o; i < waypoints.waypoints.size(); i++)
                    {
                        if (i == index_o)
                        {
                            dx = waypoints.waypoints[index_o].pos.x - gc_x;
                            dy = waypoints.waypoints[index_o].pos.y - gc_y;
                            dz = waypoints.waypoints[index_o].pos.z - gc_z;
                        }
                        else
                        {
                            dx = waypoints.waypoints[i].pos.x - waypoints.waypoints[i - 1].pos.x;
                            dy = waypoints.waypoints[i].pos.y - waypoints.waypoints[i - 1].pos.y;
                            dz = waypoints.waypoints[i].pos.z - waypoints.waypoints[i - 1].pos.z;
                        }
                        dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                        disp += dist;

                        if (disp >= max_disp)
                        {
                            double theta = atan2(dy, dx);
                            double diff = max_disp - (disp - dist);
                            gc_x += std::cos(theta) * diff;
                            gc_y += std::sin(theta) * diff;
                            gc_z += (dist > 0.0) ? (dz * (diff / dist)) : 0.0;
                            break;
                        }

                        gc_x += dx;
                        gc_y += dy;
                        gc_z += dz;
                    }

                    // update direction
                    if ((dx != 0.0) || (dy != 0.0))
                    {
                        _object.direction.x = dx;
                        _object.direction.y = dy;
                        _object.direction.z = dz;
                    }
                    // update ground center
                    _object.ground_center.x = gc_x;
                    _object.ground_center.y = gc_y;
                    _object.ground_center.z = gc_z;
                }

                // update bbox
                this->update_bbox();

                // state fsm
                if (_state_dt > _state_1_period)
                {
                    _state_dt = 0.0;
                    _state = 0;
                }
            }

            return _object;
        }

        SimObjectStatic::SimObjectStatic(double dim_x, double dim_y, double dim_z,
                                         double gc_x, double gc_y, double max_dist)
            : SimObjectAgent(dim_x, dim_y, dim_z, gc_x, gc_y)
        {
            _offset_x = gc_x;
            _offset_y = gc_y;
            _max_dist = max_dist;
        }

        msg::Object3d SimObjectStatic::update(msg::Localization loc, msg::Path waypoints, double dt)
        {
            // object distance from the vehicle
            double dx = _object.ground_center.x - loc.pose.position.x;
            double dy = _object.ground_center.y - loc.pose.position.y;
            double dz = _object.ground_center.z - loc.pose.position.z;
            double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

            // object position along x in vehicle frame
            double cos_theta = cos(loc.yaw);
            double sin_theta = sin(loc.yaw);
            double gc_x = cos_theta * _object.ground_center.x + sin_theta * _object.ground_center.y - cos_theta * loc.pose.position.x - sin_theta * loc.pose.position.y;

            if (((gc_x < -5.0) || (dist >= _max_dist)) && (waypoints.waypoints.size() > 0))
            {
                auto &waypoint = waypoints.waypoints[waypoints.waypoints.size() - 1];

                // update direction
                _object.direction.x = cos(waypoint.yaw);
                _object.direction.y = sin(waypoint.yaw);
                _object.direction.z = 0.0;

                // update ground center
                double theta = waypoint.yaw;
                _object.ground_center.x = waypoint.pos.x + _offset_x * cos(theta) + _offset_y * cos(theta + M_PI_2);
                _object.ground_center.y = waypoint.pos.y + _offset_x * sin(theta) + _offset_y * sin(theta + M_PI_2);
                _object.ground_center.z = waypoint.pos.z;

                // update bbox
                this->update_bbox();
            }

            return _object;
        }

    } // namespace simulation
} // namespace robocar