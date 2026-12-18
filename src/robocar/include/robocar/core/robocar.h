/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include <mutex>

#include "robocar/core/types.h"
#include "robocar/core/messages.h"
#include "robocar/core/component.h"
#include "robocar/core/utils.h"

namespace robocar
{
    class RoboCar
    {
    public:
        RoboCar()
        {
            _launch = std::make_shared<rclcpp::Node>("robocar_launch");

            // get launch group
            _launch->declare_parameter("launch_group", "default");
            auto launch_group = _launch->get_parameter("launch_group").as_string();

            // get launch nodes
            if (!_launch->has_parameter(launch_group))
            {
                _launch->declare_parameter(launch_group, std::vector<std::string>());
            }
            _launch_nodes = _launch->get_parameter(launch_group).as_string_array();
        }

        template <typename T>
        void register_component(const std::string& name)
        {
            auto c_cons = std::function(
                [](const std::string& name)
                { return std::shared_ptr<Component>{new T(name)}; });
            _c_cons_map.insert({name, c_cons});
        }

        template <typename T, typename N>
        void register_component(const std::string name, N arg)
        {
            auto c_cons = std::function(
                [arg](const std::string& name)
                { return std::shared_ptr<Component>{new T(name, arg)}; });
            _c_cons_map.insert({name, c_cons});
        }

        const std::vector<std::string>& get_launch_nodes() const
        {
            return _launch_nodes;
        }

        void spin(bool wait=true)
        {
            stop();
            _executor.reset();
            _components.clear();

            // init executor and components
            _executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
            for (const auto& name : _launch_nodes)
            {
                if ((_c_cons_map.count(name) == 1))
                {
                    auto component = _c_cons_map.at(name)(name);
                    _components[name] = component;
                    _executor->add_node(component->get_node_base_interface());
                }

                else
                {
                    throw std::runtime_error("unregistered component '" + name + "'");
                }
            }

            // start components
            for (auto& component : _components)
            {
                component.second->start();
            }

            // start executor
            if (wait)
            {
                _executor->spin();
            }
            else
            {
                _spin_thread.reset(new std::thread([this]() { _executor->spin(); }));
            }
        }

        void stop()
        {
            // stop executor
            if (_executor)
            {
                _executor->cancel();
            }
            if (_spin_thread)
            {
                if (_spin_thread->joinable())
                {
                    _spin_thread->join();
                }
            }

            // stop components
            for (auto& component : _components)
            {
                component.second->stop();
            }
        }

    private:
        std::shared_ptr<rclcpp::Node> _launch;
        std::vector<std::string> _launch_nodes;
        std::map<std::string, std::function<std::shared_ptr<Component>(const std::string& name)>> _c_cons_map;
        std::map<std::string, std::shared_ptr<Component>> _components;
        std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> _executor;
        std::shared_ptr<std::thread> _spin_thread;
    };
}