/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include <atomic>
#include <functional>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>

#include "robocar/core/types.h"
#include "robocar/core/utils.h"

namespace robocar
{
	class Component : public rclcpp::Node
	{
	public:
		Component(const std::string& name)
			: rclcpp::Node(name, rclcpp::NodeOptions().use_intra_process_comms(true)),
			  _period(get_period())
		{
			_thread_functions.push_back([this]() { _serve(); });
			_pub_status = this->create_publisher<std_msgs::msg::Int32>(name + "/status", 1);
		}

		virtual ~Component()
		{
			this->stop();
		}

		virtual void serve() {};

		void start()
		{
			this->stop();
			_run = true;
			for (const auto& thread_fn : _thread_functions)
			{
				_threads.push_back(std::make_unique<std::thread>(thread_fn));
			}
		}

		void stop()
		{
			_run = false;
			for (auto& thread : _threads)
			{
				if (thread && thread->joinable())
				{
					thread->join();
				}
			}
			_threads.clear();
		}

		uint64_t period()
		{
			return _period;
		}

	protected:
		void set_status(int status)
		{
			_status = status;
		}

		void register_thread(std::function<void()> thread_fn)
		{
			_thread_functions.push_back(std::move(thread_fn));
		}

		bool keep_running()
		{
			return rclcpp::ok() && _run;
		}

	private:
		const uint64_t _period = 0;
		std::atomic<int> _status = STATUS_OK;
		std::atomic<bool> _run = false;
		std::vector<std::function<void()>> _thread_functions;
		std::vector<std::unique_ptr<std::thread>> _threads;
		rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr _pub_status;

		uint64_t get_period()
		{
			if (!this->has_parameter("period"))
			{
				this->declare_parameter("period", 50);
			}
			return this->get_parameter("period").as_int();
		}

		void _serve()
		{
			std_msgs::msg::Int32 s_msg;
			s_msg.data = _status;

			while (keep_running())
			{
				auto start = std::chrono::steady_clock::now();

				serve();
				s_msg.data = _status;
				_pub_status->publish(s_msg);

				auto serve_time = std::chrono::duration_cast<std::chrono::milliseconds>(
					std::chrono::steady_clock::now() - start);
				if (_period > serve_time.count())
				{
					std::this_thread::sleep_for(std::chrono::milliseconds(_period - serve_time.count()));
				}
			}
		}
	};
}