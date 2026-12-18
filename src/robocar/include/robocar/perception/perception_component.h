/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include "robocar/core/robocar.h"

#include "ground_segmentation/ground_segmentation.h"

#include <image_transport/image_transport.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <pcl/common/common.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/features/moment_of_inertia_estimation.h>

namespace robocar::perception
{
	class PerceptionComponent : public robocar::Component
	{
	public:
		PerceptionComponent(const std::string& name);

		void serve() override;

	private:
		// params
		uint64_t _pc_timeout = 500;
		uint64_t _camera_timeout = 500;
		double _roi_min_x = 0.0;
		double _roi_max_x = 70.0;
		double _roi_min_y = -20.0;
		double _roi_max_y = 20.0;
		double _roi_min_z = 0.0;
		double _roi_max_z = 5.0;
		double _mesh_size = 4.0;
		double _mesh_overlap = 0.1;
		double _leaf_size = 0.05;
		double _ec_tolerance = 0.35;
		int _ec_min_size = 5;
		int _ec_max_size = 2000;
		bool _use_obb = true;
		double _obj_min_height = 0.25;
		double _cam_f_x = 910.0;
		double _cam_f_y = 910.0;
		double _cam_s = 0.0;
		double _cam_c_x = 640.0;
		double _cam_c_y = 360.0;
		double _cam_tf_x = 0.0;
		double _cam_tf_y = 0.0;
		double _cam_tf_z = 0.0;

		std::atomic<uint64_t> _pc_stamp = 0;
		std::atomic<uint64_t> _camera_stamp = 0;
		std::mutex _mtx_objs;
		msg::Objects3d _objects3d;
		msg::Objects2d _objects2d;
		size_t _prev_nb_objects = 0;

		// 3D clustering
		Eigen::Vector4f _roi_min_point;
		Eigen::Vector4f _roi_max_point;
		double _mesh_step = 1.0;
		int _nb_mesh_x = 0;
		int _nb_mesh_y = 0;
		std::unique_ptr<GroundSegmentation> _ground_segmentation;
		pcl::CropBox<pcl::PointXYZI> _cb;
		pcl::VoxelGrid<pcl::PointXYZI> _vg;
		pcl::search::KdTree<pcl::PointXYZI>::Ptr _tree;
		pcl::EuclideanClusterExtraction<pcl::PointXYZI> _ec;
		pcl::MomentOfInertiaEstimation<pcl::PointXYZI> _moi;
		std::mutex _mtx_pc;
		pcl::PointCloud<pcl::PointXYZI>::Ptr _non_ground;

		// camera matrix
		Eigen::Matrix3f _cam_matrix;

		// publishers
		rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr _pub_non_ground;
		rclcpp::Publisher<msg::Objects3d>::SharedPtr _pub_objects;
		rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr _pub_objects_markers;
		// subscribers
		rclcpp::CallbackGroup::SharedPtr _cg_pc;
		rclcpp::CallbackGroup::SharedPtr _cg_cam_front;
		rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr _sub_pc;
		image_transport::Subscriber _sub_cam_front;
		rclcpp::Subscription<msg::Objects2d>::SharedPtr _sub_objects2d;

		msg::Objects3d detect_objects(const pcl::PointCloud<pcl::PointXYZI>::ConstPtr& pc);
		msg::Objects3d fuse_objects(const msg::Objects3d &objects3d, const msg::Objects2d &objects2d);
		visualization_msgs::msg::MarkerArray get_objects_markers(const msg::Objects3d &objects,
																 size_t prev_nb_objects);

		void on_point_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &r_pc);
		void on_cam_front(const sensor_msgs::msg::Image::ConstSharedPtr &img);
		void on_objects2d(const msg::Objects2d &objects);
	};
}