/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/perception/perception_component.h"

#include <pcl/filters/extract_indices.h>
#include <pcl_conversions/pcl_conversions.h>

using namespace robocar::perception;

PerceptionComponent::PerceptionComponent(const std::string& name) : robocar::Component(name)
{
	// params
	this->declare_parameter("lidar_timeout", 500);
	this->declare_parameter("camera_timeout", 500);
	this->declare_parameter("roi_min_x", 2.0);
	this->declare_parameter("roi_max_x", 55.0);
	this->declare_parameter("roi_min_y", -10.0);
	this->declare_parameter("roi_max_y", 10.0);
	this->declare_parameter("roi_min_z", 0.3);
	this->declare_parameter("roi_max_z", 3.0);
	this->declare_parameter("mesh_size", 2.0);
	this->declare_parameter("mesh_overlap", 0.1);
	this->declare_parameter("leaf_size", 0.05);
	this->declare_parameter("ec_tolerance", 0.45);
	this->declare_parameter("ec_min_size", 4);
	this->declare_parameter("ec_max_size", 2500);
	this->declare_parameter("use_obb", false);
	this->declare_parameter("obj_min_height", 0.1);
	this->declare_parameter("cam_f_x", 910.0);
	this->declare_parameter("cam_f_y", 910.0);
	this->declare_parameter("cam_s", 0.0);
	this->declare_parameter("cam_c_x", 640.0);
	this->declare_parameter("cam_c_y", 360.0);
	this->declare_parameter("cam_tf_x", 0.0);
	this->declare_parameter("cam_tf_y", 0.0);
	this->declare_parameter("cam_tf_z", 0.0);

	_pc_timeout = std::max(static_cast<int>(this->get_parameter("lidar_timeout").as_int()), 0);
	_camera_timeout = std::max(static_cast<int>(this->get_parameter("camera_timeout").as_int()), 0);
	_roi_min_x = this->get_parameter("roi_min_x").as_double();
	_roi_max_x = this->get_parameter("roi_max_x").as_double();
	if (_roi_max_x <= _roi_min_x)
	{
		throw std::invalid_argument("'roi_max_x' must be greater than 'roi_min_x'");
	}
	_roi_min_y = this->get_parameter("roi_min_y").as_double();
	_roi_max_y = this->get_parameter("roi_max_y").as_double();
	if (_roi_max_y <= _roi_min_y)
	{
		throw std::invalid_argument("'roi_max_y' must be greater than 'roi_min_y'");
	}
	_roi_min_z = this->get_parameter("roi_min_z").as_double();
	_roi_max_z = this->get_parameter("roi_max_z").as_double();
	if (_roi_max_z <= _roi_min_z)
	{
		throw std::invalid_argument("'roi_max_z' must be greater than 'roi_min_z'");
	}
	_mesh_size = this->get_parameter("mesh_size").as_double();
	if (_mesh_size <= 0.0)
	{
		throw std::invalid_argument("'mesh_size' must be > 0.0");
	}
	_mesh_overlap = this->get_parameter("mesh_overlap").as_double();
	if ((_mesh_overlap <= 0.0) || (_mesh_overlap >= 1.0))
	{
		throw std::invalid_argument("'mesh_overlap' must belong to ]0.0, 1.0[");
	}
	_leaf_size = this->get_parameter("leaf_size").as_double();
	if (_leaf_size <= 0.0)
	{
		throw std::invalid_argument("'leaf_size' must be > 0.0");
	}
	_ec_tolerance = this->get_parameter("ec_tolerance").as_double();
	if (_ec_tolerance <= 0.0)
	{
		throw std::invalid_argument("'ec_tolerance' must be > 0.0");
	}
	_ec_min_size = this->get_parameter("ec_min_size").as_int();
	if (_ec_min_size <= 0)
	{
		throw std::invalid_argument("'ec_min_size' must be > 0");
	}
	_ec_max_size = this->get_parameter("ec_max_size").as_int();
	if (_ec_max_size <= 0)
	{
		throw std::invalid_argument("'ec_max_size' must be > 0");
	}
	if (_ec_max_size <= _ec_min_size)
	{
		throw std::invalid_argument("'ec_max_size' must be greater than 'ec_min_size'");
	}
	_use_obb = this->get_parameter("use_obb").as_bool();
	_obj_min_height = this->get_parameter("obj_min_height").as_double();
	if (_obj_min_height <= 0.0)
	{
		throw std::invalid_argument("'obj_min_height' must be > 0.0");
	}
	_cam_f_x = this->get_parameter("cam_f_x").as_double();
	if (_cam_f_x <= 0.0)
	{
		throw std::invalid_argument("'cam_f_x' must be > 0.0");
	}
	_cam_f_y = this->get_parameter("cam_f_y").as_double();
	if (_cam_f_y <= 0.0)
	{
		throw std::invalid_argument("'cam_f_y' must be > 0.0");
	}
	_cam_s = this->get_parameter("cam_s").as_double();
	_cam_c_x = this->get_parameter("cam_c_x").as_double();
	_cam_c_y = this->get_parameter("cam_c_y").as_double();
	_cam_tf_x = this->get_parameter("cam_tf_x").as_double();
	_cam_tf_y = this->get_parameter("cam_tf_y").as_double();
	_cam_tf_z = this->get_parameter("cam_tf_z").as_double();

	// init ROI filter and downsampling
	_roi_min_point = Eigen::Vector4f(_roi_min_x, _roi_min_y, _roi_min_z, 1);
	_roi_max_point = Eigen::Vector4f(_roi_max_x, _roi_max_y, _roi_max_z, 1);
	_cb.setMin(_roi_min_point);
	_cb.setMax(_roi_max_point);
	_vg.setLeafSize(_leaf_size, _leaf_size, _leaf_size);

	// init mesh grid
	_mesh_step = _mesh_size * (1.0 - _mesh_overlap);
	_nb_mesh_x = static_cast<int>(std::ceil((_roi_max_x - _roi_min_x) / _mesh_step));
	_nb_mesh_y = static_cast<int>(std::ceil((_roi_max_y - _roi_min_y) / _mesh_step));

	// init ground segmentation
	GroundSegmentationParams gs_params;
	_ground_segmentation = std::make_unique<GroundSegmentation>(gs_params);

	// init euclidean clustering
	_tree = std::make_shared<pcl::search::KdTree<pcl::PointXYZI>>();
	_ec.setClusterTolerance(_ec_tolerance);
	_ec.setMinClusterSize(_ec_min_size);
	_ec.setMaxClusterSize(_ec_max_size);
	_ec.setSearchMethod(_tree);

	// init camera matrix
	_cam_matrix = Eigen::Matrix3f({
		{static_cast<float>(_cam_f_x), static_cast<float>(_cam_s), static_cast<float>(_cam_c_x)},
		{0.0f, static_cast<float>(_cam_f_y), static_cast<float>(_cam_c_y)},
		{0.0f, 0.0f, 1.0f}
	});

	// publishers
	_pub_non_ground = this->create_publisher<sensor_msgs::msg::PointCloud2>("perception/lidar/non_ground", 1);
	_pub_objects = this->create_publisher<msg::Objects3d>("perception/objects", 1);
	_pub_objects_markers = this->create_publisher<visualization_msgs::msg::MarkerArray>("viz/perception/objects", 2);
	// subscribers
	rclcpp::SubscriptionOptions sub_options;
	_cg_pc = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
	sub_options.callback_group = _cg_pc;
	_sub_pc = this->create_subscription<sensor_msgs::msg::PointCloud2>("sensors/lidar/points",
														 rclcpp::SensorDataQoS().keep_last(1),
														 std::bind(&PerceptionComponent::on_point_cloud,
																   this, std::placeholders::_1), sub_options);
	sub_options.callback_group = _cg_cam_front;
	_sub_cam_front = image_transport::create_subscription(*this, "sensors/cam_front",
                                                          std::bind(&PerceptionComponent::on_cam_front, this, std::placeholders::_1),
                                                          "raw", rclcpp::SensorDataQoS().keep_last(1), sub_options);
	_sub_objects2d = this->create_subscription<msg::Objects2d>("perception/camera/objects2d", 1,
                                                               std::bind(&PerceptionComponent::on_objects2d,
                                                                         this, std::placeholders::_1));
}

void PerceptionComponent::serve()
{
	auto now = robocar::utils::ros_to_unix_ms_time(this->get_clock()->now());
	auto status = STATUS_OK;
	msg::Objects3d objects;

	// check LiDAR point cloud stamp
	if ((_pc_timeout > 0) && ((now - _pc_stamp) > _pc_timeout))
	{
		status = STATUS_ERROR;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "LiDAR timeout");
	}
	else
	{
		pcl::PointCloud<pcl::PointXYZI>::ConstPtr non_ground;
		{
			std::lock_guard<std::mutex> lock(_mtx_pc);

			if (_non_ground)
			{
				non_ground = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>(*_non_ground);
			}
		}

		if (non_ground && (!non_ground->empty()))
		{
			// detect 3D objects
			objects = detect_objects(non_ground);

			// publish filtered point cloud
			sensor_msgs::msg::PointCloud2 pc_msg;
			pcl::toROSMsg(*non_ground, pc_msg);
			_pub_non_ground->publish(pc_msg);
		}
	}

	// check camera stamp
	if ((_camera_timeout > 0) && ((now - _camera_stamp) > _camera_timeout))
	{
		status = STATUS_ERROR;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "camera timeout");
	}
	else
	{
		msg::Objects2d objects2d;
		{
			std::lock_guard<std::mutex> lock(_mtx_objs);
			objects2d = _objects2d;
		}

		// fuse 3D and 2D objects
		objects = fuse_objects(objects, objects2d);
	}

	// publish objects and markers
	_pub_objects->publish(objects);
	_pub_objects_markers->publish(get_objects_markers(objects, _prev_nb_objects));
	_prev_nb_objects = objects.objects.size();

	this->set_status(status);
}

msg::Objects3d PerceptionComponent::detect_objects(const pcl::PointCloud<pcl::PointXYZI>::ConstPtr& pc)
{
	// TODO fix poor performance, also affecting cam message rate?, use voxels?

	msg::Objects3d objects;

	std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> cloud_clusters;
	double point_x = _roi_min_x;
	for (int i=0; i < _nb_mesh_x; i++)
	{
		double point_y = _roi_min_y;
		for (int j=0; j < _nb_mesh_y; j++)
		{
			// msg::Object3d object;

			// // header
			// object.header.stamp = this->get_clock()->now();
			// object.header.frame_id = "vehicle";
			// // type
			// object.type = OBJ_NONE;
			// // ground center
			// object.ground_center.x = point_x + _mesh_size / 2.0;
			// object.ground_center.y = point_y + _mesh_size / 2.0;
			// object.ground_center.z = _roi_min_z;
			// // direction
			// object.direction.x = 1.0;
			// object.direction.y = 0.0;
			// object.direction.z = 0.0;
			// // dims
			// object.dims.x = _mesh_size;
			// object.dims.y = _mesh_size;
			// object.dims.z = _roi_max_z - _roi_min_z;
			// // velocity
			// object.velocity = 0.0;

			// // distances from ground center
			// double l_2 = object.dims.x / 2;
			// double w_2 = object.dims.y / 2;
			// double h = object.dims.z;
			// // compute bbox points in object frame
			// std::vector<Eigen::Vector3d> bbox(8);
			// bbox[0] = {l_2, w_2, 0};
			// bbox[1] = {-l_2, w_2, 0};
			// bbox[2] = {-l_2, -w_2, 0};
			// bbox[3] = {l_2, -w_2, 0};
			// bbox[4] = {l_2, w_2, h};
			// bbox[5] = {-l_2, w_2, h};
			// bbox[6] = {-l_2, -w_2, h};
			// bbox[7] = {l_2, -w_2, h};

			// // direction angle
			// double theta = atan2(object.direction.y, object.direction.x);
			// double cos_theta = cos(theta);
			// double sin_theta = sin(theta);
			// // rotation and translation into vehicle frame
			// for (int j = 0; j < bbox.size(); j++)
			// {
			// 	geometry_msgs::msg::Vector3 point;
			// 	point.x = (bbox[j][0] * cos_theta) - (bbox[j][1] * sin_theta) + object.ground_center.x;
			// 	point.y = (bbox[j][0] * sin_theta) + (bbox[j][1] * cos_theta) + object.ground_center.y;
			// 	point.z = bbox[j][2] + object.ground_center.z;
			// 	object.points.push_back(point);
			// }

			// // add object
			// objects.objects.push_back(object);

			// extract subset point cloud
			pcl::PointCloud<pcl::PointXYZI>::Ptr sub_cloud(new pcl::PointCloud<pcl::PointXYZI>);
			pcl::CropBox<pcl::PointXYZI> crop_box;
			crop_box.setInputCloud(pc);
			crop_box.setMin(Eigen::Vector4f(point_x, point_y, _roi_min_z, 1));
			crop_box.setMax(Eigen::Vector4f(point_x + _mesh_size, point_y + _mesh_size, _roi_max_z, 1));
			crop_box.filter(*sub_cloud);

			// euclidean clustering
			std::vector<pcl::PointIndices> cluster_indices;
			_ec.setInputCloud(sub_cloud);
			_ec.extract(cluster_indices);
			for (const auto &indices : cluster_indices)
			{
				auto cloud_cluster = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
				for (const auto &idx : indices.indices)
				{
					cloud_cluster->push_back((*sub_cloud)[idx]);
				}
				cloud_clusters.push_back(cloud_cluster);
			}

			point_y += _mesh_step;
		}

		point_x += _mesh_step;
	}

	// build objects from clusters
	for (auto &cluster : cloud_clusters)
	{
		pcl::PointXYZI min_point, max_point, position;
		Eigen::Matrix3f rotational_matrix;
		Eigen::Vector3f dir_major, dir_middle, dir_minor;

		// compute oriented bounding boxes
    	_moi.setInputCloud(cluster);
    	_moi.compute();
		if (_use_obb)
		{
			_moi.getOBB(min_point, max_point, position, rotational_matrix);
		}
		else
		{
			_moi.getAABB(min_point, max_point);
		}
    	_moi.getEigenVectors(dir_major, dir_middle, dir_minor);
		double length = max_point.x - min_point.x;
    	double width  = max_point.y - min_point.y;
    	double height = max_point.z - min_point.z;

		// skip objects that are too small
    	if (height < _obj_min_height)
			continue;

    	msg::Object3d object;
    	object.header.stamp = robocar::utils::unix_ms_to_ros_time(pc->header.stamp / 1000);
    	object.header.frame_id = pc->header.frame_id;
    	object.type = OBJ_OBSTACLE;

		// centroid
		Eigen::Vector3f centroid;
		if (_use_obb)
		{
			centroid = Eigen::Vector3f(position.x, position.y, position.z);
		}
		else
		{
			centroid = Eigen::Vector3f((min_point.x + max_point.x) / 2.0,
									   (min_point.y + max_point.y) / 2.0,
									   (min_point.z + max_point.z) / 2.0);
		}

    	// ground center
    	object.ground_center.x = centroid.x();
    	object.ground_center.y = centroid.y();
    	object.ground_center.z = centroid.z() - height / 2.0;

    	// direction
		if (_use_obb)
		{
			object.direction.x = dir_major(0);
    		object.direction.y = dir_major(1);
    		object.direction.z = dir_major(2);
		}
		else
		{
			object.direction.x = 1.0;
    		object.direction.y = 0.0;
    		object.direction.z = 0.0;
		}

    	// dims
    	object.dims.x = length;
    	object.dims.y = width;
    	object.dims.z = height;

		// velocity
    	object.velocity = 0.0;

    	// bbox points
		if (_use_obb)
		{
			std::array<Eigen::Vector3f, 8> local_points = {{
        		Eigen::Vector3f( length/2,  width/2,  height/2),
        		Eigen::Vector3f(-length/2,  width/2,  height/2),
        		Eigen::Vector3f(-length/2, -width/2,  height/2),
        		Eigen::Vector3f( length/2, -width/2,  height/2),
        		Eigen::Vector3f( length/2,  width/2, -height/2),
        		Eigen::Vector3f(-length/2,  width/2, -height/2),
        		Eigen::Vector3f(-length/2, -width/2, -height/2),
        		Eigen::Vector3f( length/2, -width/2, -height/2)
    		}};

			object.points.reserve(local_points.size());
    		for (const auto& local_point : local_points)
    		{
				// transform to vehicle frame
        		Eigen::Vector3f tf_point = centroid + rotational_matrix * local_point;
        		geometry_msgs::msg::Vector3 point;
        		point.x = tf_point.x();
        		point.y = tf_point.y();
        		point.z = tf_point.z();
        		object.points.push_back(point);
    		}
		}
		else
		{
			std::array<Eigen::Vector3f, 8> local_points = {{
				{ max_point.x, max_point.y, max_point.z },
				{ min_point.x, max_point.y, max_point.z },
				{ min_point.x, min_point.y, max_point.z },
				{ max_point.x, min_point.y, max_point.z },
				{ max_point.x, max_point.y, min_point.z },
				{ min_point.x, max_point.y, min_point.z },
				{ min_point.x, min_point.y, min_point.z },
				{ max_point.x, min_point.y, min_point.z }
			}};

			object.points.reserve(local_points.size());
    		for (const auto& local_point : local_points)
    		{
        		geometry_msgs::msg::Vector3 point;
        		point.x = local_point.x();
        		point.y = local_point.y();
        		point.z = local_point.z();
        		object.points.push_back(point);
    		}
		}

    	objects.objects.push_back(object);
	}

	return objects;
}

msg::Objects3d PerceptionComponent::fuse_objects(const msg::Objects3d &objects3d,
												 const msg::Objects2d &objects2d)
{
	for (auto& object : objects3d.objects)
	{
		std::vector<Eigen::Vector3f> points_2d;
		for (auto& point : object.points)
		{
			// transform 3D points into 3D camera frame (no rotation assumed, only translation)
			// axes are shifted to adjust for camera coordinate system
			auto cam_point_3d = Eigen::Vector3f(point.y - _cam_tf_y,
												point.z - _cam_tf_z,
												point.x - _cam_tf_x);

			// project 3D camera points into 2D camera plane
			Eigen::Vector3f point_2d = _cam_matrix * cam_point_3d;
			// TODO put origin at top left corner

			points_2d.push_back(point_2d);
		}

		double x_min = -1.0;
		double x_max = -1.0;
		double y_min = -1.0;
		double y_max = -1.0;
		for (auto& point : points_2d)
		{
			// find (x_min, y_min) and (x_max, y_max)
			// TODO	
		}
	}

	// match objects
	// TODO

	return objects3d;
}

visualization_msgs::msg::MarkerArray PerceptionComponent::get_objects_markers(const msg::Objects3d &objects,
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

void PerceptionComponent::on_point_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &r_pc)
{
	// save point cloud stamp
	_pc_stamp = robocar::utils::ros_to_unix_ms_time(r_pc->header.stamp);

	// convert to pcl
	auto pc = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
	pcl::fromROSMsg(*r_pc, *pc);
	if (pc->empty())
	{
		return;
	}

	// ground segmentation
	auto gs_indices = std::make_shared<std::vector<int>>();
	_ground_segmentation->segment(*pc, gs_indices.get());
	auto non_ground = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
	for (int i = 0; i < gs_indices->size(); i++)
	{
		if (gs_indices->at(i) == 0)
			non_ground->push_back(pc->at(i));
	}

	// extract non-ground
	// auto non_ground = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
	// auto non_ground_idx = std::make_shared<pcl::PointIndices>();
	// non_ground_idx->indices.reserve(pc->size());
	// for (size_t i = 0; i < gs_indices->size(); i++) {
	// 	if (gs_indices->at(i) == 0)
	// 	{
	// 		non_ground_idx->indices.push_back(i);
	// 	}
	// }
	// pcl::ExtractIndices<pcl::PointXYZI> ex;
	// ex.setInputCloud(pc);
	// ex.setIndices(non_ground_idx);
	// ex.filter(*non_ground);

	non_ground->header.frame_id = r_pc->header.frame_id;
	non_ground->header.stamp = robocar::utils::ros_to_unix_ms_time(r_pc->header.stamp) * 1000;

	// ROI filter
	_cb.setInputCloud(non_ground);
	_cb.filter(*non_ground);

	// downsampling
	_vg.setInputCloud(non_ground);
	_vg.filter(*non_ground);

	{
		std::lock_guard<std::mutex> lock(_mtx_pc);
		_non_ground = non_ground;
  	}
}

void PerceptionComponent::on_cam_front(const sensor_msgs::msg::Image::ConstSharedPtr &img)
{
	_camera_stamp = robocar::utils::ros_to_unix_ms_time(img->header.stamp);
}

void PerceptionComponent::on_objects2d(const msg::Objects2d &objects)
{
	std::lock_guard<std::mutex> lock(_mtx_objs);
	_objects2d = objects;
}
