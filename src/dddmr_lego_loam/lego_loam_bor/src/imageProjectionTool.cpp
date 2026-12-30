// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <random>
#include <set>
#include <boost/circular_buffer.hpp>
#include "imageProjectionTool.h"

using std::placeholders::_1;

ImageProjectionTool::ImageProjectionTool(std::string name, Channel<ProjectionOut>& output_channel)
    : Node(name), pc_valid_(false), _output_channel(output_channel), first_frame_processed_(0), got_baselink2sensor_tf_(false), has_new_cloud_(false)
{

  //supress the no intensity found log
  pcl::console::setVerbosityLevel(pcl::console::L_ERROR);
  clock_ = this->get_clock();
  yaw_correction_ = 0.0;
  pitch_correction_ = 0.0;
  last_save_depth_img_time_ = 0;
  sensor_install_pitch_ = 0.0;
  is_trt_engine_exist_ = false;
  tf_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  _pub_projected_image = this->create_publisher<sensor_msgs::msg::Image>("projected_image", 1);
  _pub_projected_selected_image = this->create_publisher<sensor_msgs::msg::Image>("projected_selected_image", 1);
  pub_merged_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("merged_cloud", 1);
  _pub_selected_points = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "point_cloud_selection/selected_points",
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  
  pub_annotated_img_ = this->create_publisher<sensor_msgs::msg::Image>("annotated_image", 1);
  
  declare_parameter("laser.num_vertical_scans", rclcpp::ParameterValue(0));
  this->get_parameter("laser.num_vertical_scans", _vertical_scans);
  RCLCPP_INFO(this->get_logger(), "laser.num_vertical_scans: %d", _vertical_scans);
  
  declare_parameter("laser.num_horizontal_scans", rclcpp::ParameterValue(0));
  this->get_parameter("laser.num_horizontal_scans", _horizontal_scans);
  RCLCPP_INFO(this->get_logger(), "laser.num_horizontal_scans: %d", _horizontal_scans);
  
  //@get this assign as earliest
  cloud_size_ = _vertical_scans * _horizontal_scans;

  declare_parameter("laser.scan_period", rclcpp::ParameterValue(0.1));
  this->get_parameter("laser.scan_period", _scan_period);
  RCLCPP_INFO(this->get_logger(), "laser.scan_period: %.2f", _scan_period);
  
  declare_parameter("laser.vertical_angle_bottom", rclcpp::ParameterValue(0.0));
  this->get_parameter("laser.vertical_angle_bottom", _ang_bottom);
  RCLCPP_INFO(this->get_logger(), "laser.vertical_angle_bottom: %.2f", _ang_bottom);

  float vertical_angle_top;
  declare_parameter("laser.vertical_angle_top", rclcpp::ParameterValue(0.0));
  this->get_parameter("laser.vertical_angle_top", vertical_angle_top);
  RCLCPP_INFO(this->get_logger(), "laser.vertical_angle_top: %.2f", vertical_angle_top);

  _ang_resolution_X = (M_PI*2) / (_horizontal_scans);
  _ang_resolution_Y = DEG_TO_RAD*(vertical_angle_top - _ang_bottom) / float(_vertical_scans-1);
  _ang_bottom = -( _ang_bottom - 0.1) * DEG_TO_RAD;
  
  declare_parameter("imageProjection.segment_theta", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.segment_theta", _segment_theta);
  RCLCPP_INFO(this->get_logger(), "imageProjection.segment_theta: %.2f", _segment_theta);
  _segment_theta *= DEG_TO_RAD;
  
  declare_parameter("imageProjection.segment_valid_point_num", rclcpp::ParameterValue(0));
  this->get_parameter("imageProjection.segment_valid_point_num", _segment_valid_point_num);
  RCLCPP_INFO(this->get_logger(), "imageProjection.segment_valid_point_num: %d", _segment_valid_point_num);
  
  declare_parameter("imageProjection.segment_valid_line_num", rclcpp::ParameterValue(0));
  this->get_parameter("imageProjection.segment_valid_line_num",_segment_valid_line_num);
  RCLCPP_INFO(this->get_logger(), "imageProjection.segment_valid_line_num: %d", _segment_valid_line_num);

  declare_parameter("laser.odom_type", rclcpp::ParameterValue(""));
  this->get_parameter("laser.odom_type", odom_type_);
  RCLCPP_INFO(this->get_logger(), "laser.odom_type: %s", odom_type_.c_str());
  
  declare_parameter("laser.base_ground_frame", rclcpp::ParameterValue("base_link"));
  this->get_parameter("laser.base_ground_frame", base_ground_frame_);
  RCLCPP_INFO(this->get_logger(), "laser.base_ground_frame: %s", base_ground_frame_.c_str());

  declare_parameter("laser.odom_child_frame", rclcpp::ParameterValue(base_ground_frame_));
  this->get_parameter("laser.odom_child_frame", odom_child_frame_);
  RCLCPP_INFO(this->get_logger(), "laser.odom_child_frame: %s", odom_child_frame_.c_str());

  declare_parameter("laser.projection_reference_frame", rclcpp::ParameterValue(""));
  this->get_parameter("laser.projection_reference_frame", projection_reference_frame_);
  if (projection_reference_frame_.empty()) {
    projection_reference_frame_ = odom_child_frame_;
  }
  RCLCPP_INFO(this->get_logger(), "laser.projection_reference_frame: %s", projection_reference_frame_.c_str());
  
  declare_parameter("imageProjection.maximum_detection_range", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.maximum_detection_range", _maximum_detection_range);
  RCLCPP_INFO(this->get_logger(), "imageProjection.maximum_detection_range: %.2f", _maximum_detection_range);

  declare_parameter("imageProjection.minimum_detection_range", rclcpp::ParameterValue(0.3));
  this->get_parameter("imageProjection.minimum_detection_range", _minimum_detection_range);
  RCLCPP_INFO(this->get_logger(), "imageProjection.minimum_detection_range: %.2f", _minimum_detection_range);

  declare_parameter("imageProjection.distance_for_patch_between_rings", rclcpp::ParameterValue(1.0));
  this->get_parameter("imageProjection.distance_for_patch_between_rings", distance_for_patch_between_rings_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.distance_for_patch_between_rings: %.2f", distance_for_patch_between_rings_);

  declare_parameter("imageProjection.to_fa", rclcpp::ParameterValue(true));
  this->get_parameter("imageProjection.to_fa", to_fa_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.to_fa: %d", to_fa_);
  
  declare_parameter("imageProjection.time_step_between_depth_image", rclcpp::ParameterValue(0.5));
  this->get_parameter("imageProjection.time_step_between_depth_image", time_step_between_depth_image_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.time_step_between_depth_image: %.2f", time_step_between_depth_image_);

  declare_parameter("imageProjection.stitcher_num", rclcpp::ParameterValue(0));
  this->get_parameter("imageProjection.stitcher_num", stitcher_num_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.stitcher_num: %d", stitcher_num_);
  stitcher_num_ = std::max(stitcher_num_, 1);

  declare_parameter("imageProjection.ground_fov_bottom", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ground_fov_bottom", ground_fov_bottom_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ground_fov_bottom: %.6f", ground_fov_bottom_);

  declare_parameter("imageProjection.ground_fov_top", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ground_fov_top", ground_fov_top_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ground_fov_top: %.6f", ground_fov_top_);

  declare_parameter("imageProjection.ground_positive_start", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ground_positive_start", ground_positive_start_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ground_positive_start: %.6f", ground_positive_start_);

  declare_parameter("imageProjection.ground_positive_stop", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ground_positive_stop", ground_positive_stop_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ground_positive_stop: %.6f", ground_positive_stop_);

  declare_parameter("imageProjection.ground_negative_start", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ground_negative_start", ground_negative_start_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ground_negative_start: %.6f", ground_negative_start_);

  declare_parameter("imageProjection.ground_negative_stop", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ground_negative_stop", ground_negative_stop_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ground_negative_stop: %.6f", ground_negative_stop_);
  
  //@ ignore this region
  declare_parameter("imageProjection.ignore_fov_bottom", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ignore_fov_bottom", ignore_fov_bottom_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ignore_fov_bottom: %.6f", ignore_fov_bottom_);

  declare_parameter("imageProjection.ignore_fov_top", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ignore_fov_top", ignore_fov_top_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ignore_fov_top: %.6f", ignore_fov_top_);

  declare_parameter("imageProjection.ignore_positive_start", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ignore_positive_start", ignore_positive_start_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ignore_positive_start: %.6f", ignore_positive_start_);

  declare_parameter("imageProjection.ignore_positive_stop", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ignore_positive_stop", ignore_positive_stop_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ignore_positive_stop: %.6f", ignore_positive_stop_);

  declare_parameter("imageProjection.ignore_negative_start", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ignore_negative_start", ignore_negative_start_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ignore_negative_start: %.6f", ignore_negative_start_);

  declare_parameter("imageProjection.ignore_negative_stop", rclcpp::ParameterValue(0.0));
  this->get_parameter("imageProjection.ignore_negative_stop", ignore_negative_stop_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ignore_negative_stop: %.6f", ignore_negative_stop_);

  declare_parameter("imageProjection.ground_slope_tolerance", rclcpp::ParameterValue(0.174533));
  this->get_parameter("imageProjection.ground_slope_tolerance", ground_slope_tolerance_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ground_slope_tolerance: %.6f", ground_slope_tolerance_);

  declare_parameter("imageProjection.ground_dz_tolerance", rclcpp::ParameterValue(0.1));
  this->get_parameter("imageProjection.ground_dz_tolerance", ground_dz_tolerance_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.ground_dz_tolerance: %.6f", ground_dz_tolerance_);

  declare_parameter("imageProjection.use_sensor_height_to_filter_out_ground", rclcpp::ParameterValue(false));
  this->get_parameter("imageProjection.use_sensor_height_to_filter_out_ground", use_sensor_height_to_filter_out_ground_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.use_sensor_height_to_filter_out_ground: %d", use_sensor_height_to_filter_out_ground_);

  declare_parameter("imageProjection.patch_first_ring_to_baselink", rclcpp::ParameterValue(true));
  this->get_parameter("imageProjection.patch_first_ring_to_baselink", patch_first_ring_to_baselink_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.patch_first_ring_to_baselink: %d", patch_first_ring_to_baselink_);

  this->declare_parameter("imageProjection.trt_model_path", rclcpp::ParameterValue(""));
  this->get_parameter("imageProjection.trt_model_path", trt_model_path_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.trt_model_path: %s" , trt_model_path_.c_str());

  this->declare_parameter("imageProjection.projected_image_stack_size", rclcpp::ParameterValue(0));
  this->get_parameter("imageProjection.projected_image_stack_size", projected_image_stack_size_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.projected_image_stack_size: %d" , projected_image_stack_size_);
  if(projected_image_stack_size_<1){
    projected_image_stack_size_ = 1;
  }

  this->declare_parameter("imageProjection.auto_label_morph_kernel_width", rclcpp::ParameterValue(3));
  this->get_parameter("imageProjection.auto_label_morph_kernel_width", auto_label_morph_kernel_width_);
  auto_label_morph_kernel_width_ = std::max(1, auto_label_morph_kernel_width_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.auto_label_morph_kernel_width: %d", auto_label_morph_kernel_width_);

  this->declare_parameter("imageProjection.auto_label_morph_kernel_height", rclcpp::ParameterValue(3));
  this->get_parameter("imageProjection.auto_label_morph_kernel_height", auto_label_morph_kernel_height_);
  auto_label_morph_kernel_height_ = std::max(1, auto_label_morph_kernel_height_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.auto_label_morph_kernel_height: %d", auto_label_morph_kernel_height_);

  this->declare_parameter("imageProjection.auto_label_morph_kernel_shape", rclcpp::ParameterValue("rect"));
  this->get_parameter("imageProjection.auto_label_morph_kernel_shape", auto_label_morph_kernel_shape_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.auto_label_morph_kernel_shape: %s", auto_label_morph_kernel_shape_.c_str());

  this->declare_parameter("imageProjection.auto_label_boundary_enabled", rclcpp::ParameterValue(true));
  this->get_parameter("imageProjection.auto_label_boundary_enabled", auto_label_boundary_enabled_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.auto_label_boundary_enabled: %d", auto_label_boundary_enabled_);

  this->declare_parameter("imageProjection.auto_label_boundary_kernel_width", rclcpp::ParameterValue(5));
  this->get_parameter("imageProjection.auto_label_boundary_kernel_width", auto_label_boundary_kernel_width_);
  auto_label_boundary_kernel_width_ = std::max(1, auto_label_boundary_kernel_width_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.auto_label_boundary_kernel_width: %d", auto_label_boundary_kernel_width_);

  this->declare_parameter("imageProjection.auto_label_boundary_kernel_height", rclcpp::ParameterValue(5));
  this->get_parameter("imageProjection.auto_label_boundary_kernel_height", auto_label_boundary_kernel_height_);
  auto_label_boundary_kernel_height_ = std::max(1, auto_label_boundary_kernel_height_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.auto_label_boundary_kernel_height: %d", auto_label_boundary_kernel_height_);

  this->declare_parameter("imageProjection.auto_label_boundary_kernel_shape", rclcpp::ParameterValue("rect"));
  this->get_parameter("imageProjection.auto_label_boundary_kernel_shape", auto_label_boundary_kernel_shape_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.auto_label_boundary_kernel_shape: %s", auto_label_boundary_kernel_shape_.c_str());

  this->declare_parameter("imageProjection.enable_perturbation", rclcpp::ParameterValue(true));
  this->get_parameter("imageProjection.enable_perturbation", enable_perturbation_);
  RCLCPP_INFO(this->get_logger(), "imageProjection.enable_perturbation: %d", enable_perturbation_);
  for(int i=0; i<projected_image_stack_size_; i++){
    std::string topic_name = "projected_point_cloud_" + std::to_string(i);
    point_cloud_publishers_vector_.push_back(
      this->create_publisher<sensor_msgs::msg::PointCloud2>(topic_name, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable()));
  }

  _laser_cloud_in.reset(new pcl::PointCloud<PointType>());
  _full_cloud.reset(new pcl::PointCloud<PointType>());
  _full_info_cloud.reset(new pcl::PointCloud<PointType>());

  _z_pitch_roll_decisive_feature_cloud.reset(new pcl::PointCloud<PointType>());
  _segmented_cloud.reset(new pcl::PointCloud<PointType>());
  _segmented_cloud_pure.reset(new pcl::PointCloud<PointType>());
  _outlier_cloud.reset(new pcl::PointCloud<PointType>());
  patched_ground_.reset(new pcl::PointCloud<PointType>());
  patched_ground_edge_.reset(new pcl::PointCloud<PointType>());
  ds_patched_ground_.reset(new pcl::PointCloud<PointType>());
  ds_patched_ground_edge_.reset(new pcl::PointCloud<PointType>());
  _full_cloud->points.resize(cloud_size_);
  _full_info_cloud->points.resize(cloud_size_);
  
  dsf_patched_ground_.setLeafSize(0.1, 0.1, 0.1);

  yolo_labelled_point_cloud_.reset(new pcl::PointCloud<PointType>());
  selected_cloud_.reset(new pcl::PointCloud<PointType>());

  xmax_ = 50.0f;
  xmin_ = -50.0f;
  ymax_ = 50.0f;
  ymin_ = -50.0f;
  zmax_ = 50.0f;
  zmin_ = -50.0f;
  tf2_trans_b2s_.setIdentity();

  // Subscribe to configured lidars keyed by lidar name
  std::vector<std::string> default_lidars = {"lslidar"};
  this->declare_parameter("lidars", default_lidars);
  this->get_parameter("lidars", lidar_names_);

  if (lidar_names_.empty()) {
    RCLCPP_WARN(this->get_logger(), "Parameter 'lidars' is empty; no point cloud subscribers created.");
  }

  for (const auto& lidar_name : lidar_names_) {
    if (lidar_name.empty() || sub_laser_cloud_map_.count(lidar_name) > 0) {
      continue;
    }

    std::string topic_param = lidar_name + ".topic";
    std::string default_topic = (lidar_name == "lslidar") ? "lslidar_point_cloud" : lidar_name;
    this->declare_parameter(topic_param, rclcpp::ParameterValue(default_topic));
    std::string topic_name;
    this->get_parameter(topic_param, topic_name);
    RCLCPP_INFO(this->get_logger(), "Lidar [%s] subscribing to topic: %s", lidar_name.c_str(), topic_name.c_str());

    lidar_topic_map_[lidar_name] = topic_name;
    laser_cloud_msg_map_[lidar_name] = nullptr;

    std::function<void(const sensor_msgs::msg::PointCloud2::SharedPtr)> cb =
        std::bind(&ImageProjectionTool::cloudCallback, this, std::placeholders::_1, lidar_name);
    sub_laser_cloud_map_[lidar_name] = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        topic_name,
        rclcpp::QoS(rclcpp::KeepLast(1)).durability_volatile().best_effort(),
        cb);
  }

  declare_parameter("imageProjection.cloud_handler_frequency", rclcpp::ParameterValue(10.0));
  this->get_parameter("imageProjection.cloud_handler_frequency", cloud_handler_frequency_);
  if (cloud_handler_frequency_ <= 0.0) {
    cloud_handler_frequency_ = 10.0;
  }
  RCLCPP_INFO(this->get_logger(), "imageProjection.cloud_handler_frequency: %.2f", cloud_handler_frequency_);

  cloud_handler_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto cloud_handler_period = std::chrono::milliseconds(
      std::max(1, static_cast<int>(1000.0 / cloud_handler_frequency_)));
  cloud_handler_timer_ = this->create_wall_timer(
      cloud_handler_period,
      std::bind(&ImageProjectionTool::cloudHandler, this),
      cloud_handler_cb_group_);
}


void ImageProjectionTool::resetParameters() {

  PointType nanPoint;
  nanPoint.x = std::numeric_limits<float>::quiet_NaN();
  nanPoint.y = std::numeric_limits<float>::quiet_NaN();
  nanPoint.z = std::numeric_limits<float>::quiet_NaN();

  _laser_cloud_in->clear();
  _segmented_cloud->clear();
  _segmented_cloud_pure->clear();
  _outlier_cloud->clear();

  _range_mat.resize(_vertical_scans, _horizontal_scans);
  _ground_mat.resize(_vertical_scans, _horizontal_scans);
  _label_mat.resize(_vertical_scans, _horizontal_scans);

  _range_mat.fill(FLT_MAX);
  _ground_mat.setZero();
  _label_mat.setZero();

  _label_count = 1;

  std::fill(_full_cloud->points.begin(), _full_cloud->points.end(), nanPoint);
  std::fill(_full_info_cloud->points.begin(), _full_info_cloud->points.end(),
            nanPoint);

  _seg_msg.start_ring_index.assign(_vertical_scans, 0);
  _seg_msg.end_ring_index.assign(_vertical_scans, 0);

  _seg_msg.segmented_cloud_ground_flag.assign(cloud_size_, false);
  _seg_msg.segmented_cloud_col_ind.assign(cloud_size_, 0);
  _seg_msg.segmented_cloud_range.assign(cloud_size_, 0);
}

void ImageProjectionTool::tfInitial(){

  //@Initialize transform listener and broadcaster
  tf_listener_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  tf2Buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    this->get_node_base_interface(),
    this->get_node_timers_interface(),
    tf_listener_group_);
  tf2Buffer_->setCreateTimerInterface(timer_interface);
  tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf2Buffer_);
}

bool ImageProjectionTool::allEssentialTFReady(){

  if (got_baselink2sensor_tf_) {
    return true;
  }

  if (sub_laser_cloud_map_.empty()) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *clock_, 2000, "No lidars configured in sub_laser_cloud_map_.");
    return false;
  }

  std::map<std::string, std::string> sensor_frame_map_snapshot;
  {
    std::lock_guard<std::mutex> lock(laser_cloud_msg_map_mutex_);
    sensor_frame_map_snapshot = lidar_sensor_frame_map_;
  }

  // Sanity check: wait until every configured lidar has reported its sensor frame
  if (sensor_frame_map_snapshot.size() != sub_laser_cloud_map_.size()) {
    RCLCPP_INFO_THROTTLE(
        this->get_logger(), *clock_, 2000,
        "Waiting for all lidar sensor frames (%zu / %zu received).",
        sensor_frame_map_snapshot.size(), sub_laser_cloud_map_.size());
    return false;
  }

  if (!tf2Buffer_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *clock_, 2000, "TF2 buffer not initialized yet.");
    return false;
  }

  try
  {
    if (sensor_frame_map_snapshot.size() == 1) {
      projection_reference_frame_ = sensor_frame_map_snapshot.begin()->second;
      RCLCPP_INFO(
          this->get_logger(),
          "Single lidar detected; automatically setting projection_reference_frame to sensor frame: %s",
          projection_reference_frame_.c_str());
    }

    std::map<std::string, geometry_msgs::msg::TransformStamped> pending_trans_b2s_map;
    std::map<std::string, Eigen::Affine3d> pending_tf_b2s_eigen_map;

    for (const auto& [lidar_name, lidar_sensor_frame] : sensor_frame_map_snapshot) {
      if (lidar_sensor_frame == projection_reference_frame_) {
        geometry_msgs::msg::TransformStamped identity_tf;
        identity_tf.header.frame_id = projection_reference_frame_;
        identity_tf.child_frame_id = lidar_sensor_frame;
        identity_tf.transform.rotation.w = 1.0;
        pending_trans_b2s_map[lidar_name] = identity_tf;
        pending_tf_b2s_eigen_map[lidar_name] = Eigen::Affine3d::Identity();
      } else {
        geometry_msgs::msg::TransformStamped tf_ref2s = tf2Buffer_->lookupTransform(
            projection_reference_frame_, lidar_sensor_frame, tf2::TimePointZero);
        pending_trans_b2s_map[lidar_name] = tf_ref2s;
        pending_tf_b2s_eigen_map[lidar_name] = tf2::transformToEigen(tf_ref2s);
      }
      RCLCPP_INFO(
          this->get_logger(),
          "Resolved TF for lidar [%s]: %s -> %s",
          lidar_name.c_str(), projection_reference_frame_.c_str(), lidar_sensor_frame.c_str());
    }

    sensor_frame_ = projection_reference_frame_;
    if (sensor_frame_ == base_ground_frame_) {
      trans_b2s_.header.frame_id = base_ground_frame_;
      trans_b2s_.child_frame_id = sensor_frame_;
      trans_b2s_.transform.translation.x = 0.0;
      trans_b2s_.transform.translation.y = 0.0;
      trans_b2s_.transform.translation.z = 0.0;
      trans_b2s_.transform.rotation.x = 0.0;
      trans_b2s_.transform.rotation.y = 0.0;
      trans_b2s_.transform.rotation.z = 0.0;
      trans_b2s_.transform.rotation.w = 1.0;
    } else {
      trans_b2s_ = tf2Buffer_->lookupTransform(
          base_ground_frame_, sensor_frame_, tf2::TimePointZero);
    }

    tf2_trans_b2s_.setRotation(tf2::Quaternion(
        trans_b2s_.transform.rotation.x,
        trans_b2s_.transform.rotation.y,
        trans_b2s_.transform.rotation.z,
        trans_b2s_.transform.rotation.w));
    tf2_trans_b2s_.setOrigin(tf2::Vector3(
        trans_b2s_.transform.translation.x,
        trans_b2s_.transform.translation.y,
        trans_b2s_.transform.translation.z));

    trans_b2s_map_ = std::move(pending_trans_b2s_map);
    tf_b2s_eigen_map_ = std::move(pending_tf_b2s_eigen_map);
    got_baselink2sensor_tf_ = true;
    return true;
  }
  catch (tf2::TransformException& e)
  {
    RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *clock_, 2000,
        "Could not get TF for projection reference frame %s / %s (%s). Did you launch static transform publishers?",
        projection_reference_frame_.c_str(), base_ground_frame_.c_str(), e.what());
    return false;
  }
}

void ImageProjectionTool::cloudCallback(
    const sensor_msgs::msg::PointCloud2::SharedPtr laserCloudMsg,
    const std::string& lidar_name){

  std::lock_guard<std::mutex> lock(laser_cloud_msg_map_mutex_);
  laser_cloud_msg_map_[lidar_name] = laserCloudMsg;
  if (!laserCloudMsg->header.frame_id.empty()) {
    lidar_sensor_frame_map_[lidar_name] = laserCloudMsg->header.frame_id;
  }
  has_new_cloud_ = true;
}

bool ImageProjectionTool::mergeInputClouds(
    pcl::PointCloud<PointType>::Ptr& merged_cloud,
    std_msgs::msg::Header& merged_header){

  std::map<std::string, sensor_msgs::msg::PointCloud2::SharedPtr> cloud_msgs_snapshot;
  {
    std::lock_guard<std::mutex> lock(laser_cloud_msg_map_mutex_);
    if (!has_new_cloud_) {
      return false;
    }
    cloud_msgs_snapshot = laser_cloud_msg_map_;
    has_new_cloud_ = false;
  }

  merged_cloud.reset(new pcl::PointCloud<PointType>());
  bool has_valid_cloud = false;
  rclcpp::Time latest_stamp(0, 0, RCL_ROS_TIME);

  for (const auto& [lidar_name, cloud_msg] : cloud_msgs_snapshot) {
    if (!cloud_msg) {
      continue;
    }

    pcl::PointCloud<PointType>::Ptr single_cloud(new pcl::PointCloud<PointType>());
    pcl::fromROSMsg(*cloud_msg, *single_cloud);
    std::vector<int> indices;
    single_cloud->is_dense = false;
    pcl::removeNaNFromPointCloud(*single_cloud, *single_cloud, indices);

    if (single_cloud->empty()) {
      continue;
    }

    if (cloud_msg->header.frame_id != projection_reference_frame_) {
      auto tf_it = tf_b2s_eigen_map_.find(lidar_name);
      if (tf_it == tf_b2s_eigen_map_.end()) {
        RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *clock_, 2000,
            "Missing cached TF for lidar [%s] (%s -> %s).",
            lidar_name.c_str(), projection_reference_frame_.c_str(), cloud_msg->header.frame_id.c_str());
        continue;
      }
      pcl::transformPointCloud(*single_cloud, *single_cloud, tf_it->second);
    }

    *merged_cloud += *single_cloud;

    rclcpp::Time msg_stamp(cloud_msg->header.stamp);
    if (!has_valid_cloud || msg_stamp > latest_stamp) {
      latest_stamp = msg_stamp;
      merged_header = cloud_msg->header;
    }
    has_valid_cloud = true;
  }

  if (!has_valid_cloud || merged_cloud->empty()) {
    return false;
  }

  merged_header.frame_id = projection_reference_frame_;
  merged_cloud->is_dense = true;
  return true;
}

void ImageProjectionTool::cloudHandler(){

  pc_valid_ = false;

  if (!allEssentialTFReady()) {
    return;
  }

  pcl::PointCloud<PointType>::Ptr merged_cloud;
  std_msgs::msg::Header merged_header;
  if (!mergeInputClouds(merged_cloud, merged_header)) {
    return;
  }

  resetParameters();

  // Replace _laser_cloud_in with the merged multi-lidar cloud
  _laser_cloud_in = merged_cloud;

  sensor_msgs::msg::PointCloud2 merged_cloud_msg;
  pcl::toROSMsg(*_laser_cloud_in, merged_cloud_msg);
  merged_cloud_msg.header = merged_header;
  pub_merged_cloud_->publish(merged_cloud_msg);
  

  //@if not stitch, save copy time
  pcl::PointCloud<PointType>::Ptr pcl_stitched_msg (new pcl::PointCloud<PointType>);
  if(stitcher_num_<=1){
  }
  else{
    if(pcl_stitcher_.size()<stitcher_num_){
      pcl_stitcher_.push_back(*_laser_cloud_in);
    }
    else{
      pcl_stitcher_.pop_front();
      pcl_stitcher_.push_back(*_laser_cloud_in);
    }
    
    for(auto si=pcl_stitcher_.begin(); si!=pcl_stitcher_.end();si++){
      *pcl_stitched_msg += (*si);
    }
    *_laser_cloud_in = *pcl_stitched_msg;
  }

  pc_valid_ = true;
  if(_laser_cloud_in->points.size()<_vertical_scans*_horizontal_scans*0.1*(stitcher_num_)){
    RCLCPP_ERROR(this->get_logger(), "Expecting: %d points, but you only got %lu, check your lidar scan.", _vertical_scans*_horizontal_scans, _laser_cloud_in->points.size());
    pc_valid_ = false;
    return;
  }

  _seg_msg.header = merged_header;
  _seg_msg.header.stamp = merged_header.stamp;
  _seg_msg.header.frame_id = merged_header.frame_id;
  
  if(fabs(yaw_correction_)>0){
    geometry_msgs::msg::TransformStamped trans_lidar2horizontal;
    tf2::Quaternion q;
    q.setRPY( 0, 0, yaw_correction_);
    trans_lidar2horizontal.transform.rotation.x = q.x(); trans_lidar2horizontal.transform.rotation.y = q.y();
    trans_lidar2horizontal.transform.rotation.z = q.z(); trans_lidar2horizontal.transform.rotation.w = q.w();
    Eigen::Affine3d trans_lidar2horizontal_af3 = tf2::transformToEigen(trans_lidar2horizontal);
    pcl::transformPointCloud(*_laser_cloud_in, *_laser_cloud_in, trans_lidar2horizontal_af3);
  }

  projectPointCloud();

}


void ImageProjectionTool::projectPointCloud() {
  
  //cv image
  range_mat_removing_moving_object_ = cv::Mat::zeros(_vertical_scans, _horizontal_scans, CV_8UC3); 
  cv::Mat projected_image(_vertical_scans, _horizontal_scans, CV_8UC3, cv::Scalar(0,0,0));
  cv::Mat projected_intensity_image(_vertical_scans, _horizontal_scans, CV_32SC1, cv::Scalar(0));
  pcl::PointCloud<pcl::PointXYZI>::Ptr projected_intensity_cloud (new pcl::PointCloud<pcl::PointXYZI>);
  // range image projection
  const size_t cloudSize = _laser_cloud_in->points.size();

  //if(_vertical_scans*_horizontal_scans!=_laser_cloud_in->points.size())
  //  RCLCPP_ERROR(this->get_logger(), "Number of lidar points %lu does not match the %d*%d", _laser_cloud_in->points.size(), _vertical_scans, _horizontal_scans);

  for (size_t i = 0; i < cloudSize; ++i) {
    PointType thisPoint = _laser_cloud_in->points[i];
    
    float range = sqrt(thisPoint.x * thisPoint.x +
                       thisPoint.y * thisPoint.y +
                       thisPoint.z * thisPoint.z);

    // find the row and column index in the image for this point
    float verticalAngle = std::asin(thisPoint.z / range);

    int rowIdn = (verticalAngle + _ang_bottom) / _ang_resolution_Y;

    if (rowIdn < 0 || rowIdn >= _vertical_scans) {
      continue;
    }

    float horizonAngle = std::atan2(thisPoint.y, thisPoint.x);

    int viscolumnIdn = -round((horizonAngle) / _ang_resolution_X) + _horizontal_scans * 0.5;

    if(viscolumnIdn>=_horizontal_scans)
      viscolumnIdn = viscolumnIdn - _horizontal_scans;

    if (viscolumnIdn < 0 || viscolumnIdn >= _horizontal_scans){
      continue;
    }

    if (range < _minimum_detection_range || range > _maximum_detection_range){
      continue;
    }

    // Keep only the closest point per pixel (z-buffer)
    if (range >= _range_mat(rowIdn, viscolumnIdn)) {
      continue;
    }

    _range_mat(rowIdn, viscolumnIdn) = range;
    
    //@ generate projected_image
    //@ the rowIdn for _range_mat is from top to bottom, which means the line 0 (lowest line in lidar) is the first row (top row of _range_mat)
    //@ to visualize the depth image more intuitively, we make line 0 to the last row (bottom row in projected in line 0)

    if (rowIdn >= 0 && rowIdn < _vertical_scans && viscolumnIdn >= 0 && viscolumnIdn < _horizontal_scans) {
      const cv::Vec3b color = image_projection_utils::rangeToBGR(range, range_span_);

      int img_row = _vertical_scans - 1 - rowIdn;
      projected_image.at<cv::Vec3b>(img_row, viscolumnIdn) = color;

      int class_id = static_cast<int>(std::lround(thisPoint.intensity));
      if (class_id > 0) {
        PointType pt_idx;
        pt_idx.x = thisPoint.x; pt_idx.y = thisPoint.y; pt_idx.z = thisPoint.z;
        pt_idx.intensity = static_cast<float>(img_row) + static_cast<float>(viscolumnIdn) / 10000.0f;
        projected_intensity_image.at<int>(img_row, viscolumnIdn) = class_id;
        projected_intensity_cloud->push_back(pt_idx);
      } else {
        projected_intensity_image.at<int>(img_row, viscolumnIdn) = 0;
      }
    }

    thisPoint.intensity = (float)rowIdn + (float)viscolumnIdn / 10000.0;
    size_t index = viscolumnIdn + rowIdn * _horizontal_scans;
    _full_cloud->points[index] = thisPoint;
    // the corresponding range of a point is saved as "intensity"
    _full_info_cloud->points[index] = thisPoint;
    _full_info_cloud->points[index].intensity = range;
  }

  fillEmptyRowsByInterpolation(projected_image);

  // cliffSegmentation(projected_intensity_image, projected_intensity_cloud);

  //@ queue projected image and point cloud
  if(projected_image_queue_.size()<projected_image_stack_size_){
    projected_image_queue_.push_back(projected_image);
    projected_pc_queue_.push_back(*_full_info_cloud);
    projected_intensity_image_queue_.push_back(projected_intensity_image);
  }
  else{
    projected_image_queue_.push_back(projected_image);
    projected_image_queue_.pop_front();
    projected_pc_queue_.push_back(*_full_info_cloud);
    projected_pc_queue_.pop_front();
    projected_intensity_image_queue_.push_back(projected_intensity_image);
    projected_intensity_image_queue_.pop_front();
  }

  //@ publish each point cloud frame in the stack
  publishProjectedPointClouds();

  //@ stack all projected image to get time elapse
  projected_stack_result_ = projected_image_queue_.front();
  for(auto it=projected_image_queue_.begin()+1; it!=projected_image_queue_.end(); it++){
    cv::vconcat(projected_stack_result_, (*it), projected_stack_result_);
  }

  projected_intensity_stack_result_ = projected_intensity_image_queue_.front();
  for(auto it=projected_intensity_image_queue_.begin()+1; it!=projected_intensity_image_queue_.end(); it++){
    cv::vconcat(projected_intensity_stack_result_, (*it), projected_intensity_stack_result_);
  }

  cv_bridge::CvImage img_bridge;
  img_bridge.image = projected_stack_result_;
  img_bridge.encoding = sensor_msgs::image_encodings::TYPE_8UC3;
  sensor_msgs::msg::Image::SharedPtr msg = img_bridge.toImageMsg();
  _pub_projected_image->publish(*msg);

  //@ write depth img
  double image_time = _seg_msg.header.stamp.sec + _seg_msg.header.stamp.nanosec/1e9;
  
  
  if(!to_fa_ &&
     static_cast<int>(projected_image_queue_.size()) >= projected_image_stack_size_ &&
     image_time - last_save_depth_img_time_ >= time_step_between_depth_image_){
    std::string timestamp;
    std::stringstream ss;
    ss << _seg_msg.header.stamp.sec << "_" << std::setw(9) << std::setfill('0') << _seg_msg.header.stamp.nanosec;
    timestamp = ss.str();
    std::string spec = 
      std::to_string(_vertical_scans)+"x"+std::to_string(_horizontal_scans) \
      +"_stitch"+std::to_string(stitcher_num_) \
      +"_vstack"+std::to_string(projected_image_stack_size_);
    std::string file_name = mapping_dir_string_ + "/" + timestamp + "_" + spec + ".png";
    cv::imwrite(file_name, projected_stack_result_);
    RCLCPP_INFO(this->get_logger(), "Saved projected image: %s", file_name.c_str());
    last_save_depth_img_time_ = image_time;
    if (enable_perturbation_) {
      for(int i_ptb=0; i_ptb<3; i_ptb++){
        autoLabelProjectedIntensityImages(i_ptb);
      }
    }
  }
  
}

void ImageProjectionTool::fillEmptyRowsByInterpolation(cv::Mat& projected_image) {
  fillEmptyRowsByInterpolation(projected_image, _range_mat);
}

void ImageProjectionTool::fillEmptyRowsByInterpolation(
    cv::Mat& projected_image, const Eigen::MatrixXf& range_mat) {
  if (_vertical_scans <= 2 || _horizontal_scans <= 0 ||
      range_mat.rows() != _vertical_scans || range_mat.cols() != _horizontal_scans ||
      projected_image.rows != _vertical_scans || projected_image.cols != _horizontal_scans) {
    return;
  }

  // Identify rows that are completely empty in range_mat
  std::vector<bool> row_has_data(_vertical_scans, false);
  for (int r = 0; r < _vertical_scans; ++r) {
    for (int c = 0; c < _horizontal_scans; ++c) {
      if (range_mat(r, c) < FLT_MAX) {
        row_has_data[r] = true;
        break;
      }
    }
  }

  // Linearly interpolate each completely empty row in range space from nearest
  // non-empty rows below and above, then map to BGR with rangeToBGR()
  for (int r = 0; r < _vertical_scans; ++r) {
    if (row_has_data[r]) {
      continue;
    }

    int r_below = r - 1;
    while (r_below >= 0 && !row_has_data[r_below]) {
      --r_below;
    }

    int r_above = r + 1;
    while (r_above < _vertical_scans && !row_has_data[r_above]) {
      ++r_above;
    }

    // Do not extrapolate outside the sensor's vertical FOV
    if (r_below < 0 || r_above >= _vertical_scans) {
      continue;
    }

    const float alpha = static_cast<float>(r - r_below) / static_cast<float>(r_above - r_below);
    const int img_row = _vertical_scans - 1 - r;

    for (int c = 0; c < _horizontal_scans; ++c) {
      const float d_below = range_mat(r_below, c);
      const float d_above = range_mat(r_above, c);
      if (d_below < FLT_MAX && d_above < FLT_MAX) {
        const float interp_range = d_below + alpha * (d_above - d_below);
        projected_image.at<cv::Vec3b>(img_row, c) =
          image_projection_utils::rangeToBGR(interp_range, range_span_);
      }
    }
  }

  // Also fill partial single-row vertical dropouts (e.g., Hesai JT128 odd-ring
  // close-range blind zone) when immediate vertical neighbors belong to a
  // continuous surface.
  for (int r = 1; r < _vertical_scans - 1; ++r) {
    if (!row_has_data[r]) {
      continue;
    }
    const int img_row = _vertical_scans - 1 - r;
    for (int c = 0; c < _horizontal_scans; ++c) {
      if (range_mat(r, c) < FLT_MAX) {
        continue;
      }
      const float d_below = range_mat(r - 1, c);
      const float d_above = range_mat(r + 1, c);
      if (d_below < FLT_MAX && d_above < FLT_MAX) {
        const float max_diff = std::max(0.5f, 0.1f * std::min(d_below, d_above));
        if (std::fabs(d_above - d_below) <= max_diff) {
          const float interp_range = 0.5f * (d_below + d_above);
          projected_image.at<cv::Vec3b>(img_row, c) =
            image_projection_utils::rangeToBGR(interp_range, range_span_);
        }
      }
    }
  }
}

pcl::PointCloud<PointType>::Ptr ImageProjectionTool::filterPointCloud(const pcl::PointCloud<PointType>& cloud_in) {
  pcl::PointCloud<PointType>::Ptr cloud_filtered(new pcl::PointCloud<PointType>());

  geometry_msgs::msg::TransformStamped trans_b2s;
  trans_b2s.transform.translation.x = tf2_trans_b2s_.getOrigin().x();
  trans_b2s.transform.translation.y = tf2_trans_b2s_.getOrigin().y();
  trans_b2s.transform.translation.z = tf2_trans_b2s_.getOrigin().z();
  trans_b2s.transform.rotation.x = tf2_trans_b2s_.getRotation().x();
  trans_b2s.transform.rotation.y = tf2_trans_b2s_.getRotation().y();
  trans_b2s.transform.rotation.z = tf2_trans_b2s_.getRotation().z();
  trans_b2s.transform.rotation.w = tf2_trans_b2s_.getRotation().w();
  Eigen::Affine3d trans_b2s_af3 = tf2::transformToEigen(trans_b2s);
  pcl::transformPointCloud(cloud_in, *cloud_filtered, trans_b2s_af3);

  pcl::PassThrough<PointType> pass;
  pass.setInputCloud(cloud_filtered);
  pass.setFilterFieldName("x");
  pass.setFilterLimits(xmin_, xmax_);
  pass.filter(*cloud_filtered);

  pass.setInputCloud(cloud_filtered);
  pass.setFilterFieldName("y");
  pass.setFilterLimits(ymin_, ymax_);
  pass.filter(*cloud_filtered);

  pass.setInputCloud(cloud_filtered);
  pass.setFilterFieldName("z");
  pass.setFilterLimits(zmin_, zmax_);
  pass.filter(*cloud_filtered);

  return cloud_filtered;
}

void ImageProjectionTool::publishProjectedPointClouds() {
  //@ publish each point cloud frame in the stack
  for(size_t i=0; i<projected_pc_queue_.size(); i++){
    pcl::PointCloud<PointType>::Ptr cloud_filtered = filterPointCloud(projected_pc_queue_[i]);
    sensor_msgs::msg::PointCloud2 laserCloudTemp;
    pcl::toROSMsg(*cloud_filtered, laserCloudTemp);
    laserCloudTemp.header = _seg_msg.header;
    point_cloud_publishers_vector_[i]->publish(laserCloudTemp);
  }
}

void ImageProjectionTool::selectAllFilteredPoints() {
  selected_cloud_->clear();
  selection_undo_stack_.clear();
  if (projected_pc_queue_.empty()) {
    RCLCPP_WARN(this->get_logger(), "Select All skipped: no projected point clouds available.");
    return;
  }

  for (size_t i = 0; i < projected_pc_queue_.size(); ++i) {
    pcl::PointCloud<PointType>::Ptr cloud_filtered = filterPointCloud(projected_pc_queue_[i]);
    *selected_cloud_ += *cloud_filtered;
  }

  sensor_msgs::msg::PointCloud2 selected_msg;
  pcl::toROSMsg(*selected_cloud_, selected_msg);
  selected_msg.header = _seg_msg.header;
  _pub_selected_points->publish(selected_msg);
  RCLCPP_INFO(this->get_logger(), "Select All: selected %lu filtered points.", selected_cloud_->points.size());
}

void ImageProjectionTool::removeSelectedPoints(
    const pcl::PointCloud<PointType>::Ptr& remove_cloud,
    const std::string& remove_frame_id) {
  if (!remove_cloud || remove_cloud->points.empty() || selected_cloud_->points.empty()) {
    return;
  }

  pcl::PointCloud<PointType>::Ptr remove_cloud_aligned(new pcl::PointCloud<PointType>());
  if (!remove_frame_id.empty() &&
      !_seg_msg.header.frame_id.empty() &&
      remove_frame_id != _seg_msg.header.frame_id &&
      tf2Buffer_) {
    try {
      geometry_msgs::msg::TransformStamped tf_target_from_remove =
          tf2Buffer_->lookupTransform(_seg_msg.header.frame_id, remove_frame_id, tf2::TimePointZero);
      Eigen::Affine3d tf_eigen = tf2::transformToEigen(tf_target_from_remove);
      pcl::transformPointCloud(*remove_cloud, *remove_cloud_aligned, tf_eigen);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN(
          this->get_logger(),
          "Failed to transform removal cloud from %s to %s (%s); using raw coordinates.",
          remove_frame_id.c_str(), _seg_msg.header.frame_id.c_str(), e.what());
      *remove_cloud_aligned = *remove_cloud;
    }
  } else {
    *remove_cloud_aligned = *remove_cloud;
  }

  pcl::PointCloud<PointType>::Ptr valid_remove_cloud(new pcl::PointCloud<PointType>());
  valid_remove_cloud->points.reserve(remove_cloud_aligned->points.size());
  for (const auto& pt : remove_cloud_aligned->points) {
    if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
      valid_remove_cloud->points.push_back(pt);
    }
  }
  if (valid_remove_cloud->points.empty()) {
    return;
  }

  pcl::KdTreeFLANN<PointType> kdtree;
  kdtree.setInputCloud(valid_remove_cloud);
  std::vector<int> point_idx(1);
  std::vector<float> point_sq_dist(1);

  pcl::PointCloud<PointType>::Ptr remaining_cloud(new pcl::PointCloud<PointType>());
  remaining_cloud->points.reserve(selected_cloud_->points.size());
  size_t removed_count = 0;

  for (const auto& pt : selected_cloud_->points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    if (kdtree.nearestKSearch(pt, 1, point_idx, point_sq_dist) > 0 && point_sq_dist[0] < 1e-4f) {
      ++removed_count;
    } else {
      remaining_cloud->points.push_back(pt);
    }
  }

  if (removed_count == 0) {
    RCLCPP_INFO(this->get_logger(), "Remove points: no matching points found in current selection.");
    return;
  }

  constexpr size_t kMaxUndoHistory = 20;
  if (selection_undo_stack_.size() >= kMaxUndoHistory) {
    selection_undo_stack_.pop_front();
  }
  selection_undo_stack_.push_back(*selected_cloud_);

  remaining_cloud->width = static_cast<uint32_t>(remaining_cloud->points.size());
  remaining_cloud->height = 1;
  remaining_cloud->is_dense = true;
  *selected_cloud_ = *remaining_cloud;

  sensor_msgs::msg::PointCloud2 selected_msg;
  pcl::toROSMsg(*selected_cloud_, selected_msg);
  selected_msg.header = _seg_msg.header;
  _pub_selected_points->publish(selected_msg);

  RCLCPP_INFO(
      this->get_logger(),
      "Removed %zu points from selection (%zu remaining).",
      removed_count, selected_cloud_->points.size());
}

bool ImageProjectionTool::undoLastRemoval() {
  if (selection_undo_stack_.empty()) {
    RCLCPP_INFO(this->get_logger(), "Undo removal: no removal history available.");
    return false;
  }

  *selected_cloud_ = selection_undo_stack_.back();
  selection_undo_stack_.pop_back();

  sensor_msgs::msg::PointCloud2 selected_msg;
  pcl::toROSMsg(*selected_cloud_, selected_msg);
  selected_msg.header = _seg_msg.header;
  _pub_selected_points->publish(selected_msg);

  RCLCPP_INFO(
      this->get_logger(),
      "Undo removal: restored selection with %zu points.",
      selected_cloud_->points.size());
  return true;
}

void ImageProjectionTool::clearSelectedProjection() {
  selected_cloud_->clear();
  selection_undo_stack_.clear();
  projected_selected_stack_result_.release();

  sensor_msgs::msg::PointCloud2 empty_msg;
  pcl::toROSMsg(*selected_cloud_, empty_msg);
  empty_msg.header = _seg_msg.header;
  _pub_selected_points->publish(empty_msg);

  if (!projected_pc_queue_.empty()) {
    cv::Mat blank_image = cv::Mat::zeros(
      _vertical_scans * static_cast<int>(projected_pc_queue_.size()),
      _horizontal_scans,
      CV_8UC3);
    cv_bridge::CvImage img_bridge;
    img_bridge.image = blank_image;
    img_bridge.encoding = sensor_msgs::image_encodings::TYPE_8UC3;
    sensor_msgs::msg::Image::SharedPtr msg = img_bridge.toImageMsg();
    _pub_projected_selected_image->publish(*msg);
  }
}

void ImageProjectionTool::projectImageBySelection() {
  if (projected_pc_queue_.empty()) {
    return;
  }

  if (selected_cloud_->points.empty()) {
    projected_selected_stack_result_.release();
    cv::Mat blank_image = cv::Mat::zeros(
      _vertical_scans * static_cast<int>(projected_pc_queue_.size()),
      _horizontal_scans,
      CV_8UC3);
    cv_bridge::CvImage img_bridge;
    img_bridge.image = blank_image;
    img_bridge.encoding = sensor_msgs::image_encodings::TYPE_8UC3;
    sensor_msgs::msg::Image::SharedPtr msg = img_bridge.toImageMsg();
    _pub_projected_selected_image->publish(*msg);
    return;
  }

  tf2::Transform tf2_trans_s2b = tf2_trans_b2s_.inverse();
  geometry_msgs::msg::TransformStamped trans_s2b;
  trans_s2b.transform.translation.x = tf2_trans_s2b.getOrigin().x();
  trans_s2b.transform.translation.y = tf2_trans_s2b.getOrigin().y();
  trans_s2b.transform.translation.z = tf2_trans_s2b.getOrigin().z();
  trans_s2b.transform.rotation.x = tf2_trans_s2b.getRotation().x();
  trans_s2b.transform.rotation.y = tf2_trans_s2b.getRotation().y();
  trans_s2b.transform.rotation.z = tf2_trans_s2b.getRotation().z();
  trans_s2b.transform.rotation.w = tf2_trans_s2b.getRotation().w();
  Eigen::Affine3d trans_s2b_af3 = tf2::transformToEigen(trans_s2b);

  pcl::PointCloud<PointType>::Ptr selected_cloud_sensor(new pcl::PointCloud<PointType>());
  pcl::transformPointCloud(*selected_cloud_, *selected_cloud_sensor, trans_s2b_af3);

  pcl::KdTreeFLANN<PointType>::Ptr kdtree(new pcl::KdTreeFLANN<PointType>());
  kdtree->setInputCloud(selected_cloud_sensor);

  std::vector<int> pointIdxNKNSearch(1);
  std::vector<float> pointNKNSquaredDistance(1);

  std::deque<cv::Mat> selected_projected_image_queue;

  for (size_t q_idx = 0; q_idx < projected_pc_queue_.size(); ++q_idx) {
    cv::Mat projected_image(_vertical_scans, _horizontal_scans, CV_8UC3, cv::Scalar(0, 0, 0));
    auto& pc = projected_pc_queue_[q_idx];

    for (size_t i = 0; i < pc.points.size(); ++i) {
      const PointType& thisPoint = pc.points[i];
      if (!std::isfinite(thisPoint.x) || !std::isfinite(thisPoint.y) || !std::isfinite(thisPoint.z)) {
        continue;
      }

      if (kdtree->nearestKSearch(thisPoint, 1, pointIdxNKNSearch, pointNKNSquaredDistance) > 0) {
        if (pointNKNSquaredDistance[0] < 1e-4) {
          float range = sqrt(thisPoint.x * thisPoint.x +
                             thisPoint.y * thisPoint.y +
                             thisPoint.z * thisPoint.z);

          float verticalAngle = std::asin(thisPoint.z / range);
          int rowIdn = (verticalAngle + _ang_bottom) / _ang_resolution_Y;
          if (rowIdn < 0 || rowIdn >= _vertical_scans) {
            continue;
          }

          float horizonAngle = std::atan2(thisPoint.y, thisPoint.x);
          int viscolumnIdn = -round((horizonAngle) / _ang_resolution_X) + _horizontal_scans * 0.5;
          if (viscolumnIdn >= _horizontal_scans) {
            viscolumnIdn = viscolumnIdn - _horizontal_scans;
          }
          if (viscolumnIdn < 0 || viscolumnIdn >= _horizontal_scans) {
            continue;
          }

          if (range < _minimum_detection_range || range > _maximum_detection_range) {
            continue;
          }

          int img_row = _vertical_scans - 1 - rowIdn;
          projected_image.at<cv::Vec3b>(img_row, viscolumnIdn) =
            image_projection_utils::rangeToBGR(range, range_span_, _minimum_detection_range);
        }
      }
    }

    selected_projected_image_queue.push_back(projected_image);
  }

  projected_selected_stack_result_ = selected_projected_image_queue.front();
  for (auto it = selected_projected_image_queue.begin() + 1; it != selected_projected_image_queue.end(); ++it) {
    cv::vconcat(projected_selected_stack_result_, (*it), projected_selected_stack_result_);
  }

  cv_bridge::CvImage img_bridge;
  img_bridge.image = projected_selected_stack_result_;
  img_bridge.encoding = sensor_msgs::image_encodings::TYPE_8UC3;
  sensor_msgs::msg::Image::SharedPtr msg = img_bridge.toImageMsg();
  _pub_projected_selected_image->publish(*msg);
}

void ImageProjectionTool::exportProjectedImages() {
  if (static_cast<int>(projected_image_queue_.size()) < projected_image_stack_size_) {
    RCLCPP_WARN(
      this->get_logger(),
      "Skipping export: stacked image has %zu/%d frames.",
      projected_image_queue_.size(), projected_image_stack_size_);
    return;
  }

  std::stringstream ss;
  ss << _seg_msg.header.stamp.sec << "_" << std::setw(9) << std::setfill('0') << _seg_msg.header.stamp.nanosec;
  std::string timestamp = ss.str();
  std::string spec =
    std::to_string(_vertical_scans) + "x" + std::to_string(_horizontal_scans) +
    "_stitch" + std::to_string(stitcher_num_) +
    "_vstack" + std::to_string(projected_image_stack_size_);

  std::string base_image_name = timestamp + "_" + spec + ".png";

  if (!projected_stack_result_.empty()) {
    std::string file_name = mapping_dir_string_ + "/" + base_image_name;
    cv::imwrite(file_name, projected_stack_result_);
    RCLCPP_INFO(this->get_logger(), "Saved projected image: %s", file_name.c_str());
  }

  if (!projected_selected_stack_result_.empty()) {
    std::string selected_file_name = mapping_dir_string_ + "/" + timestamp + "_" + spec + "_selected.png";
    cv::imwrite(selected_file_name, projected_selected_stack_result_);
    RCLCPP_INFO(this->get_logger(), "Saved selected projected image: %s", selected_file_name.c_str());

    // Auto-generate polygon annotations for each stacked slice
    std::vector<std::vector<cv::Point2f>> all_polygons;
    int num_slices = projected_selected_stack_result_.rows / _vertical_scans;
    const int pad = 3;
    cv::Mat close_kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));

    for (int s = 0; s < num_slices; ++s) {
      int y_offset = s * _vertical_scans;
      cv::Mat slice_img = projected_selected_stack_result_(cv::Rect(0, y_offset, _horizontal_scans, _vertical_scans));

      cv::Mat gray, mask, padded, closed_padded, closed;
      cv::cvtColor(slice_img, gray, cv::COLOR_BGR2GRAY);
      cv::threshold(gray, mask, 0, 255, cv::THRESH_BINARY);

      // Pad before morphological closing so boundary pixels (e.g. y = _vertical_scans - 1) are not eroded
      cv::copyMakeBorder(mask, padded, pad, pad, pad, pad, cv::BORDER_CONSTANT, cv::Scalar(0));
      cv::morphologyEx(padded, closed_padded, cv::MORPH_CLOSE, close_kernel);
      closed = closed_padded(cv::Rect(pad, pad, mask.cols, mask.rows));
      cv::bitwise_or(closed, mask, closed);

      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(closed, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

      for (size_t c = 0; c < contours.size(); ++c) {
        if (contours[c].size() < 3 || cv::contourArea(contours[c]) < 2.0) {
          continue;
        }

        std::vector<cv::Point> poly;
        cv::approxPolyDP(contours[c], poly, 0.75, true);
        if (poly.size() < 3) {
          poly = contours[c];
        }
        if (poly.size() < 3) {
          continue;
        }

        std::vector<cv::Point2f> poly_global;
        for (const auto& pt : poly) {
          poly_global.emplace_back(static_cast<float>(pt.x), static_cast<float>(pt.y + y_offset));
        }
        all_polygons.push_back(poly_global);
      }
    }

    std::string json_file_name = mapping_dir_string_ + "/" + timestamp + "_" + spec + ".json";
    std::ofstream json_file(json_file_name);
    if (json_file.is_open()) {
      json_file << "{\n";
      json_file << "  \"version\": \"0.4.30\",\n";
      json_file << "  \"flags\": {},\n";
      json_file << "  \"shapes\": [\n";
      for (size_t i = 0; i < all_polygons.size(); ++i) {
        json_file << "    {\n";
        json_file << "      \"label\": \"people\",\n";
        json_file << "      \"text\": \"\",\n";
        json_file << "      \"points\": [\n";
        for (size_t j = 0; j < all_polygons[i].size(); ++j) {
          json_file << "        [\n";
          json_file << "          " << all_polygons[i][j].x << ",\n";
          json_file << "          " << all_polygons[i][j].y << "\n";
          json_file << "        ]" << (j + 1 < all_polygons[i].size() ? "," : "") << "\n";
        }
        json_file << "      ],\n";
        json_file << "      \"group_id\": null,\n";
        json_file << "      \"shape_type\": \"polygon\",\n";
        json_file << "      \"flags\": {}\n";
        json_file << "    }" << (i + 1 < all_polygons.size() ? "," : "") << "\n";
      }
      json_file << "  ],\n";
      json_file << "  \"imagePath\": \"" << base_image_name << "\",\n";
      json_file << "  \"imageData\": null,\n";
      json_file << "  \"imageHeight\": " << projected_selected_stack_result_.rows << ",\n";
      json_file << "  \"imageWidth\": " << projected_selected_stack_result_.cols << "\n";
      json_file << "}\n";
      json_file.close();
      RCLCPP_INFO(this->get_logger(), "Saved annotation json: %s", json_file_name.c_str());
    }
  }
}

void ImageProjectionTool::autoLabelProjectedIntensityImages(int ptb_number) {
  if (static_cast<int>(projected_image_queue_.size()) < projected_image_stack_size_ ||
      static_cast<int>(projected_intensity_image_queue_.size()) < projected_image_stack_size_ ||
      (ptb_number != 0 && static_cast<int>(projected_pc_queue_.size()) < projected_image_stack_size_)) {
    return;
  }

  cv::Mat output_stack_result;
  if (ptb_number == 0) {
    output_stack_result = projected_stack_result_;
  } else {
    // Gaussian random noise model clamped to [-0.05, 0.05] meters per pixel
    static thread_local std::mt19937 noise_gen(std::random_device{}());
    constexpr float noise_min = -0.05f;
    constexpr float noise_max = 0.05f;
    constexpr float noise_mean = 0.0f;
    constexpr float noise_stddev = 0.05f / 3.0f;  // 3-sigma spans [-0.05, 0.05]
    std::normal_distribution<float> noise_dist(noise_mean, noise_stddev);
    auto sample_noise = [&]() -> float {
      return std::clamp(noise_dist(noise_gen), noise_min, noise_max);
    };

    // Re-project each stacked cloud with per-pixel range perturbation in [-0.05, 0.05] m
    std::deque<cv::Mat> perturbed_image_queue;
    for (const auto& pc : projected_pc_queue_) {
      cv::Mat perturbed_image(_vertical_scans, _horizontal_scans, CV_8UC3, cv::Scalar(0, 0, 0));
      Eigen::MatrixXf perturbed_range_mat(_vertical_scans, _horizontal_scans);
      perturbed_range_mat.fill(FLT_MAX);
      for (int rowIdn = 0; rowIdn < _vertical_scans; ++rowIdn) {
        int img_row = _vertical_scans - 1 - rowIdn;
        for (int viscolumnIdn = 0; viscolumnIdn < _horizontal_scans; ++viscolumnIdn) {
          size_t index = static_cast<size_t>(viscolumnIdn) +
                         static_cast<size_t>(rowIdn) * static_cast<size_t>(_horizontal_scans);
          if (index >= pc.points.size()) {
            continue;
          }
          const PointType& pt = pc.points[index];
          if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z) ||
              !std::isfinite(pt.intensity)) {
            continue;
          }

          float perturbed_range = pt.intensity + sample_noise();
          perturbed_range_mat(rowIdn, viscolumnIdn) = perturbed_range;
          perturbed_image.at<cv::Vec3b>(img_row, viscolumnIdn) =
            image_projection_utils::rangeToBGR(perturbed_range, range_span_);
        }
      }
      fillEmptyRowsByInterpolation(perturbed_image, perturbed_range_mat);
      perturbed_image_queue.push_back(perturbed_image);
    }

    output_stack_result = perturbed_image_queue.front();
    for (auto it = perturbed_image_queue.begin() + 1; it != perturbed_image_queue.end(); ++it) {
      cv::vconcat(output_stack_result, (*it), output_stack_result);
    }
  }

  projected_intensity_stack_result_ = projected_intensity_image_queue_.front();
  for (auto it = projected_intensity_image_queue_.begin() + 1; it != projected_intensity_image_queue_.end(); ++it) {
    cv::vconcat(projected_intensity_stack_result_, (*it), projected_intensity_stack_result_);
  }

  std::stringstream ss;
  ss << _seg_msg.header.stamp.sec << "_" << std::setw(9) << std::setfill('0') << _seg_msg.header.stamp.nanosec;
  std::string timestamp = ss.str();
  std::string spec =
    std::to_string(_vertical_scans) + "x" + std::to_string(_horizontal_scans) +
    "_stitch" + std::to_string(stitcher_num_) +
    "_vstack" + std::to_string(projected_image_stack_size_) +
    "_perturbation" + std::to_string(ptb_number);

  std::string base_image_name = timestamp + "_" + spec + ".png";

  if (!output_stack_result.empty()) {
    std::string file_name = mapping_dir_string_ + "/" + base_image_name;
    cv::imwrite(file_name, output_stack_result);
    RCLCPP_INFO(this->get_logger(), "Saved projected image: %s", file_name.c_str());
  }

  if (!projected_intensity_stack_result_.empty()) {
    //std::string intensity_file_name = mapping_dir_string_ + "/" + timestamp + "_" + spec + "_intensity.png";
    //cv::imwrite(intensity_file_name, projected_intensity_stack_result_);
    //RCLCPP_INFO(this->get_logger(), "Saved intensity projected image: %s", intensity_file_name.c_str());

    // Auto-generate polygon annotations for each stacked slice and each class
    std::vector<std::pair<std::string, std::vector<cv::Point2f>>> all_polygons;
    int num_slices = projected_intensity_stack_result_.rows / _vertical_scans;

    auto resolve_morph_shape = [](const std::string& shape_name) -> int {
      if (shape_name == "ellipse") {
        return cv::MORPH_ELLIPSE;
      } else if (shape_name == "cross") {
        return cv::MORPH_CROSS;
      }
      return cv::MORPH_RECT;
    };

    const int morph_shape = resolve_morph_shape(auto_label_morph_kernel_shape_);
    const bool apply_morph_close = (auto_label_morph_kernel_width_ > 1 || auto_label_morph_kernel_height_ > 1);
    const int pad_x = auto_label_morph_kernel_width_ / 2 + 1;
    const int pad_y = auto_label_morph_kernel_height_ / 2 + 1;
    cv::Mat close_kernel;
    if (apply_morph_close) {
      close_kernel = cv::getStructuringElement(
        morph_shape, cv::Size(auto_label_morph_kernel_width_, auto_label_morph_kernel_height_));
    }

    const bool generate_boundaries =
      auto_label_boundary_enabled_ &&
      (auto_label_boundary_kernel_width_ > 1 || auto_label_boundary_kernel_height_ > 1);
    cv::Mat boundary_kernel;
    if (generate_boundaries) {
      const int boundary_morph_shape = resolve_morph_shape(auto_label_boundary_kernel_shape_);
      boundary_kernel = cv::getStructuringElement(
        boundary_morph_shape, cv::Size(auto_label_boundary_kernel_width_, auto_label_boundary_kernel_height_));
    }

    auto extract_polygons = [&](const cv::Mat& binary_mask, const std::string& label, int y_offset) {
      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(binary_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

      for (size_t c = 0; c < contours.size(); ++c) {
        if (contours[c].size() < 3 || cv::contourArea(contours[c]) < 2.0) {
          continue;
        }

        std::vector<cv::Point> poly;
        cv::approxPolyDP(contours[c], poly, 0.75, true);
        if (poly.size() < 3) {
          poly = contours[c];
        }
        if (poly.size() < 3) {
          continue;
        }

        std::vector<cv::Point2f> poly_global;
        poly_global.reserve(poly.size());
        for (const auto& pt : poly) {
          poly_global.emplace_back(static_cast<float>(pt.x), static_cast<float>(pt.y + y_offset));
        }
        all_polygons.emplace_back(label, std::move(poly_global));
      }
    };

    for (int s = 0; s < num_slices; ++s) {
      int y_offset = s * _vertical_scans;
      cv::Mat slice_img = projected_intensity_stack_result_(cv::Rect(0, y_offset, _horizontal_scans, _vertical_scans));

      std::set<int> class_ids;
      for (int r = 0; r < slice_img.rows; ++r) {
        const int* row_ptr = slice_img.ptr<int>(r);
        for (int c = 0; c < slice_img.cols; ++c) {
          if (row_ptr[c] > 0) {
            class_ids.insert(row_ptr[c]);
          }
        }
      }

      std::map<int, cv::Mat> closed_masks;
      cv::Mat claimed_mask = cv::Mat::zeros(slice_img.size(), CV_8UC1);
      for (int class_id : class_ids) {
        cv::Mat mask = (slice_img == class_id);
        cv::Mat closed;

        if (apply_morph_close) {
          cv::Mat padded, closed_padded;
          // Pad before morphological closing so boundary pixels (e.g. y = _vertical_scans - 1) are not eroded
          cv::copyMakeBorder(mask, padded, pad_y, pad_y, pad_x, pad_x, cv::BORDER_CONSTANT, cv::Scalar(0));
          cv::morphologyEx(padded, closed_padded, cv::MORPH_CLOSE, close_kernel);
          closed = closed_padded(cv::Rect(pad_x, pad_y, mask.cols, mask.rows));
          // Prevent morphological closing from bleeding into other classes or already-claimed pixels
          cv::Mat other_class_mask = (slice_img > 0) & (slice_img != class_id);
          closed.setTo(0, other_class_mask);
          closed.setTo(0, claimed_mask);
          cv::bitwise_or(closed, mask, closed);
        } else {
          closed = mask;
        }
        cv::bitwise_or(claimed_mask, closed, claimed_mask);

        extract_polygons(closed, "label_" + std::to_string(class_id), y_offset);
        if (generate_boundaries) {
          closed_masks.emplace(class_id, std::move(closed));
        }
      }

      if (generate_boundaries && closed_masks.size() >= 2) {
        std::map<int, cv::Mat> dilated_masks;
        for (const auto& [class_id, closed_mask] : closed_masks) {
          cv::Mat dilated;
          cv::dilate(closed_mask, dilated, boundary_kernel, cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
          dilated_masks.emplace(class_id, std::move(dilated));
        }

        for (auto it_a = dilated_masks.begin(); it_a != dilated_masks.end(); ++it_a) {
          for (auto it_b = std::next(it_a); it_b != dilated_masks.end(); ++it_b) {
            cv::Mat boundary_mask;
            cv::bitwise_and(it_a->second, it_b->second, boundary_mask);
            if (cv::countNonZero(boundary_mask) == 0) {
              continue;
            }
            const std::string boundary_label =
              "boundary_" + std::to_string(it_a->first) + "_" + std::to_string(it_b->first);
            extract_polygons(boundary_mask, boundary_label, y_offset);
          }
        }
      }
    }

    std::string json_file_name = mapping_dir_string_ + "/" + timestamp + "_" + spec + ".json";
    std::ofstream json_file(json_file_name);
    if (json_file.is_open()) {
      json_file << "{\n";
      json_file << "  \"version\": \"0.4.30\",\n";
      json_file << "  \"flags\": {},\n";
      json_file << "  \"shapes\": [\n";
      for (size_t i = 0; i < all_polygons.size(); ++i) {
        const std::string& label = all_polygons[i].first;
        const auto& poly = all_polygons[i].second;
        json_file << "    {\n";
        json_file << "      \"label\": \"" << label << "\",\n";
        json_file << "      \"text\": \"\",\n";
        json_file << "      \"points\": [\n";
        for (size_t j = 0; j < poly.size(); ++j) {
          json_file << "        [\n";
          json_file << "          " << poly[j].x << ",\n";
          json_file << "          " << poly[j].y << "\n";
          json_file << "        ]" << (j + 1 < poly.size() ? "," : "") << "\n";
        }
        json_file << "      ],\n";
        json_file << "      \"group_id\": null,\n";
        json_file << "      \"shape_type\": \"polygon\",\n";
        json_file << "      \"flags\": {}\n";
        json_file << "    }" << (i + 1 < all_polygons.size() ? "," : "") << "\n";
      }
      json_file << "  ],\n";
      json_file << "  \"imagePath\": \"" << base_image_name << "\",\n";
      json_file << "  \"imageData\": null,\n";
      json_file << "  \"imageHeight\": " << projected_intensity_stack_result_.rows << ",\n";
      json_file << "  \"imageWidth\": " << projected_intensity_stack_result_.cols << "\n";
      json_file << "}\n";
      json_file.close();
      RCLCPP_INFO(this->get_logger(), "Saved annotation json: %s", json_file_name.c_str());
    }
  }
}

void ImageProjectionTool::cliffSegmentation(
  cv::Mat& projected_intensity_image,
  const pcl::PointCloud<PointType>::Ptr& projected_intensity_cloud)
{
  if (projected_intensity_image.empty() || !projected_intensity_cloud || projected_intensity_cloud->empty()) {
    return;
  }

  const int rows = projected_intensity_image.rows;
  const int cols = projected_intensity_image.cols;

  // Map each pixel (img_row, viscolumnIdn) to its point index in projected_intensity_cloud
  // and compute average x, y, z over the last 5 img_row
  cv::Mat pt_idx_mat(rows, cols, CV_32S, cv::Scalar(-1));
  double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
  int bottom_count = 0;
  const int min_last_row = std::max(0, rows - 5);

  for (int i = 0; i < static_cast<int>(projected_intensity_cloud->points.size()); ++i) {
    const auto& pt = projected_intensity_cloud->points[i];
    int img_row = static_cast<int>(pt.intensity);
    int viscolumnIdn = static_cast<int>(std::lround((pt.intensity - img_row) * 10000.0f));

    if (img_row < 0 || img_row >= rows || viscolumnIdn < 0 || viscolumnIdn >= cols) {
      continue;
    }
    pt_idx_mat.at<int>(img_row, viscolumnIdn) = i;

    if (img_row >= min_last_row) {
      sum_x += pt.x;
      sum_y += pt.y;
      sum_z += pt.z;
      ++bottom_count;
    }
  }

  float avg_x = 0.0f, avg_y = 0.0f, avg_z = 0.0f;
  if (bottom_count > 0) {
    avg_x = static_cast<float>(sum_x / bottom_count);
    avg_y = static_cast<float>(sum_y / bottom_count);
    avg_z = static_cast<float>(sum_z / bottom_count);
  }

  cv::Mat segmented_image = projected_intensity_image.clone();
  const float cliff_dist_thresh_sq = 1.0f;

  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      int idx = pt_idx_mat.at<int>(r, c);
      if (idx < 0) {
        continue;
      }
      int class_id = projected_intensity_image.at<int>(r, c);
      if (class_id <= 0) {
        continue;
      }
      const auto& p1 = projected_intensity_cloud->points[idx];

      for (int dr = -1; dr <= 1; ++dr) {
        int nr = r + dr;
        if (nr < 0 || nr >= rows) {
          continue;
        }
        for (int dc = -1; dc <= 1; ++dc) {
          if (dr == 0 && dc == 0) {
            continue;
          }
          int nc = c + dc;
          if (nc < 0 || nc >= cols) {
            continue;
          }

          int nidx = pt_idx_mat.at<int>(nr, nc);
          if (nidx < 0) {
            continue;
          }
          if (projected_intensity_image.at<int>(nr, nc) != class_id) {
            continue;
          }
          const auto& p2 = projected_intensity_cloud->points[nidx];

          float dx = p1.x - p2.x;
          float dy = p1.y - p2.y;
          float dz = p1.z - p2.z;
          if (dx * dx + dy * dy + dz * dz > cliff_dist_thresh_sq) {
            segmented_image.at<int>(r, c) = 0;
            segmented_image.at<int>(nr, nc) = 0;
          }
        }
      }
    }
  }

  projected_intensity_image = segmented_image;
}





