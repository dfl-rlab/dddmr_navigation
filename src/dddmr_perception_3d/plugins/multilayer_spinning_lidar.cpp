/*
* BSD 3-Clause License

* Copyright (c) 2024, DDDMobileRobot

* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are met:

* 1. Redistributions of source code must retain the above copyright notice, this
*    list of conditions and the following disclaimer.

* 2. Redistributions in binary form must reproduce the above copyright notice,
*    this list of conditions and the following disclaimer in the documentation
*    and/or other materials provided with the distribution.

* 3. Neither the name of the copyright holder nor the names of its
*    contributors may be used to endorse or promote products derived from
*    this software without specific prior written permission.

* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
* AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
* IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
* DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
* FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
* DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
* SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
* CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
* OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
* OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
#include <perception_3d/multilayer_spinning_lidar.h>
#include <unordered_set>
#include <stdexcept>
#include <algorithm>
#include <omp.h>
#include <cmath>

PLUGINLIB_EXPORT_CLASS(perception_3d::MultiLayerSpinningLidar, perception_3d::Sensor)

namespace perception_3d
{


template<typename T, typename T2>
double getDistanceBTWPoints(T pt, T2 pt2){

  double dx = pt.x-pt2.x;
  double dy = pt.y-pt2.y;
  double dz = pt.z-pt2.z;
  return sqrt(dx*dx + dy*dy + dz*dz);
}

MultiLayerSpinningLidar::MultiLayerSpinningLidar(){
  return;
}

MultiLayerSpinningLidar::~MultiLayerSpinningLidar(){
}

void MultiLayerSpinningLidar::ptrInitial(){
  pcl_msg_.reset(new pcl::PointCloud<pcl::PointXYZ>);
  pcl_msg_gbl_.reset(new pcl::PointCloud<pcl::PointXYZ>);
  pc_current_window_.reset(new pcl::PointCloud<pcl::PointXYZI>);
  current_lethal_.reset(new pcl::PointCloud<pcl::PointXYZI>);
}

void MultiLayerSpinningLidar::onInitialize()
{ 

  ptrInitial();

  std::string node_name = std::string{node_->get_name()};

  node_->declare_parameter(name_ + ".topic", rclcpp::ParameterValue(""));
  node_->get_parameter(name_ + ".topic", topic_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "topic: %s", topic_.c_str());

  node_->declare_parameter(name_ + ".vertical_FOV_top", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".vertical_FOV_top", vertical_FOV_top_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "vertical_FOV_top: %.1f", vertical_FOV_top_);

  node_->declare_parameter(name_ + ".vertical_FOV_bottom", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".vertical_FOV_bottom", vertical_FOV_bottom_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "vertical_FOV_bottom: %.1f", vertical_FOV_bottom_);

  node_->declare_parameter(name_ + ".scan_effective_positive_start", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".scan_effective_positive_start", scan_effective_positive_start_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "scan_effective_positive_start: %.1f", scan_effective_positive_start_);

  node_->declare_parameter(name_ + ".scan_effective_positive_end", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".scan_effective_positive_end", scan_effective_positive_end_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "scan_effective_positive_end: %.1f", scan_effective_positive_end_);

  node_->declare_parameter(name_ + ".scan_effective_negative_start", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".scan_effective_negative_start", scan_effective_negative_start_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "scan_effective_negative_start: %.1f", scan_effective_negative_start_);

  node_->declare_parameter(name_ + ".scan_effective_negative_end", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".scan_effective_negative_end", scan_effective_negative_end_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "scan_effective_negative_end: %.1f", scan_effective_negative_end_);

  node_->declare_parameter(name_ + ".euclidean_cluster_extraction_tolerance", rclcpp::ParameterValue(0.5));
  node_->get_parameter(name_ + ".euclidean_cluster_extraction_tolerance", euclidean_cluster_extraction_tolerance_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "euclidean_cluster_extraction_tolerance: %.1f", euclidean_cluster_extraction_tolerance_);

  node_->declare_parameter(name_ + ".euclidean_cluster_extraction_min_cluster_size", rclcpp::ParameterValue(1));
  node_->get_parameter(name_ + ".euclidean_cluster_extraction_min_cluster_size", euclidean_cluster_extraction_min_cluster_size_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "euclidean_cluster_extraction_min_cluster_size: %d", euclidean_cluster_extraction_min_cluster_size_);

  node_->declare_parameter(name_ + ".euclidean_cluster_minimum_accepted_size", rclcpp::ParameterValue(10));
  node_->get_parameter(name_ + ".euclidean_cluster_minimum_accepted_size", euclidean_cluster_minimum_accepted_size_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "euclidean_cluster_minimum_accepted_size: %d", euclidean_cluster_minimum_accepted_size_);

  clock_ = node_->get_clock();
  last_observation_time_ = clock_->now();

  node_->declare_parameter(name_ + ".xy_resolution", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".xy_resolution", resolution_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "xy_resolution: %.2f", resolution_);

  node_->declare_parameter(name_ + ".height_resolution", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".height_resolution", height_resolution_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "height_resolution: %.2f", height_resolution_);

  node_->declare_parameter(name_ + ".marking_height", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".marking_height", marking_height_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "marking_height: %.2f", marking_height_);

  node_->declare_parameter(name_ + ".marking_minimum_height", rclcpp::ParameterValue(0.05));
  node_->get_parameter(name_ + ".marking_minimum_height", marking_minimum_height_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "marking_minimum_height: %.2f", marking_minimum_height_);
  
  // Zero keeps existing configurations unrestricted by a radial marking limit.
  marking_max_range_ = node_->declare_parameter<double>(name_ + ".marking_max_range", 0.0);
  if (!std::isfinite(marking_max_range_) || marking_max_range_ < 0.0) {
    throw std::invalid_argument(name_ + ".marking_max_range must be finite and nonnegative");
  }

  node_->declare_parameter(name_ + ".perception_window_size", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".perception_window_size", perception_window_size_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "perception_window_size: %.2f", perception_window_size_);

  node_->declare_parameter(name_ + ".segmentation_ignore_ratio", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".segmentation_ignore_ratio", segmentation_ignore_ratio_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "segmentation_ignore_ratio: %.2f", segmentation_ignore_ratio_);

  node_->declare_parameter(name_ + ".is_local_planner", rclcpp::ParameterValue(false));
  node_->get_parameter(name_ + ".is_local_planner", is_local_planner_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "is_local_planner: %d", is_local_planner_);

  node_->declare_parameter(name_ + ".expected_sensor_time", rclcpp::ParameterValue(0.0));
  node_->get_parameter(name_ + ".expected_sensor_time", expected_sensor_time_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "expected_sensor_time: %.2f", expected_sensor_time_);

  node_->declare_parameter(name_ + ".pub_gbl_marking_for_visualization", rclcpp::ParameterValue(false));
  node_->get_parameter(name_ + ".pub_gbl_marking_for_visualization", pub_gbl_marking_for_visualization_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "pub_gbl_marking_for_visualization: %d", pub_gbl_marking_for_visualization_);

  node_->declare_parameter(name_ + ".stitcher_num", rclcpp::ParameterValue(0));
  node_->get_parameter(name_ + ".stitcher_num", stitcher_num_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "stitcher_num: %d", stitcher_num_);  
  
  node_->declare_parameter(name_ + ".pub_gbl_marking_frequency", rclcpp::ParameterValue(1.0));
  node_->get_parameter(name_ + ".pub_gbl_marking_frequency", pub_gbl_marking_frequency_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "pub_gbl_marking_frequency: %.1f", pub_gbl_marking_frequency_);  

  sensor_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = sensor_cb_group_;

  sensor_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    topic_, rclcpp::QoS(rclcpp::KeepLast(1)).durability_volatile().best_effort(), 
    std::bind(&MultiLayerSpinningLidar::cbSensor, this, std::placeholders::_1), sub_options);
  
  std::string pre_topic_name = node_name + "/" + name_;
  pub_current_observation_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(pre_topic_name + "/current_observation", 2);
  pub_lethal_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(pre_topic_name + "/lethal", 2);

  pct_marking_ = std::make_shared<KDTreeMarking>(name_, &dGraph_, 
        gbl_utils_->getInscribedRadius(), gbl_utils_->getInflationRadius(), shared_data_, resolution_, height_resolution_);
  get_first_tf_ = false;
  
  if(!is_local_planner_){
    
    if(node_->declare_parameter<bool>(name_ + ".publish_fov_markers", false)){
      pub_marking_fov_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
          pre_topic_name + "/marking_fov", 1);
      pub_clearing_fov_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
          pre_topic_name + "/clearing_fov", 1);
    }

    pub_marked_voxel_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(pre_topic_name + "/marked_voxel", 2);
    pub_current_window_marking_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(pre_topic_name + "/current_window_marking", 2);
    pub_current_projected_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(pre_topic_name + "/current_projected", 2);
    pub_current_segmentation_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(pre_topic_name + "/current_segmentation", 2);
    pub_casting_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(pre_topic_name + "/tracing_objects", 2);
    pub_gbl_marking_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(pre_topic_name + "/global_marking", 2);
    pub_dGraph_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(pre_topic_name + "/dGraph", 2);

    marking_pub_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto publish_time = std::chrono::milliseconds(int(1000/pub_gbl_marking_frequency_));
    marking_pub_timer_ = node_->create_wall_timer(publish_time, std::bind(&MultiLayerSpinningLidar::pubUpdateLoop, this), marking_pub_cb_group_);
  }

}


void MultiLayerSpinningLidar::transformToPlaneEquation(
    const geometry_msgs::msg::TransformStamped& transform,
    pcl::ModelCoefficients::Ptr& coefficients,
    const Eigen::Vector3d& local_normal)
{
    coefficients->values.resize (4);

    Eigen::Isometry3d eigen_transform = tf2::transformToEigen(transform);

    Eigen::Vector3d position = eigen_transform.translation();

    Eigen::Vector3d normal = eigen_transform.rotation() * local_normal.normalized();

    double D = -normal.dot(position);

    coefficients->values[0] = normal.x();
    coefficients->values[1] = normal.y();
    coefficients->values[2] = normal.z();
    coefficients->values[3] = D;
}

void MultiLayerSpinningLidar::cbSensor(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{ 

  //@Protect Mark/Clear functions
  std::unique_lock<std::recursive_mutex> lock(shared_data_->ground_kdtree_cb_mutex_);

  //@ Sanity check
  rclcpp::Time time1(last_sensor_receiving_time_.stamp);
  rclcpp::Time time2(msg->header.stamp);
  rclcpp::Duration diff = time2 - time1;
  double seconds_between_expectation = fabs(diff.seconds() - expected_sensor_time_);
  last_sensor_receiving_time_ = msg->header;
  if(seconds_between_expectation>0.05 && diff.seconds()>expected_sensor_time_){
    RCLCPP_WARN_THROTTLE(node_->get_logger().get_child(name_), 
        *clock_, 1000, "Topic: %s received with lantency higher than your expection: %.3f seconds difference and your are expecting: %.3f", 
          topic_.c_str(), diff.seconds(), expected_sensor_time_);
  }

  //@if not stitch, save copy time
  pcl_msg_.reset(new pcl::PointCloud<pcl::PointXYZ>);
  //pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_msg (new pcl::PointCloud<pcl::PointXYZ>);
  if(stitcher_num_<=0){
    pcl::fromROSMsg(*msg, *pcl_msg_);
  }
  else{
    pcl::PointCloud<pcl::PointXYZ>::Ptr scan_msg (new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *scan_msg);
    
    if(pcl_stitcher_.size()<stitcher_num_){
      pcl_stitcher_.push_back(*scan_msg);
    }
    else{
      pcl_stitcher_.pop_front();
      pcl_stitcher_.push_back(*scan_msg);
    }
    
    for(auto si=pcl_stitcher_.begin(); si!=pcl_stitcher_.end();si++){
      *pcl_msg_ += (*si);
    }
  }

  //@Create two trans, baselink->sensor and map->baselink
  try
  {
    trans_b2s_ = gbl_utils_->tf2Buffer()->lookupTransform(
        gbl_utils_->getRobotFrame(), msg->header.frame_id, tf2::TimePointZero);

    trans_gbl2b_ = gbl_utils_->tf2Buffer()->lookupTransform(
        gbl_utils_->getGblFrame(), gbl_utils_->getRobotFrame(), tf2::TimePointZero);

  }
  catch (tf2::TransformException& e)
  {
    RCLCPP_INFO(node_->get_logger().get_child(name_), "Failed to get transforms: %s", e.what());
    return;
  }

  get_first_tf_ = true;
  
  RCLCPP_INFO_THROTTLE(node_->get_logger().get_child(name_), *clock_, 60000, "Receiving Lidar topic: %s", topic_.c_str());

  //@Justify affine 3d
  //Eigen::Affine3d a = tf2::transformToEigen(trans_gbl2b_);
  //Eigen::Affine3d b = tf2::transformToEigen(trans_b2s_);
  //Eigen::Affine3d c = tf2::transformToEigen(trans_gbl2s_);
  //Eigen::Affine3d d = a*b;

  //RCLCPP_INFO(node_->get_logger().get_child(name_), "trans: %f,%f,%f ---> %f,%f,%f", c.translation().x(),c.translation().y(),c.translation().z(), d.translation().x(),d.translation().y(),d.translation().z());
  //RCLCPP_INFO_STREAM(node_->get_logger().get_child(name_), "Rotation c: " << c.rotation());
  //RCLCPP_INFO_STREAM(node_->get_logger().get_child(name_), "Rotation d: " << d.rotation());
  
  Eigen::Affine3d trans_b2s_af3 = tf2::transformToEigen(trans_b2s_);
  pcl::transformPointCloud(*pcl_msg_, *pcl_msg_, trans_b2s_af3);
  pcl_msg_->header.frame_id = gbl_utils_->getRobotFrame();

  std::vector<int> indices;
  pcl_msg_->is_dense = false;
  pcl::removeNaNFromPointCloud(*pcl_msg_, *pcl_msg_, indices);

  //@Get affine tf from gbl to sensor
  Eigen::Affine3d trans_gbl2b_af3 = tf2::transformToEigen(trans_gbl2b_);
  trans_gbl2s_af3_ = trans_gbl2b_af3*trans_b2s_af3;
  trans_gbl2s_ = tf2::eigenToTransform (trans_gbl2s_af3_);

  pcl::PassThrough<pcl::PointXYZ> pass;
  pass.setInputCloud (pcl_msg_);
  pass.setFilterFieldName ("x");
  pass.setFilterLimits (-perception_window_size_, perception_window_size_);
  pass.filter (*pcl_msg_);
  pass.setInputCloud (pcl_msg_);
  pass.setFilterFieldName ("y");
  pass.filter (*pcl_msg_);
  pass.setInputCloud (pcl_msg_);
  pass.setFilterFieldName ("z");
  pass.setFilterLimits (marking_minimum_height_, marking_height_);
  pass.filter (*pcl_msg_);

  pcl::VoxelGrid<pcl::PointXYZ> sor;
  sor.setInputCloud (pcl_msg_);
  sor.setLeafSize (0.1f, 0.1f, 0.1f);
  sor.filter (*pcl_msg_);

  //pcl_msg_.reset(new pcl::PointCloud<pcl::PointXYZ>);
  //pcl_msg_ = pcl_msg;

  //@ update time
  last_observation_time_ = clock_->now();

  if(pub_current_observation_->get_subscription_count()>0){
    sensor_msgs::msg::PointCloud2 ros_pc2_msg;
    pcl::toROSMsg(*pcl_msg_, ros_pc2_msg);
    pub_current_observation_->publish(ros_pc2_msg);
  }
  if(pub_marking_fov_ && (pub_marking_fov_->get_subscription_count() ||
                          pub_clearing_fov_->get_subscription_count())){
    // Use the transforms captured with this observation, even if another scan arrives.
    const Eigen::Isometry3d base_in_map = tf2::transformToEigen(trans_gbl2b_);
    const auto sensor_in_map = trans_gbl2s_;
    const bool sparse_observation = pcl_msg_->size() <= 5;
    lock.unlock();
    publishFovMarkers(base_in_map, sensor_in_map, sparse_observation);
  }

}

void MultiLayerSpinningLidar::updateLethalPointCloud(){

  if(is_local_planner_){return;}

  std::unique_lock<std::recursive_mutex> lock(shared_data_->ground_kdtree_cb_mutex_);
  std::unique_lock<std::recursive_mutex> dgraph_lock(dgraph_mutex_);
  
  current_lethal_.reset(new pcl::PointCloud<pcl::PointXYZI>);
  for(auto it=pct_marking_->lethal_map_.begin(); it!=pct_marking_->lethal_map_.end(); it++){
    pcl::PointXYZI ipt;
    ipt.x = shared_data_->pcl_ground_->points[(*it).first].x;
    ipt.y = shared_data_->pcl_ground_->points[(*it).first].y;
    ipt.z = shared_data_->pcl_ground_->points[(*it).first].z;
    current_lethal_->push_back(ipt);
    //RCLCPP_INFO(node_->get_logger(), "Lethal: %.2f, %.2f, %2.f", ipt.x, ipt.y, ipt.z);
  }
  dgraph_lock.unlock();
  lock.unlock();

  if(pub_lethal_->get_subscription_count()>0){
    sensor_msgs::msg::PointCloud2 ros_pc2_msg;
    current_lethal_->header.frame_id = gbl_utils_->getGblFrame();
    pcl::toROSMsg(*current_lethal_, ros_pc2_msg);
    pub_lethal_->publish(ros_pc2_msg);
  }
  
}

void MultiLayerSpinningLidar::updateDGraphInWindow(const geometry_msgs::msg::TransformStamped& trans_gbl2b_local){

  std::unique_lock<std::recursive_mutex> dgraph_lock(dgraph_mutex_);
  //@ all cluster examined, rebuild kdtree for clearing
  pct_marking_->updateKDTree();
  
  //@ extract centroids in perception window and infalte them
  pcl::PointCloud<PointXYZU64>::Ptr centroids_for_dgraph (new pcl::PointCloud<PointXYZU64>);
  //@ find centroids if not empty
  if(!pct_marking_->marking_pc_->empty()){
    PointXYZU64 robot_position_u64;
    robot_position_u64.x = trans_gbl2b_local.transform.translation.x;
    robot_position_u64.y = trans_gbl2b_local.transform.translation.y;
    robot_position_u64.z = trans_gbl2b_local.transform.translation.z;
    std::vector<pcl::index_t> idx_centroids;
    std::vector<float> sqdist_centroids;
    //pct_marking_->kdtree_marking_->radiusSearch(robot_position_u64, 1.2*perception_window_size_, idx_centroids, sqdist_centroids);
    pct_marking_->radiusSearchWiCheck(robot_position_u64, 1.2*perception_window_size_, idx_centroids, sqdist_centroids);
    for (auto point_idx : idx_centroids) {
      centroids_for_dgraph->push_back(pct_marking_->marking_pc_->points[point_idx]);
    }
  }


  //@ extract ground region for update
  pcl::PointXYZI robot_position;
  robot_position.x = trans_gbl2b_local.transform.translation.x;
  robot_position.y = trans_gbl2b_local.transform.translation.y;
  robot_position.z = trans_gbl2b_local.transform.translation.z;
  std::vector<pcl::index_t> idx_ground;
  std::vector<float> sqdist_ground;
  std::vector<pcl::index_t> idx_ground_filtered;
  shared_data_->kdtree_ground_->radiusSearch(robot_position, 2*perception_window_size_, idx_ground, sqdist_ground);
  for (auto point_idx : idx_ground) {
    if(fabs(shared_data_->pcl_ground_->points[point_idx].z - robot_position.z)<1.0)
      idx_ground_filtered.push_back(point_idx);
  }

  //@ update dgraph of ground region based on marked centroids
  projected_cloud_clusters_.clear();
  pct_marking_->updateDGraph(centroids_for_dgraph, idx_ground_filtered, projected_cloud_clusters_);
}

void MultiLayerSpinningLidar::convertPclMsgToGbl(geometry_msgs::msg::TransformStamped* trans_gbl2b_out,
                                               Eigen::Vector3d* sensor_origin_out){
  std::unique_lock<std::recursive_mutex> lock(shared_data_->ground_kdtree_cb_mutex_);
  if (sensor_origin_out) {
    *sensor_origin_out = trans_gbl2s_af3_.translation();
  }
  if(trans_gbl2b_out != nullptr){
    *trans_gbl2b_out = trans_gbl2b_;
  }
  sensor_current_observation_.reset(new pcl::PointCloud<pcl::PointXYZI>);
  pcl_msg_gbl_.reset(new pcl::PointCloud<pcl::PointXYZ>);
  Eigen::Affine3d trans_gbl2b_af3 = tf2::transformToEigen(trans_gbl2b_);
  pcl::transformPointCloud(*pcl_msg_, *pcl_msg_gbl_, trans_gbl2b_af3);
  pcl_msg_gbl_->header.frame_id = gbl_utils_->getGblFrame();
  std::vector<int> indices;
  pcl_msg_gbl_->is_dense = false;
  pcl::removeNaNFromPointCloud(*pcl_msg_gbl_, *pcl_msg_gbl_, indices);
  observation_clear_ = (pcl_msg_gbl_->points.size() <= 5);

}

void MultiLayerSpinningLidar::selfMark(){

  if(is_local_planner_){return;}

  if(! get_first_tf_){
    RCLCPP_INFO_THROTTLE(node_->get_logger().get_child(name_), *clock_, 1, "Wait for TF between global frame to sensor, either your TF tree is corrupted or your sensor did not send any msg to topic: %s", topic_.c_str());
    return;
  }
    
  if(! shared_data_->is_static_layer_ready_){
    RCLCPP_INFO_THROTTLE(node_->get_logger().get_child(name_), *clock_, 1, "Wait for static layer ready.");
    return;
  }

  if(!shared_data_->isAllLayersBeenReset()){
    return;
  }

  //@ Transform into global frame (locks ground_kdtree_cb_mutex_ during conversion and unlocks on return)
  geometry_msgs::msg::TransformStamped trans_gbl2b_local;
  Eigen::Vector3d sensor_origin;
  convertPclMsgToGbl(&trans_gbl2b_local, &sensor_origin);
  if(observation_clear_){
    updateDGraphInWindow(trans_gbl2b_local);
    return;
  }
  
  pcl::search::KdTree<pcl::PointXYZ>::Ptr pc_kdtree (new pcl::search::KdTree<pcl::PointXYZ>);
  pc_kdtree->setInputCloud (pcl_msg_gbl_);

  std::vector<pcl::PointIndices> cluster_indices_segmentation;
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec_segmentation;
  ec_segmentation.setClusterTolerance (euclidean_cluster_extraction_tolerance_);
  ec_segmentation.setMinClusterSize (euclidean_cluster_extraction_min_cluster_size_);
  ec_segmentation.setMaxClusterSize (pcl_msg_gbl_->points.size());
  ec_segmentation.setSearchMethod (pc_kdtree);
  ec_segmentation.setInputCloud (pcl_msg_gbl_);
  ec_segmentation.extract (cluster_indices_segmentation);


  float intensity_cnt = 100;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_clusters (new pcl::PointCloud<pcl::PointXYZI>);
  for (std::vector<pcl::PointIndices>::const_iterator it = cluster_indices_segmentation.begin (); it != cluster_indices_segmentation.end (); ++it)
  {

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_cluster (new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointXYZI centroid;
    for (std::vector<int>::const_iterator pit = it->indices.begin (); pit != it->indices.end (); ++pit){
      
      //@For visualization purpose
      pcl::PointXYZI i_pt;
      i_pt.x = pcl_msg_gbl_->points[*pit].x;
      i_pt.y = pcl_msg_gbl_->points[*pit].y;
      i_pt.z = pcl_msg_gbl_->points[*pit].z;
      i_pt.intensity = intensity_cnt;
      centroid.x += i_pt.x;
      centroid.y += i_pt.y;
      centroid.z += i_pt.z;

      cloud_cluster->points.push_back(i_pt); 
      cloud_clusters->points.push_back(i_pt);

    }

    if(cloud_cluster->points.size()<euclidean_cluster_minimum_accepted_size_)
      continue;

    centroid.x/=it->indices.size();
    centroid.y/=it->indices.size();
    centroid.z/=it->indices.size();
    centroid.intensity = intensity_cnt;
    cloud_clusters->points.push_back(centroid);   
    intensity_cnt += 100;
    
    //@ Sometimes the lidar accidently add ground scan (due to lego loam did not segment them correctly)
    //@ Therefore we implement following temporal solution -> when cluster center attaches ground, ignore it!
    std::vector<int> id(1);
    std::vector<float> sqdist(1);
    if(shared_data_->kdtree_ground_->radiusSearch(centroid, 0.05, id, sqdist, 1)){
      continue;
    }


    //@ Test a cluster is in static. If the cluster is in static, we dont need to add it because we can save memory.
    pcl::VoxelGrid<pcl::PointXYZI> sor;
    sor.setInputCloud (cloud_cluster);
    sor.setLeafSize (0.2f, 0.2f, 0.2f);
    sor.filter (*cloud_cluster);
    size_t hit=0;
    id.clear();
    sqdist.clear();
    if(segmentation_ignore_ratio_<=0.999){
      for(auto a_pt=cloud_cluster->points.begin();a_pt!=cloud_cluster->points.end();a_pt++){
        if(shared_data_->kdtree_map_->radiusSearch(centroid, 0.1, id, sqdist, 1)){
          hit++;
          if(hit>cloud_cluster->points.size()*segmentation_ignore_ratio_)
            break;
        }
      }      
    }

    if(hit<=cloud_cluster->points.size()*segmentation_ignore_ratio_){

      //@ Project pc base on robot RPY:
      // This is not the perfect solution, because the robot may stand on the ground but the obstalce in on slope
      // Maybe the best approach is to project base on the ground normal
      /*
      tf2::Quaternion rotation(trans_gbl2b_.transform.rotation.x, trans_gbl2b_.transform.rotation.y, trans_gbl2b_.transform.rotation.z, trans_gbl2b_.transform.rotation.w);
      tf2::Vector3 vector(0, 0, 1);
      tf2::Vector3 base_link_normal = tf2::quatRotate(rotation, vector);

      pcl::ModelCoefficients::Ptr coefficients (new pcl::ModelCoefficients ());
      coefficients->values.resize (4);
      coefficients->values[0] = base_link_normal[0];
      coefficients->values[1] = base_link_normal[1];
      coefficients->values[2] = base_link_normal[2];
      double d = -trans_gbl2b_.transform.translation.x*base_link_normal[0]-trans_gbl2b_.transform.translation.y*base_link_normal[1]-trans_gbl2b_.transform.translation.z*base_link_normal[2];
      coefficients->values[3] = d;
      */
      pcl::ModelCoefficients::Ptr coefficients (new pcl::ModelCoefficients ());
      transformToPlaneEquation(trans_gbl2b_local, coefficients, Eigen::Vector3d::UnitZ());
      //@ store the cluster in marking
      //@ consider rounding problem, we have to convert the centroid coordinate back by resolution
      const auto voxelized_centroid = markingFovPoint(centroid);

      //@ push_back centroid since it is used to represent the cluster
      pcl::PointXYZ pt_centroid;
      pt_centroid.x = centroid.x; pt_centroid.y = centroid.y; pt_centroid.z = centroid.z;
      //pcl_msg_gbl_->push_back(pt_centroid);
      cloud_cluster->push_back(centroid);

      if(withinMarkingRange(centroid.getVector3fMap().cast<double>(), sensor_origin) &&
         isinLidarObservation(voxelized_centroid)){
        PointXYZU64 p64;
        p64.x = centroid.x; p64.y=centroid.y; p64.z=centroid.z;
        std::unique_lock<std::recursive_mutex> dgraph_lock(dgraph_mutex_);
        pct_marking_->addPCPtr(p64, cloud_cluster, coefficients);
      }
    }
    else{
      RCLCPP_DEBUG(node_->get_logger().get_child(name_), "Reject cluster with size: %lu at %f,%f,%f, because it is located in the static layer", cloud_cluster->points.size(), centroid.x, centroid.y, centroid.z);
    }
    
  }
  
  updateDGraphInWindow(trans_gbl2b_local);

  if(pub_current_projected_->get_subscription_count()>0){
    sensor_msgs::msg::PointCloud2 ros_pc2_msg;
    projected_cloud_clusters_.header.frame_id = gbl_utils_->getGblFrame();
    pcl::toROSMsg(projected_cloud_clusters_, ros_pc2_msg);
    pub_current_projected_->publish(ros_pc2_msg);
  }

  if(pub_current_segmentation_->get_subscription_count()>0){
    sensor_msgs::msg::PointCloud2 ros_pc2_msg;
    cloud_clusters->header.frame_id = gbl_utils_->getGblFrame();
    pcl::toROSMsg(*cloud_clusters, ros_pc2_msg);
    pub_current_segmentation_->publish(ros_pc2_msg);
  }

}

void MultiLayerSpinningLidar::selfClear(){
  
  if(is_local_planner_){return;}

  if(! get_first_tf_){
    RCLCPP_INFO_THROTTLE(node_->get_logger().get_child(name_), *clock_, 1, "Wait for TF between global frame to sensor, either your TF tree is corrupted or your sensor did not send any msg to topic: %s", topic_.c_str());
    return;
  }
    
  if(! shared_data_->is_static_layer_ready_){
    RCLCPP_INFO_THROTTLE(node_->get_logger().get_child(name_), *clock_, 1, "Wait for static layer ready.");
    return;
  }

  if(shared_data_->dgraph_update_request_[name_]){
    //@ need to regenerate dynamic graph
    resetdGraph();
    shared_data_->dgraph_update_request_[name_] = false;
  }

  convertPclMsgToGbl();
  
  /* uncomment below to consider cross floor clearing: good ground needed
  //@ extract ground region for casting, for example, the marking at lower/higher level should not be casting, they will be rejected by floors
  pcl::PointCloud<pcl::PointXYZ> ground_cloud_around_robot;
  pcl::PointXYZI robot_position;
  robot_position.x = trans_gbl2b_.transform.translation.x;
  robot_position.y = trans_gbl2b_.transform.translation.y;
  robot_position.z = trans_gbl2b_.transform.translation.z;
  std::vector<pcl::index_t> idx_ground;
  std::vector<float> sqdist_ground;
  std::vector<pcl::index_t> idx_ground_filtered;
  shared_data_->kdtree_ground_->radiusSearch(robot_position, 2*perception_window_size_, idx_ground, sqdist_ground);
  for (auto point_idx : idx_ground) {
    pcl::PointXYZ pt;
    pt.x = shared_data_->pcl_ground_->points[point_idx].x;
    pt.y = shared_data_->pcl_ground_->points[point_idx].y;
    pt.z = shared_data_->pcl_ground_->points[point_idx].z;
    ground_cloud_around_robot.push_back(pt);  
  }
  *pcl_msg_gbl_ += ground_cloud_around_robot;
  */

  pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kdtree_last_observation(new pcl::KdTreeFLANN<pcl::PointXYZ>());
  if(!observation_clear_){
    kdtree_last_observation->setInputCloud(pcl_msg_gbl_);
  }
  
  std::unique_lock<std::recursive_mutex> dgraph_lock(dgraph_mutex_);
  //@ if we have few marking
  if(pct_marking_->marking_pc_->points.size()<5){
    RCLCPP_INFO_THROTTLE(node_->get_logger().get_child(name_), *clock_, 1000, "Marking less than 5 points");
  }
  visualization_msgs::msg::MarkerArray markerArray;
  pc_current_window_.reset(new pcl::PointCloud<pcl::PointXYZI>);


  size_t cleared_cnt = 0;
  
  //@ search marked points around robot
  int hist_crossing_floor = 0;
  int hist_not_in_fov = 0;
  int hist_skip_clear_this_segmentation = 0;
  PointXYZU64 robot_position_u64;
  robot_position_u64.x = trans_gbl2b_.transform.translation.x;
  robot_position_u64.y = trans_gbl2b_.transform.translation.y;
  robot_position_u64.z = trans_gbl2b_.transform.translation.z;
  std::vector<pcl::index_t> pointIdxRadiusSearch;
  std::vector<pcl::index_t> indices_to_remove;
  std::vector<float> pointRadiusSquaredDistance;
  pct_marking_->radiusSearchWiCheck(robot_position_u64, 1.2*perception_window_size_, pointIdxRadiusSearch, pointRadiusSquaredDistance);
  for(auto nearest_point_idx=pointIdxRadiusSearch.begin(); nearest_point_idx!=pointIdxRadiusSearch.end(); nearest_point_idx++){
    
    PointXYZU64 pt64 = pct_marking_->marking_pc_->points[*nearest_point_idx];
    pcl::PointXYZ pt;
    std::uint64_t pt_hash;
    pt.x = pct_marking_->marking_pc_->points[*nearest_point_idx].x;
    pt.y = pct_marking_->marking_pc_->points[*nearest_point_idx].y;
    pt.z = pct_marking_->marking_pc_->points[*nearest_point_idx].z;
    pt_hash = pct_marking_->int16ToUint64(pct_marking_->marking_pc_->points[*nearest_point_idx].xshort, 
                                          pct_marking_->marking_pc_->points[*nearest_point_idx].yshort,
                                          pct_marking_->marking_pc_->points[*nearest_point_idx].zshort);
    
    pcl::PointCloud<pcl::PointXYZI> casting_check;
    if(!isinLidarObservation(pt)){
      *pc_current_window_ += (*pct_marking_->getMarkingCloudFromHash(pt_hash));
      hist_not_in_fov++;
      continue;
    }
    else{
      //@ get point cloud along the ray for casting
      bool skip_clear_this_segmentation = false;
      if(!observation_clear_){
        //@ create a pointcloud that actually is a line composed of many descrete points, and then we can check radius along this line
        getCastingPointCloud(pt, casting_check);
        //@ we loop this "line" and do radius search to see if there is any obstacle, if there is an obstacle, it means this line is blocked, so ray trace fail
        for(auto a_pt=casting_check.points.begin(); a_pt!=casting_check.points.end(); a_pt++){
          //@ when casting back for last 5 cm, ignore it, because dirty lidar may cause casting fail
          if((*a_pt).intensity<0.05)
            break;
          if((*a_pt).intensity>perception_window_size_){
            skip_clear_this_segmentation = true;
            break;
          }
          //@ Create a point for kd-tree
          pcl::PointXYZ pt_i;
          pt_i.x = (*a_pt).x;
          pt_i.y = (*a_pt).y;
          pt_i.z = (*a_pt).z;
          //double search_distance =  (*a_pt).intensity/20. + 0.01; //@ decrease spot size, ex: at 1.0 meter look for 5 cm;
          //search_distance = std::min(search_distance, 0.1);
          double search_distance = std::max(resolution_, height_resolution_);
          std::vector<int> id;
          std::vector<float> sqdist;
          if(kdtree_last_observation->radiusSearch(pt_i, search_distance, id, sqdist)>0){
            //@ ray hits obstacle, we skip clearing this segmentation
            skip_clear_this_segmentation = true;
            //RCLCPP_INFO(node_->get_logger().get_child(name_), "b: %.3f, %.3f, %.3f, %.3f", (*a_pt).x, (*a_pt).y, (*a_pt).z, (*a_pt).intensity);
            break;
          }
        }            
      }
      else{
        //no point cloud in observation, clear everything
      }

      //Hit obstacle when ray tracing, so we skip clearing->meaning that we add this segmentation to the observation
      if(skip_clear_this_segmentation){
        *pc_current_window_ += (*pct_marking_->getMarkingCloudFromHash(pt_hash));
        hist_skip_clear_this_segmentation++;
        continue;
      }

      std::vector<int> id;
      std::vector<float> sqdist;
      //@ I am not sure what happen below, looks like I redo check again but the threshold (1) is different
      if(!observation_clear_ && kdtree_last_observation->radiusSearch(pt, resolution_, id, sqdist)>1){
        *pc_current_window_ += (*pct_marking_->getMarkingCloudFromHash(pt_hash));
      }       
      else{
        addCastingMarker(pt, cleared_cnt, markerArray);
        pct_marking_->removePCPtr(pt64);
        indices_to_remove.push_back(*nearest_point_idx);
        cleared_cnt++;
      } 

    }
  }


  //RCLCPP_INFO(node_->get_logger().get_child(name_), "Hist cross floor: %d, Hist not in fov: %d, Hist skip clear: %d", 
  //                hist_crossing_floor, hist_not_in_fov, hist_skip_clear_this_segmentation);
  //@ a batch removed pt64, now remove them from marking_pc_

  const float nan_val = std::numeric_limits<float>::quiet_NaN();
  const size_t num_indices = indices_to_remove.size();

  // In-place modification is inherently thread-safe since 
  // each thread writes to a distinct index location.
  #pragma omp parallel for schedule(static)
  for (size_t i = 0; i < num_indices; ++i) {
    int idx = indices_to_remove[i];
    if (idx >= 0 && static_cast<size_t>(idx) < pct_marking_->marking_pc_->size()) {
      pct_marking_->marking_pc_->points[idx].x = nan_val;
      pct_marking_->marking_pc_->points[idx].y = nan_val;
      pct_marking_->marking_pc_->points[idx].z = nan_val;
    }
  }
  pcl::PointCloud<PointXYZU64>::Ptr new_marking_pc(new pcl::PointCloud<PointXYZU64>);
  new_marking_pc->points.resize(pct_marking_->marking_pc_->points.size() - num_indices);

  const size_t total_pts = pct_marking_->marking_pc_->points.size();
  std::vector<size_t> thread_offsets;

  #pragma omp parallel
  {
    int thread_id = omp_get_thread_num();
    int num_threads = omp_get_num_threads();

    #pragma omp single
    {
      thread_offsets.resize(num_threads + 1, 0);
    }

    size_t chunk_size = (total_pts + num_threads - 1) / num_threads;
    size_t start_idx = std::min(static_cast<size_t>(thread_id) * chunk_size, total_pts);
    size_t end_idx = std::min(start_idx + chunk_size, total_pts);

    size_t valid_cnt = 0;
    for (size_t i = start_idx; i < end_idx; ++i) {
      if (!std::isnan(pct_marking_->marking_pc_->points[i].x)) {
        valid_cnt++;
      }
    }
    thread_offsets[thread_id + 1] = valid_cnt;

    #pragma omp barrier

    #pragma omp single
    {
      for (int t = 0; t < num_threads; ++t) {
        thread_offsets[t + 1] += thread_offsets[t];
      }
    }

    size_t out_idx = thread_offsets[thread_id];
    for (size_t i = start_idx; i < end_idx; ++i) {
      const auto& pt = pct_marking_->marking_pc_->points[i];
      if (!std::isnan(pt.x)) {
        new_marking_pc->points[out_idx++] = pt;
      }
    }
  }

  pct_marking_->marking_pc_ = new_marking_pc;
  //@update kdtree for marking to find closest centroid
  pct_marking_->updateKDTree();

  //@ put to current observation, different for global/local
  if(pub_casting_->get_subscription_count()>0){
    pub_casting_->publish(markerArray);
  }

  if(pub_current_window_marking_->get_subscription_count()>0){
    sensor_msgs::msg::PointCloud2 ros_pc2_msg;
    pc_current_window_->header.frame_id = gbl_utils_->getGblFrame();
    pcl::toROSMsg(*pc_current_window_, ros_pc2_msg);
    pub_current_window_marking_->publish(ros_pc2_msg);     
  }

  if(pub_marked_voxel_->get_subscription_count()>0){
    sensor_msgs::msg::PointCloud2 ros_pc2_msg;
    pct_marking_->marking_pc_->header.frame_id = gbl_utils_->getGblFrame();
    pcl::toROSMsg(*pct_marking_->marking_pc_, ros_pc2_msg);
    dgraph_lock.unlock();
    pub_marked_voxel_->publish(ros_pc2_msg);     
  }
  else{
    dgraph_lock.unlock();
  }

}

void MultiLayerSpinningLidar::getCastingPointCloud(pcl::PointXYZ& cluster_center, pcl::PointCloud<pcl::PointXYZI>& pc_for_check){

  //@We leverage intensity as distance from cluster_center to check point
  pcl::PointXYZI a_pt_s;
  a_pt_s.x = trans_gbl2s_af3_.translation().x();
  a_pt_s.y = trans_gbl2s_af3_.translation().y();
  a_pt_s.z = trans_gbl2s_af3_.translation().z();

  float dX =
      trans_gbl2s_af3_.translation().x() - cluster_center.x;
  float dY =
      trans_gbl2s_af3_.translation().y() - cluster_center.y;
  float dZ =
      trans_gbl2s_af3_.translation().z() - cluster_center.z;
  
  float distance = sqrt(dX*dX + dY*dY + dZ*dZ);
  //@ Distance is the distance from point sample to sensor
  distance = distance/0.05; //sample by every 5 cm
  float dt = 1/distance;
  for(float t=0; t<=1.0; t+=dt){
    pcl::PointXYZI a_pt;
    a_pt.intensity = 0.0;
    a_pt.x = cluster_center.x + dX*t;
    a_pt.y = cluster_center.y + dY*t;
    a_pt.z = cluster_center.z + dZ*t;
    a_pt.intensity = getDistanceBTWPoints(a_pt_s, a_pt);  
    pc_for_check.push_back(a_pt); 
  }
  
  //@ Generate t=1.0
  pcl::PointXYZI a_pt;
  a_pt.intensity = 0.0;
  a_pt.x = cluster_center.x + dX;
  a_pt.y = cluster_center.y + dY;
  a_pt.z = cluster_center.z + dZ;
  a_pt.intensity = getDistanceBTWPoints(a_pt_s, a_pt);  
  pc_for_check.push_back(a_pt); 
  /*
  double l = cluster_center.x - trans_gbl2s_af3_.translation().x();
  double m = cluster_center.y - trans_gbl2s_af3_.translation().y();
  double n = cluster_center.z - trans_gbl2s_af3_.translation().z();


  if(n>=0){
    for(auto step_z=cluster_center.z;step_z>=trans_gbl2s_af3_.translation().z();step_z=step_z-0.05){
      pcl::PointXYZI pt;
      pt.z = step_z;
      pt.y = (pt.z- cluster_center.z)/n * m + cluster_center.y;
      pt.x = (pt.z- cluster_center.z)/n * l + cluster_center.x; 
      pt.intensity = getDistanceBTWPoints(cluster_center, pt);  
      pc_for_check.push_back(pt); 
    }
  }
  else{
    for(auto step_z=cluster_center.z;step_z<=trans_gbl2s_af3_.translation().z();step_z=step_z+0.05){
      pcl::PointXYZI pt;
      pt.z = step_z;
      pt.y = (pt.z- cluster_center.z)/n * m + cluster_center.y;
      pt.x = (pt.z- cluster_center.z)/n * l + cluster_center.x;   
      pt.intensity = getDistanceBTWPoints(cluster_center, pt);  
      pc_for_check.push_back(pt); 
    }    
  }
  */
}

bool MultiLayerSpinningLidar::withinMarkingRange(
    const Eigen::Vector3d& centroid, const Eigen::Vector3d& sensor_origin) const {
  return marking_max_range_ == 0.0 ||
         (centroid - sensor_origin).squaredNorm() <= marking_max_range_ * marking_max_range_;
}

pcl::PointXYZ MultiLayerSpinningLidar::markingFovPoint(const pcl::PointXYZI& centroid) const {
  pcl::PointXYZ voxelized_centroid;
  voxelized_centroid.x = int(centroid.x/resolution_) * resolution_;
  voxelized_centroid.y = int(centroid.y/resolution_) * resolution_;
  voxelized_centroid.z = int(centroid.z/height_resolution_) * height_resolution_;
  return voxelized_centroid;
}

bool MultiLayerSpinningLidar::isinLidarObservation(const pcl::PointXYZ& pc) const {
  return isinLidarObservation(pc, trans_gbl2s_);
}

bool MultiLayerSpinningLidar::isinLidarObservation(
    const pcl::PointXYZ& pc, const geometry_msgs::msg::TransformStamped& sensor_in_map) const {
  
  //@ Solving vertical distance to sensor plan, so we can compute sin for vertical FOV check
  
  tf2::Quaternion rotation(sensor_in_map.transform.rotation.x, sensor_in_map.transform.rotation.y, sensor_in_map.transform.rotation.z, sensor_in_map.transform.rotation.w);
  tf2::Vector3 vector(0, 0, 1);
  tf2::Vector3 sensor_normal = tf2::quatRotate(rotation, vector);

  double d = -sensor_in_map.transform.translation.x*sensor_normal[0]-sensor_in_map.transform.translation.y*sensor_normal[1]-sensor_in_map.transform.translation.z*sensor_normal[2];
  double p2plane = pc.x*sensor_normal[0]+pc.y*sensor_normal[1]+pc.z*sensor_normal[2]+d;
  double dx = pc.x-sensor_in_map.transform.translation.x;
  double dy = pc.y-sensor_in_map.transform.translation.y;
  double dz = pc.z-sensor_in_map.transform.translation.z;
  double p2s = sqrt(dx*dx+dy*dy+dz*dz);
  double result = asin (p2plane/p2s) * 180.0 / 3.1415926535;
  if(result<vertical_FOV_bottom_ || result>vertical_FOV_top_)
    return false;
  
  //@ Leverage shortest angle to rule out yaw angle
  
  // Generate a pose pointing from sensor to cloud centroid
  // Remember, here we are all in global frame
  
  double vx,vy,vz;
  vx = pc.x - sensor_in_map.transform.translation.x;
  vy = pc.y - sensor_in_map.transform.translation.y;
  vz = pc.z - sensor_in_map.transform.translation.z;
  double unit = sqrt(vx*vx + vy*vy + vz*vz);
  
  tf2::Vector3 axis_vector(vx/unit, vy/unit, vz/unit);

  tf2::Vector3 up_vector(1.0, 0.0, 0.0);
  tf2::Vector3 right_vector = axis_vector.cross(up_vector);
  right_vector.normalized();
  tf2::Quaternion q(right_vector, -1.0*acos(axis_vector.dot(up_vector)));
  q.normalize();
  
  //@ We generate vector from sensor to cluster, and set origin by sensor translation, so we get sensor->sensor_pointing_centroid 
  tf2::Transform tf2_gbl2sensor_pointing_clustercentroid;
  tf2_gbl2sensor_pointing_clustercentroid.setRotation(q);
  tf2_gbl2sensor_pointing_clustercentroid.setOrigin(tf2::Vector3(sensor_in_map.transform.translation.x, sensor_in_map.transform.translation.y, sensor_in_map.transform.translation.z));
   
  //@Transform trans_gbl2s_ to tf2 -> Get sensor to global, so that we later can get base_link2gbl * gbl2lastpose
  tf2::Stamped<tf2::Transform> tf2_trans_gbl2s;
  tf2::fromMsg(sensor_in_map, tf2_trans_gbl2s);
  auto tf2_trans_gbl2s_inverse = tf2_trans_gbl2s.inverse();
  //@ Get sensor to cluster centroid
  tf2::Transform tf2_sensor2sensor_pointing_clustercentroid;
  tf2_sensor2sensor_pointing_clustercentroid.mult(tf2_trans_gbl2s_inverse, tf2_gbl2sensor_pointing_clustercentroid);
  //@Get RPY
  tf2::Matrix3x3 m(tf2_sensor2sensor_pointing_clustercentroid.getRotation());
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);
  //Although the test shows that yaw is already the shortest, we will use shortest_angular_distance anyway.
  yaw = angles::shortest_angular_distance(0.0, yaw);
  yaw = yaw * 180.0 / 3.1415926535;// change to degree
  if(yaw>=0 && (yaw<scan_effective_positive_start_ || yaw>scan_effective_positive_end_))
    return false;
  else if(yaw<0 && (yaw>scan_effective_negative_start_ || yaw<scan_effective_negative_end_))
    return false;
  else
    return true;

}

namespace {
using Marker = visualization_msgs::msg::Marker;
using MarkerArray = visualization_msgs::msg::MarkerArray;

Marker wireMarker(const std_msgs::msg::Header& header, const std::string& name,
                  float r, float g, float b, float alpha) {
  Marker m;
  m.header = header;
  m.ns = name;
  m.type = Marker::LINE_LIST;
  m.pose.orientation.w = 1.0;
  m.scale.x = 0.01;
  m.color.r = r;
  m.color.g = g;
  m.color.b = b;
  m.color.a = alpha;
  return m;
}

// Break lines at rejected samples instead of joining across a gap in the FOV.
template<class Position, class Accept>
void sampledLine(Marker& marker, int steps, Position position, Accept accept) {
  geometry_msgs::msg::Point previous;
  bool previous_visible = false;
  for (int i = 0; i <= steps; ++i) {
    const Eigen::Vector3d xyz = position(static_cast<double>(i) / steps);
    geometry_msgs::msg::Point point;
    point.x = xyz.x();
    point.y = xyz.y();
    point.z = xyz.z();
    const bool visible = accept(xyz);
    if (visible && previous_visible) {
      marker.points.push_back(previous);
      marker.points.push_back(point);
    }
    previous = point;
    previous_visible = visible;
  }
}

Marker surfaceMarker(const Marker& outline, float alpha) {
  Marker face = outline;
  face.id = 1;
  face.type = Marker::TRIANGLE_LIST;
  face.scale.x = face.scale.y = face.scale.z = 1.0;
  face.color.a = alpha;
  return face;
}

// Tessellate a parametric face. On partial triangles, find the cut on the
// surface itself so sphere vertices keep the same range even at FOV limits.
template<class Position, class Accept>
void sampledSurface(Marker& face, Marker& outline, int nx, int ny,
                    Position position, Accept accept) {
  struct Vertex {
    double u, v;
    geometry_msgs::msg::Point point;
    bool visible;
  };
  auto sample = [&](double u, double v) {
    const Eigen::Vector3d xyz = position(u, v);
    geometry_msgs::msg::Point p;
    p.x = xyz.x(); p.y = xyz.y(); p.z = xyz.z();
    return Vertex{u, v, p, accept(xyz)};
  };
  auto triangle = [&](const Vertex& a, const Vertex& b, const Vertex& c) {
    if (!a.visible && !b.visible && !c.visible) return;
    const Vertex* input[] = {&a, &b, &c};
    geometry_msgs::msg::Point clipped[4];
    size_t count = 0;
    for (int i = 0; i < 3; ++i) {
      const auto& first = *input[i];
      const auto& next = *input[(i+1)%3];
      if (first.visible) clipped[count++] = first.point;
      if (first.visible == next.visible) continue;
      Vertex inside = first.visible ? first : next;
      Vertex outside = first.visible ? next : first;
      for (int j = 0; j < 7; ++j) {
        const auto mid = sample((inside.u+outside.u)/2, (inside.v+outside.v)/2);
        (mid.visible ? inside : outside) = mid;
      }
      clipped[count++] = inside.point;
      outline.points.push_back(inside.point);  // two crossings form one boundary line
    }
    for (size_t i = 2; i < count; ++i) {
      face.points.insert(face.points.end(), {clipped[0], clipped[i-1], clipped[i]});
    }
  };
  std::vector<Vertex> row(nx+1), next(nx+1);
  for (int y = 0; y <= ny; ++y) {
    for (int x = 0; x <= nx; ++x)
      next[x] = sample(double(x)/nx, double(y)/ny);
    if (y != 0) {
      for (int x = 0; x < nx; ++x) {
        triangle(row[x], row[x+1], next[x+1]);
        triangle(row[x], next[x+1], next[x]);
      }
    }
    row.swap(next);
  }
}

template<class Accept>
void sphereGrid(Marker& marker, Marker* fill, const Eigen::Isometry3d& pose, double radius,
                const std::vector<double>& elevations, const std::vector<double>& azimuths,
                Accept accept) {
  auto point = [&](double az, double el) -> Eigen::Vector3d {
    az = angles::from_degrees(az);
    el = angles::from_degrees(el);
    return pose * Eigen::Vector3d(radius * cos(el) * cos(az),
                                  radius * cos(el) * sin(az), radius * sin(el));
  };
  if (fill) {
    for (size_t j = 1; j < elevations.size(); ++j) {
      for (size_t i = 1; i < azimuths.size(); ++i) {
        const double az0 = azimuths[i-1], el0 = elevations[j-1];
        const double da = azimuths[i]-az0, de = elevations[j]-el0;
        sampledSurface(*fill, marker, std::max(2, int(std::ceil(da/10))),
            std::max(2, int(std::ceil(de/10))),
            [&](double u, double v) { return point(az0+da*u, el0+de*v); }, accept);
      }
    }
  }
  // Split at configured limits as well as grid lines, including narrow sectors.
  for (double el : elevations) {
    if (el != 0.0) continue;  // equator plus two great circles as orientation guides
    for (size_t i = 1; i < azimuths.size(); ++i) {
      double lo = azimuths[i-1], span = azimuths[i] - lo;
      sampledLine(marker, std::max(2, int(std::ceil(span / 5.0))),
          [&](double t) { return point(lo + span*t, el); }, accept);
    }
  }
  for (double az : azimuths) {
    if (az == 180.0 || std::fmod(az, 90.0) != 0.0) continue;
    for (size_t i = 1; i < elevations.size(); ++i) {
      double lo = elevations[i-1], span = elevations[i] - lo;
      sampledLine(marker, std::max(2, int(std::ceil(span / 5.0))),
          [&](double t) { return point(az, lo + span*t); }, accept);
    }
  }
}

std::vector<double> gridAngles(int limit, std::initializer_list<double> boundaries) {
  std::set<double> values;
  for (int deg = -limit; deg <= limit; deg += 30) values.insert(deg);
  for (double deg : boundaries) {
    if (std::abs(deg) <= limit) values.insert(deg);
  }
  return {values.begin(), values.end()};
}
}  // namespace

void MultiLayerSpinningLidar::publishFovMarkers(
    const Eigen::Isometry3d& base_in_map,
    const geometry_msgs::msg::TransformStamped& sensor_in_map, bool sparse_observation) {
  std_msgs::msg::Header header;
  header.frame_id = gbl_utils_->getGblFrame();
  header.stamp = clock_->now();
  const Eigen::Isometry3d sensor = tf2::transformToEigen(sensor_in_map);
  const double window = perception_window_size_;
  const double search_radius = 1.2 * window;
  const auto elevations = gridAngles(90, {vertical_FOV_bottom_, vertical_FOV_top_,
      (vertical_FOV_bottom_ + vertical_FOV_top_) / 2});
  const auto azimuths = gridAngles(180, {scan_effective_negative_start_, scan_effective_negative_end_,
      (scan_effective_negative_start_ + scan_effective_negative_end_) / 2,
      scan_effective_positive_start_, scan_effective_positive_end_,
      (scan_effective_positive_start_ + scan_effective_positive_end_) / 2});
  auto in_fov = [&](const Eigen::Vector3d& xyz) {
    const pcl::PointXYZ p(xyz.x(), xyz.y(), xyz.z());
    const Eigen::Vector3d delta = Eigen::Vector3d(p.x, p.y, p.z) - sensor.translation();
    // The existing predicate constructs an axis from direction x map-X. Do not
    // feed its undefined zero-axis case synthetic probes on the wire grid.
    if (delta.squaredNorm() == 0 || delta.tail<2>().squaredNorm() == 0) return false;
    return isinLidarObservation(p, sensor_in_map);
  };

  if (pub_marking_fov_->get_subscription_count()) {
    MarkerArray output;
    // Show the radial marking limit when set, otherwise use the window as an angular guide.
    auto angles_shell = wireMarker(header, "angular_fov_reference", 0.05, 0.85, 1, 0.55);
    auto angle_fill = surfaceMarker(angles_shell, 0.04);
    const double reference_radius = marking_max_range_ > 0 ? marking_max_range_ : window;
    sphereGrid(angles_shell, &angle_fill, sensor, reference_radius, elevations, azimuths, in_fov);
    output.markers.push_back(std::move(angles_shell));
    output.markers.push_back(std::move(angle_fill));
    auto crop = wireMarker(header, "marking_window_in_fov", 0, 1, 0, 1);
    auto centroid_in_fov = [&](const Eigen::Vector3d& xyz) {
      // A missing resolution makes selfMark quantization undefined.
      if (!(resolution_ > 0 && height_resolution_ > 0)) return false;
      // Match the coordinates actually tested by selfMark().
      pcl::PointXYZI p;
      p.x = xyz.x(); p.y = xyz.y(); p.z = xyz.z();
      const pcl::PointXYZ voxel = markingFovPoint(p);
      return in_fov(Eigen::Vector3d(voxel.x, voxel.y, voxel.z));
    };
    auto admissible_center = [&](const Eigen::Vector3d& xyz) {
      return withinMarkingRange(xyz, sensor.translation()) && centroid_in_fov(xyz);
    };
    auto crop_fill = surfaceMarker(crop, 0.15);
    const double height = marking_height_ - marking_minimum_height_;
    for (int sign : {-1, 1}) {
      const double bound = sign*window;
      const double z = sign > 0 ? marking_height_ : marking_minimum_height_;
      sampledSurface(crop_fill, crop, 16, 16, [&](double u, double v) -> Eigen::Vector3d {
        return base_in_map * Eigen::Vector3d((2*u-1)*window, sign*(2*v-1)*window, z);
      }, admissible_center);
      sampledSurface(crop_fill, crop, 16, 4, [&](double u, double v) -> Eigen::Vector3d {
        return base_in_map * Eigen::Vector3d(bound, sign*(2*u-1)*window, marking_minimum_height_+v*height);
      }, admissible_center);
      sampledSurface(crop_fill, crop, 16, 4, [&](double u, double v) -> Eigen::Vector3d {
        return base_in_map * Eigen::Vector3d(-sign*(2*u-1)*window, bound, marking_minimum_height_+v*height);
      }, admissible_center);
    }
    for (double z : {marking_minimum_height_, marking_height_}) {
      for (double fixed : {-window, window}) {
        for (int axis = 0; axis < 2; ++axis) {
          sampledLine(crop, 64, [&](double t) -> Eigen::Vector3d {
            const double along = (2*t - 1)*window;
            return base_in_map * Eigen::Vector3d(axis ? fixed : along, axis ? along : fixed, z);
          }, admissible_center);
        }
      }
    }
    for (double x : {-window, window}) {
      for (double y : {-window, window}) {
        sampledLine(crop, 16, [&](double t) -> Eigen::Vector3d {
          return base_in_map * Eigen::Vector3d(x, y,
              marking_minimum_height_ + t*(marking_height_-marking_minimum_height_));
        }, admissible_center);
      }
    }
    if (marking_max_range_ > 0) {
      const Eigen::Isometry3d map_to_base = base_in_map.inverse();
      sphereGrid(crop, &crop_fill, sensor, marking_max_range_, elevations, azimuths,
          [&](const Eigen::Vector3d& xyz) {
            const Eigen::Vector3d local = map_to_base * xyz;
            return std::abs(local.x()) <= window && std::abs(local.y()) <= window &&
                   local.z() >= marking_minimum_height_ && local.z() <= marking_height_ &&
                   centroid_in_fov(xyz);
          });
    }
    output.markers.push_back(std::move(crop));
    output.markers.push_back(std::move(crop_fill));
    pub_marking_fov_->publish(output);
  }

  if (pub_clearing_fov_->get_subscription_count()) {
    MarkerArray output;
    auto candidates = wireMarker(header, "old_center_search", 0.7, 0.7, 0.7, 0.35);
    sphereGrid(candidates, nullptr, base_in_map, search_radius, elevations, azimuths,
               [](const Eigen::Vector3d&) { return true; });
    output.markers.push_back(std::move(candidates));
    auto range = wireMarker(header, "clearing_in_fov", 1, 0.57, 0.08, 1);
    auto range_fill = surfaceMarker(range, 0.15);
    // The ordinary branch is the intersection of both balls and the FOV.
    // With <=5 filtered points selfClear skips the sensor range/ray check.
    if (!sparse_observation) {
      sphereGrid(range, &range_fill, sensor, window, elevations, azimuths, [&](const Eigen::Vector3d& p) {
        return (p - base_in_map.translation()).norm() <= search_radius && in_fov(p);
      });
    }
    sphereGrid(range, &range_fill, base_in_map, search_radius, elevations, azimuths, [&](const Eigen::Vector3d& p) {
      return (sparse_observation || (p - sensor.translation()).norm() <= window) && in_fov(p);
    });
    output.markers.push_back(std::move(range));
    output.markers.push_back(std::move(range_fill));
    pub_clearing_fov_->publish(output);
  }
}

void MultiLayerSpinningLidar::pubUpdateLoop()
{

  if(shared_data_->dgraph_update_request_[name_]){
    return;
  }
  
  if(pub_gbl_marking_for_visualization_){
    pcl::PointCloud<pcl::PointXYZI>::Ptr pcl_msg (new pcl::PointCloud<pcl::PointXYZI>);
    {
      std::unique_lock<std::recursive_mutex> dgraph_lock(dgraph_mutex_);
      for(const auto& [key, value] : pct_marking_->marking_map_){
        *pcl_msg += (*value.pc_);  
      }
    }
    sensor_msgs::msg::PointCloud2 ros_pc2_msg;
    pcl_msg->header.frame_id = gbl_utils_->getGblFrame();
    pcl::toROSMsg(*pcl_msg, ros_pc2_msg);
    pub_gbl_marking_->publish(ros_pc2_msg);
  }
  
  if(!shared_data_->mapping_mode_){
    //we have no choice but to ignore accessing shared_data_->pcl_ground_, otherwise we have to mutex lock here, reducing perception efficiency
    pcl::PointCloud<pcl::PointXYZI>::Ptr pcl_msg2 (new pcl::PointCloud<pcl::PointXYZI>);
    {
      std::unique_lock<std::recursive_mutex> dgraph_lock(dgraph_mutex_);
      for(size_t index=0;index<shared_data_->static_ground_size_;index++){
        pcl::PointXYZI ipt;
        ipt.x = shared_data_->pcl_ground_->points[index].x;
        ipt.y = shared_data_->pcl_ground_->points[index].y;
        ipt.z = shared_data_->pcl_ground_->points[index].z;   
        ipt.intensity = pct_marking_->get_dGraphValue(index);
        pcl_msg2->push_back(ipt);
      }
    }
    sensor_msgs::msg::PointCloud2 ros_pc2_msg2;
    pcl_msg2->header.frame_id = gbl_utils_->getGblFrame();
    pcl::toROSMsg(*pcl_msg2, ros_pc2_msg2);
    pub_dGraph_->publish(ros_pc2_msg2);
  }

  
}

void MultiLayerSpinningLidar::addCastingMarker(const pcl::PointXYZ& pt, size_t id, visualization_msgs::msg::MarkerArray& markerArray){

    //@ Creater marker
    visualization_msgs::msg::Marker markerEdge;
    markerEdge.header.frame_id = gbl_utils_->getGblFrame();;
    markerEdge.header.stamp = clock_->now();
    markerEdge.action = visualization_msgs::msg::Marker::ADD;
    //markerEdge.lifetime = ros::Duration(2.0);
    markerEdge.type = visualization_msgs::msg::Marker::LINE_LIST;
    markerEdge.pose.orientation.w = 1.0;
    markerEdge.ns = "edges";
    markerEdge.scale.x = 0.03;
    markerEdge.color.r = 0.9; markerEdge.color.g = 1; markerEdge.color.b = 0;
    markerEdge.color.a = 0.2;
    //@ mark
    geometry_msgs::msg::Point p;
    p.x = pt.x;
    p.y = pt.y;
    p.z = pt.z;   
    markerEdge.points.push_back(p);
    p.x = trans_gbl2s_af3_.translation().x();
    p.y = trans_gbl2s_af3_.translation().y();
    p.z = trans_gbl2s_af3_.translation().z();  
    markerEdge.points.push_back(p);
    markerEdge.id = id+1;
    markerArray.markers.push_back(markerEdge);
}


void MultiLayerSpinningLidar::resetdGraph(){
  std::unique_lock<std::recursive_mutex> dgraph_lock(dgraph_mutex_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "%s starts to reset dynamic graph.", name_.c_str());
  dGraph_.clear();
  dGraph_.initial(shared_data_->static_ground_size_, gbl_utils_->getMaxObstacleDistance());
  pct_marking_ = std::make_shared<KDTreeMarking>(name_, &dGraph_, 
        gbl_utils_->getInscribedRadius(), gbl_utils_->getInflationRadius(), shared_data_, resolution_, height_resolution_);
  RCLCPP_INFO(node_->get_logger().get_child(name_), "%s done dynamic graph regeneration.", name_.c_str());
}

double MultiLayerSpinningLidar::get_dGraphValue(const unsigned int index){
  std::unique_lock<std::recursive_mutex> dgraph_lock(dgraph_mutex_);
  return pct_marking_->get_dGraphValue(index);
}

bool MultiLayerSpinningLidar::isCurrent(){
  
  auto time_diff = (clock_->now() - last_observation_time_).seconds();
  if(time_diff > expected_sensor_time_)
    current_ = false;
  else
    current_ = true;

  return current_;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr MultiLayerSpinningLidar::getObservation(){
  std::unique_lock<std::recursive_mutex> lock(shared_data_->ground_kdtree_cb_mutex_);
  geometry_msgs::msg::TransformStamped trans_gbl2b_local;
  convertPclMsgToGbl(&trans_gbl2b_local);
  pcl::copyPointCloud(*pcl_msg_gbl_, *sensor_current_observation_);
  return sensor_current_observation_;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr MultiLayerSpinningLidar::getLethal(){
  return current_lethal_;
}

}//end of name space