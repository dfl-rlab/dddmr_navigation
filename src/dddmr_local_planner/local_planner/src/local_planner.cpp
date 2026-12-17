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
#include <local_planner/local_planner.h>

namespace local_planner {

Local_Planner::Local_Planner(const std::string& name, const rclcpp::NodeOptions& options)
: Node(name, options)
{
  name_ = name;
  clock_ = this->get_clock();
  got_odom_ = false;
  last_valid_prune_plan_ = clock_->now();
}

void Local_Planner::initial(
      const std::shared_ptr<perception_3d::Perception3D_ROS>& perception_3d,
      const std::shared_ptr<mpc_critics::MPC_Critics_ROS>& mpc_critics,
      const std::shared_ptr<trajectory_generators::Trajectory_Generators_ROS>& trajectory_generators){

  declare_parameter("odom_topic", rclcpp::ParameterValue("odom"));
  this->get_parameter("odom_topic", odom_topic_);
  RCLCPP_INFO(this->get_logger(), "odom_topic: %s", odom_topic_.c_str());

  declare_parameter("odom_topic_qos", rclcpp::ParameterValue("best_effort"));
  this->get_parameter("odom_topic_qos", odom_topic_qos_);
  RCLCPP_INFO(this->get_logger(), "odom_topic_qos: %s", odom_topic_qos_.c_str());
  
  //@ subscibe steering angle/velocity from ackermann vehicle
  declare_parameter("steering_state_topic", rclcpp::ParameterValue("steering_state_topic"));
  this->get_parameter("steering_state_topic", steering_state_topic_);
  RCLCPP_INFO(this->get_logger(), "steering_state_topic: %s", steering_state_topic_.c_str());

  declare_parameter("forward_prune", rclcpp::ParameterValue(1.0));
  this->get_parameter("forward_prune", forward_prune_);
  RCLCPP_INFO(this->get_logger(), "forward_prune: %.2f", forward_prune_);

  declare_parameter("backward_prune", rclcpp::ParameterValue(0.5));
  this->get_parameter("backward_prune", backward_prune_);
  RCLCPP_INFO(this->get_logger(), "backward_prune: %.2f", backward_prune_);

  declare_parameter("heading_tracking_distance", rclcpp::ParameterValue(0.5));
  this->get_parameter("heading_tracking_distance", heading_tracking_distance_);
  RCLCPP_INFO(this->get_logger(), "heading_tracking_distance: %.2f", heading_tracking_distance_);

  declare_parameter("heading_align_angle", rclcpp::ParameterValue(0.5));
  this->get_parameter("heading_align_angle", heading_align_angle_);
  RCLCPP_INFO(this->get_logger(), "heading_align_angle: %.2f", heading_align_angle_);

  declare_parameter("prune_plane_timeout", rclcpp::ParameterValue(3.0));
  this->get_parameter("prune_plane_timeout", prune_plane_timeout_);
  RCLCPP_INFO(this->get_logger(), "prune_plane_timeout: %.2f", prune_plane_timeout_);

  declare_parameter("xy_goal_tolerance", rclcpp::ParameterValue(0.3));
  this->get_parameter("xy_goal_tolerance", xy_goal_tolerance_);
  RCLCPP_INFO(this->get_logger(), "xy_goal_tolerance: %.2f", xy_goal_tolerance_);

  declare_parameter("yaw_goal_tolerance", rclcpp::ParameterValue(0.3));
  this->get_parameter("yaw_goal_tolerance", yaw_goal_tolerance_);
  RCLCPP_INFO(this->get_logger(), "yaw_goal_tolerance: %.2f", yaw_goal_tolerance_);

  declare_parameter("controller_frequency", rclcpp::ParameterValue(10.0));
  this->get_parameter("controller_frequency", controller_frequency_);
  RCLCPP_INFO(this->get_logger(), "controller_frequency: %.2f", controller_frequency_);

  declare_parameter("arbiter.type", rclcpp::ParameterValue("rejection_threshold"));
  this->get_parameter("arbiter.type", arbiter_type_);
  RCLCPP_INFO(this->get_logger(), "arbiter.type: %s", arbiter_type_.c_str());

  declare_parameter("arbiter.rejection_threshold", rclcpp::ParameterValue(0.5));
  this->get_parameter("arbiter.rejection_threshold", arbiter_rejection_threshold_);
  RCLCPP_INFO(this->get_logger(), "arbiter.rejection_threshold: %.2f", arbiter_rejection_threshold_);

  declare_parameter("arbiter.allow_fallback_to_lowest_rejection", rclcpp::ParameterValue(true));
  this->get_parameter("arbiter.allow_fallback_to_lowest_rejection", arbiter_allow_fallback_);
  RCLCPP_INFO(this->get_logger(), "arbiter.allow_fallback_to_lowest_rejection: %d", arbiter_allow_fallback_);

  declare_parameter("arbiter.short_pair_name", rclcpp::ParameterValue(three_mode_arbiter_config_.short_pair_name));
  this->get_parameter("arbiter.short_pair_name", three_mode_arbiter_config_.short_pair_name);
  declare_parameter("arbiter.long_pair_name", rclcpp::ParameterValue(three_mode_arbiter_config_.long_pair_name));
  this->get_parameter("arbiter.long_pair_name", three_mode_arbiter_config_.long_pair_name);
  declare_parameter("arbiter.backward_pair_name", rclcpp::ParameterValue(three_mode_arbiter_config_.backward_pair_name));
  this->get_parameter("arbiter.backward_pair_name", three_mode_arbiter_config_.backward_pair_name);

  declare_parameter("arbiter.short_rejection_threshold", rclcpp::ParameterValue(three_mode_arbiter_config_.short_rejection_threshold));
  this->get_parameter("arbiter.short_rejection_threshold", three_mode_arbiter_config_.short_rejection_threshold);
  declare_parameter("arbiter.long_rejection_threshold", rclcpp::ParameterValue(three_mode_arbiter_config_.long_rejection_threshold));
  this->get_parameter("arbiter.long_rejection_threshold", three_mode_arbiter_config_.long_rejection_threshold);
  declare_parameter("arbiter.backward_rejection_threshold", rclcpp::ParameterValue(three_mode_arbiter_config_.backward_rejection_threshold));
  this->get_parameter("arbiter.backward_rejection_threshold", three_mode_arbiter_config_.backward_rejection_threshold);

  if (!trajectory_arbiter_) {
    if (arbiter_type_ == "three_mode_rejection") {
      RCLCPP_INFO(
        this->get_logger(),
        "arbiter three_mode_rejection: short=%s(thr=%.2f), long=%s(thr=%.2f), backward=%s(thr=%.2f)",
        three_mode_arbiter_config_.short_pair_name.c_str(),
        three_mode_arbiter_config_.short_rejection_threshold,
        three_mode_arbiter_config_.long_pair_name.c_str(),
        three_mode_arbiter_config_.long_rejection_threshold,
        three_mode_arbiter_config_.backward_pair_name.c_str(),
        three_mode_arbiter_config_.backward_rejection_threshold);
      trajectory_arbiter_ = std::make_shared<ThreeModeRejectionArbiter>(three_mode_arbiter_config_);
    } else {
      if (arbiter_type_ != "rejection_threshold") {
        RCLCPP_WARN(
          this->get_logger().get_child(name_),
          "Unknown arbiter.type '%s'; falling back to 'rejection_threshold'.",
          arbiter_type_.c_str());
      }
      trajectory_arbiter_ = std::make_shared<RejectionThresholdArbiter>(
        arbiter_rejection_threshold_, arbiter_allow_fallback_);
    }
  }


  //@Initialize transform listener and broadcaster
  tf_listener_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  tf2Buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    this->get_node_base_interface(),
    this->get_node_timers_interface(),
    tf_listener_group_);
  tf2Buffer_->setCreateTimerInterface(timer_interface);
  tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf2Buffer_);

  perception_3d_ros_ = perception_3d;
  mpc_critics_ros_ = mpc_critics;
  trajectory_generators_ros_ = trajectory_generators;

  robot_frame_ = perception_3d_ros_->getGlobalUtils()->getRobotFrame();
  global_frame_ = perception_3d_ros_->getGlobalUtils()->getGblFrame();
  parseCuboid(); //after robot_frame is got
  
  pub_robot_cuboid_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("robot_cuboid", 1);  
  pub_aggregate_observation_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("aggregated_pc", 1);  
  pub_prune_plan_ = this->create_publisher<nav_msgs::msg::Path>("prune_plan", 1);
  pub_accepted_trajectory_pose_array_ = this->create_publisher<geometry_msgs::msg::PoseArray>("accepted_trajectory", 1);
  pub_best_trajectory_pose_ = this->create_publisher<geometry_msgs::msg::PoseArray>("best_trajectory", 2);
  pub_trajectory_pose_array_ = this->create_publisher<geometry_msgs::msg::PoseArray>("trajectory", 2);
  //pub_pc_normal_ = pnh_.advertise<visualization_msgs::MarkerArray>("normal_marker", 2, true);
  //pub_trajectory_cuboids_ = pnh_.advertise<sensor_msgs::PointCloud2>("trajectory_cuboids", 2, true);

  cbs_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = cbs_group_;
  
  if(odom_topic_qos_=="reliable" || odom_topic_qos_=="Reliable"){
    odom_ros_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).durability_volatile().reliable(),
      std::bind(&Local_Planner::cbOdom, this, std::placeholders::_1), sub_options);
  }
  else{
    odom_ros_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).durability_volatile().best_effort(),
      std::bind(&Local_Planner::cbOdom, this, std::placeholders::_1), sub_options);
  }
  
  steering_state_ros_sub_ = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
      steering_state_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).durability_volatile().best_effort(),
      std::bind(&Local_Planner::cbSteeringState, this, std::placeholders::_1), sub_options);

  //@Initial pcl ptr
  pcl_global_plan_.reset(new pcl::PointCloud<pcl::PointXYZ>);
  kdtree_global_plan_.reset(new pcl::KdTreeFLANN<pcl::PointXYZ>());

  //@ Validate that each declared trajectory generator has a paired critic set
  for (const auto& gen_name : trajectory_generators_ros_->getPluginNames()) {
    if (!mpc_critics_ros_->hasCritics(gen_name)) {
      RCLCPP_WARN(
        this->get_logger().get_child(name_),
        "Trajectory generator '%s' has no paired critics configured in mpc_critics.",
        gen_name.c_str());
    }
  }
}

Local_Planner::~Local_Planner(){

  perception_3d_ros_.reset();
  mpc_critics_ros_.reset();
  trajectory_generators_ros_.reset();
  trajectories_.reset();
  tf2Buffer_.reset();

}

std::string Local_Planner::getControlFrame(){
  return perception_3d_ros_->getGlobalUtils()->getRobotFrame();
};

void Local_Planner::parseCuboid(){
  marker_edge_.header.frame_id = perception_3d_ros_->getGlobalUtils()->getRobotFrame();;
  marker_edge_.header.stamp = clock_->now();
  marker_edge_.action = visualization_msgs::msg::Marker::ADD;
  marker_edge_.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker_edge_.pose.orientation.w = 1.0;
  marker_edge_.ns = "edges";
  marker_edge_.id = 3; marker_edge_.scale.x = 0.03;
  marker_edge_.color.r = 0.9; marker_edge_.color.g = 1; marker_edge_.color.b = 0; marker_edge_.color.a = 0.8;
  //@ parse cuboid, currently the cuboid in local planner is just for visualization
  RCLCPP_INFO(this->get_logger().get_child(name_), "Start to parse cuboid.");
  std::vector<std::string> cuboid_vertex_queue = {"cuboid.flb", "cuboid.frb", "cuboid.flt", "cuboid.frt", "cuboid.blb", "cuboid.brb", "cuboid.blt", "cuboid.brt"};
  std::map<std::string, std::vector<double>> cuboid_vertex_parameter_map;

  for(auto it=cuboid_vertex_queue.begin(); it!=cuboid_vertex_queue.end();it++){
    std::vector<double> p;
    geometry_msgs::msg::Point pt;
    this->declare_parameter(*it, rclcpp::PARAMETER_DOUBLE_ARRAY);
    rclcpp::Parameter cuboid_param= this->get_parameter(*it);
    p = cuboid_param.as_double_array();
    pt.x = p[0];pt.y = p[1];pt.z = p[2];
    marker_edge_.points.push_back(pt);
    cuboid_vertex_parameter_map[*it] = p;
  }
  RCLCPP_INFO(this->get_logger().get_child(name_), "Cuboid vertex are loaded, start to connect edges.");
  std::vector<std::string> cuboid_vertex_connect = {"cuboid.flb", "cuboid.blb", "cuboid.flt", "cuboid.blt", "cuboid.frb", "cuboid.brb", "cuboid.frt", "cuboid.brt",
                                                      "cuboid.flt", "cuboid.flb", "cuboid.frt", "cuboid.frb", "cuboid.blt", "cuboid.blb", "cuboid.brt", "cuboid.brb"};
  for(auto it=cuboid_vertex_connect.begin(); it!=cuboid_vertex_connect.end();it++){
    auto p = cuboid_vertex_parameter_map[*it];
    geometry_msgs::msg::Point pt;
    pt.x = p[0];pt.y = p[1];pt.z = p[2];
    marker_edge_.points.push_back(pt);
  }
}

void Local_Planner::syncRobotState(nav_msgs::msg::Odometry& odom, ackermann_msgs::msg::AckermannDriveStamped& ackermann_drive_state){
  std::lock_guard<std::mutex> lock(robot_state_mutex_);
  odom = robot_state_;
  ackermann_drive_state = ackermann_drive_state_;
}

void Local_Planner::cbOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    robot_state_ = *msg;
    got_odom_ = true;
  }
  updateGlobalPose();
}

void Local_Planner::cbSteeringState(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg){
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    ackermann_drive_state_ = *msg;
  }
  updateGlobalPose();
}

double Local_Planner::getShortestAngleFromPose2RobotHeading(tf2::Transform m_pose){

  geometry_msgs::msg::TransformStamped trans_gbl2b_copy;
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    trans_gbl2b_copy = trans_gbl2b_;
  }
  //@Transform trans_gbl2b_ to tf2; Get baselink to global, so that we later can get base_link2gbl * gbl2lastpose
  tf2::Stamped<tf2::Transform> tf2_trans_gbl2b;
  tf2::fromMsg(trans_gbl2b_copy, tf2_trans_gbl2b);
  auto tf2_trans_gbl2b_inverse = tf2_trans_gbl2b.inverse();
  //@Get baselink to last pose
  tf2::Transform tf2_baselink2prunelastpose;
  tf2_baselink2prunelastpose.mult(tf2_trans_gbl2b_inverse, m_pose);
  //@Get RPY
  tf2::Matrix3x3 m(tf2_baselink2prunelastpose.getRotation());
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);
  //@Although the test shows that yaw is already the shortest, we will use shortest_angular_distance anyway.
  yaw = angles::shortest_angular_distance(0.0, yaw);
  
  return yaw;

}

bool Local_Planner::isInitialHeadingAligned(double m_tolerance){

  prunePlan(heading_tracking_distance_, 0.0);
  if(prune_plan_.poses.size()<3){
    RCLCPP_WARN_THROTTLE(this->get_logger().get_child(name_), *clock_, 5000, "Prune plan is too short when checking initial heading.");
    return false;
  }
  
  //@ Get first/last pose from prune plan
  geometry_msgs::msg::PoseStamped first_pose = prune_plan_.poses.front();
  geometry_msgs::msg::PoseStamped last_pose = prune_plan_.poses.back();

  //@ Generate a pose pointing from first pose to last pose
  double vx,vy,vz;
  vx = last_pose.pose.position.x - first_pose.pose.position.x;
  vy = last_pose.pose.position.y - first_pose.pose.position.y;
  vz = last_pose.pose.position.z - first_pose.pose.position.z;
  tf2::Quaternion q;
  if(vz!=0){
    double unit = sqrt(vx*vx + vy*vy + vz*vz);
    
    tf2::Vector3 axis_vector(vx/unit, vy/unit, vz/unit);

    tf2::Vector3 up_vector(1.0, 0.0, 0.0);
    tf2::Vector3 right_vector = axis_vector.cross(up_vector);
    right_vector.normalized();
    tf2::Quaternion q_pre(right_vector, -1.0*acos(axis_vector.dot(up_vector)));
    q_pre.normalize();
    q = q_pre;
  }
  else{
    //@ handle with 2D
    double yaw = atan2(vy, vx);
    tf2::Quaternion q_pre;
    q_pre.setRPY(0.0, 0.0, yaw);
    q = q_pre;
  }

  tf2::Transform tf2_prune_pointing_pose;
  //@Transform last pose to tf2 type
  //tf2::Quaternion(q.getX(), q.getY(), q.getZ(), q.getW())
  tf2_prune_pointing_pose.setRotation(q);
  tf2_prune_pointing_pose.setOrigin(tf2::Vector3(first_pose.pose.position.x, first_pose.pose.position.y, first_pose.pose.position.z));

  //@Update the value to critics that allow the robot to turn by shortest angle
  double yaw = getShortestAngleFromPose2RobotHeading(tf2_prune_pointing_pose);
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    heading_deviation_ = yaw;
  }
  mpc_critics_ros_->getSharedDataPtr()->heading_deviation_ = yaw;
  
  RCLCPP_DEBUG(this->get_logger().get_child(name_), "Heading difference from the prune plan starting at %.2f is %.2f", heading_tracking_distance_, yaw);

  if(fabs(yaw) < heading_align_angle_ * m_tolerance)
    return true;
  else
    return false;
}

bool Local_Planner::isGoalHeadingAligned(){

  if(global_plan_.empty()){
    return false;
  }

  geometry_msgs::msg::PoseStamped final_pose;
  final_pose = global_plan_.back();

  geometry_msgs::msg::TransformStamped final_pose_ts;
  final_pose_ts.header = final_pose.header;
  final_pose_ts.transform.translation.x = final_pose.pose.position.x;
  final_pose_ts.transform.translation.y = final_pose.pose.position.y;
  final_pose_ts.transform.translation.z = final_pose.pose.position.z;
  final_pose_ts.transform.rotation.x = final_pose.pose.orientation.x;
  final_pose_ts.transform.rotation.y = final_pose.pose.orientation.y;
  final_pose_ts.transform.rotation.z = final_pose.pose.orientation.z;
  final_pose_ts.transform.rotation.w = final_pose.pose.orientation.w;
  tf2::Stamped<tf2::Transform> tf2_trans_gbl2goal;
  tf2::fromMsg(final_pose_ts, tf2_trans_gbl2goal);  

  //@Update the value to critics that allow the robot to turn by shortest angle
  double yaw = getShortestAngleFromPose2RobotHeading(tf2_trans_gbl2goal);
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    heading_deviation_ = yaw;
  }
  mpc_critics_ros_->getSharedDataPtr()->heading_deviation_ = yaw;
  
  RCLCPP_DEBUG(this->get_logger().get_child(name_), "Heading difference to goal is %.2f", yaw);

  if(fabs(yaw) < yaw_goal_tolerance_)
    return true;
  else
    return false;
}

bool Local_Planner::isGoalReached(){
  if(global_plan_.empty()){
    return false;
  }
  geometry_msgs::msg::TransformStamped trans_gbl2b_copy;
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    trans_gbl2b_copy = trans_gbl2b_;
  }
  geometry_msgs::msg::PoseStamped final_pose;
  final_pose = global_plan_.back();
  double dx = trans_gbl2b_copy.transform.translation.x - final_pose.pose.position.x;
  double dy = trans_gbl2b_copy.transform.translation.y - final_pose.pose.position.y;
  double dz = trans_gbl2b_copy.transform.translation.z - final_pose.pose.position.z;
  double distance = sqrt(dx*dx + dy*dy + dz*dz);
  if(xy_goal_tolerance_>distance)
    return true;
  else
    return false;
}

void Local_Planner::setPlan(const std::vector<geometry_msgs::msg::PoseStamped>& orig_global_plan) {

  if(orig_global_plan.size()<3){
    RCLCPP_ERROR(this->get_logger().get_child(name_), "Size of global plan is smaller than 3.");
    return;
  }

  global_plan_.clear();
  global_plan_ = orig_global_plan;

  pcl_global_plan_.reset(new pcl::PointCloud<pcl::PointXYZ>);
  for(auto gbl_it = global_plan_.begin(); gbl_it!=global_plan_.end();gbl_it++){
    pcl::PointXYZ pt;
    pt.x = (*gbl_it).pose.position.x;
    pt.y = (*gbl_it).pose.position.y;
    pt.z = (*gbl_it).pose.position.z;
    pcl_global_plan_->push_back(pt);
  }

  kdtree_global_plan_.reset(new pcl::KdTreeFLANN<pcl::PointXYZ>());
  kdtree_global_plan_->setInputCloud (pcl_global_plan_);
  RCLCPP_INFO_THROTTLE(this->get_logger().get_child(name_), *clock_, 10000, "Recieve new global plan.");
  //RCLCPP_INFO(this->get_logger().get_child(name_), "Recieve new global plan: %.2f, %.2f", 
  //    global_plan_.back().pose.position.x, global_plan_.back().pose.position.y);
}

double Local_Planner::getDistanceBTWPoseStamp(const geometry_msgs::msg::PoseStamped& a, const geometry_msgs::msg::PoseStamped& b){

  double dx = a.pose.position.x-b.pose.position.x;
  double dy = a.pose.position.y-b.pose.position.y;
  double dz = a.pose.position.z-b.pose.position.z;
  return sqrt(dx*dx + dy*dy + dz*dz);
}

void Local_Planner::updateGlobalPose(){
  geometry_msgs::msg::TransformStamped latest_pose;
  bool updated = false;
  try
  {
    latest_pose = tf2Buffer_->lookupTransform(
        global_frame_, robot_frame_, tf2::TimePointZero);
    updated = true;
  }
  catch (tf2::TransformException& e)
  {
    RCLCPP_DEBUG(this->get_logger().get_child(name_), "%s: %s", name_.c_str(),e.what());
  }
  builtin_interfaces::msg::Time stamp;
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    if (updated) {
      trans_gbl2b_ = latest_pose;
    }
    stamp = trans_gbl2b_.header.stamp;
  }
  robot_cuboid_.markers.clear();
  marker_edge_.header.stamp = stamp;
  robot_cuboid_.markers.push_back(marker_edge_);
  pub_robot_cuboid_->publish(robot_cuboid_);
}

geometry_msgs::msg::TransformStamped Local_Planner::getGlobalPose(){
  std::lock_guard<std::mutex> lock(robot_state_mutex_);
  return trans_gbl2b_;
}

void Local_Planner::prunePlan(double forward_distance, double backward_distance){

  if(pcl_global_plan_->points.size()<3)
    return;

  prune_plan_.poses.clear();
  pcl_prune_plan_.clear();

  geometry_msgs::msg::TransformStamped trans_gbl2b_copy;
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    trans_gbl2b_copy = trans_gbl2b_;
  }

  std::vector<int> pointIdxNKNSearch(1);
  std::vector<float> pointNKNSquaredDistance(1);
  pcl::PointXYZ robot_pose;
  robot_pose.x = trans_gbl2b_copy.transform.translation.x;
  robot_pose.y = trans_gbl2b_copy.transform.translation.y;
  robot_pose.z = trans_gbl2b_copy.transform.translation.z;

  if ( kdtree_global_plan_->nearestKSearch (robot_pose, 1, pointIdxNKNSearch, pointNKNSquaredDistance) <= 0 ){
    RCLCPP_DEBUG(this->get_logger().get_child(name_), "Ready to fix some exception here.");
    return;
  }


  if(sqrt(pointNKNSquaredDistance[0])>1.0){
    RCLCPP_DEBUG(this->get_logger().get_child(name_), "Deviate from plan, fix some exception here.");
    //@ consider to clear prune_plan in model_shared_data?
    return;
  }

  //@ backward check
  geometry_msgs::msg::PoseStamped last_pose = global_plan_[pointIdxNKNSearch[0]];
  for(int i=pointIdxNKNSearch[0]; i>=0; i--){
    prune_plan_.poses.push_back(global_plan_[i]);
    pcl::PointXYZI pt;
    pt.x = global_plan_[i].pose.position.x; pt.y = global_plan_[i].pose.position.y; pt.z = global_plan_[i].pose.position.z;
    pt.intensity = -1; //@ we tag backward plan as negative for path_blocked_strategy(plugin) to distinguish the backward pose
    pcl_prune_plan_.push_back(pt);
    if(i<pointIdxNKNSearch[0]){
      backward_distance -= getDistanceBTWPoseStamp(last_pose, global_plan_[i]);
    }
    last_pose = global_plan_[i];
    if(backward_distance<0)
      break;
  }
  
  std::reverse(prune_plan_.poses.begin(),prune_plan_.poses.end()); 

  //@ forward check
  for(int i=pointIdxNKNSearch[0];i<global_plan_.size();i++){
    prune_plan_.poses.push_back(global_plan_[i]);
    pcl::PointXYZI pt;
    pt.x = global_plan_[i].pose.position.x; pt.y = global_plan_[i].pose.position.y; pt.z = global_plan_[i].pose.position.z;
    if(i == 0){
      pt.intensity = 0;
    }
    else{
      pt.intensity = 1;
    }
    pcl_prune_plan_.push_back(pt);

    if(i>pointIdxNKNSearch[0]){
      forward_distance -= getDistanceBTWPoseStamp(last_pose, global_plan_[i]);
    }
    last_pose = global_plan_[i];
    if(forward_distance<0)
      break;
  }
  
  prune_plan_.header.frame_id = perception_3d_ros_->getGlobalUtils()->getGblFrame();
  prune_plan_.header.stamp = clock_->now();
  pub_prune_plan_->publish(prune_plan_);
  last_valid_prune_plan_ = clock_->now();
  //RCLCPP_DEBUG(this->get_logger().get_child(name_), "%lu",prune_plan_.poses.size());
}

void Local_Planner::getBestTrajectory(std::string traj_gen_name, base_trajectory::Trajectory& best_traj){

  geometry_msgs::msg::PoseArray accepted_pose_arr;
  pcl::PointCloud<pcl::PointXYZ> cuboids_pcl;
  
  rejected_trajectories_.clear();
  accepted_trajectories_.clear();

  #ifdef HAVE_SYS_TIME_H
  struct timeval start, end;
  double start_t, end_t, diff_t;
  gettimeofday(&start, NULL);
  #endif
  
  //@ TODO make this omp version
  for(auto traj_it=trajectories_->begin();traj_it!=trajectories_->end();traj_it++){

    mpc_critics_ros_->scoreTrajectory(traj_gen_name, (*traj_it));
    
    if((*traj_it).cost_>=0){
      trajectory2posearray_cuboids((*traj_it), accepted_pose_arr, cuboids_pcl);
      accepted_trajectories_.push_back(*traj_it);
    }

    rejected_trajectories_[(*traj_it).rejected_by_].push_back(*traj_it);
    
  }

  #ifdef HAVE_SYS_TIME_H
  gettimeofday(&end, NULL);
  start_t = start.tv_sec + double(start.tv_usec) / 1e6;
  end_t = end.tv_sec + double(end.tv_usec) / 1e6;
  diff_t = end_t - start_t;
  RCLCPP_WARN(this->get_logger(), "Scoring time: %.9f", diff_t);
  #endif

  //for(auto report_it=rejected_trajectories_.begin(); report_it!=rejected_trajectories_.end(); report_it++){
  //  RCLCPP_INFO(this->get_logger().get_child(name_), "Report: %s with rate: %.2f", (*report_it).first.c_str(), (float)(*report_it).second.size()/(float)trajectories_->size());
  //}

  trajectory_generators_ros_->expertScoring(traj_gen_name, accepted_trajectories_, rejected_trajectories_, best_traj);

  accepted_pose_arr.header.frame_id = perception_3d_ros_->getGlobalUtils()->getGblFrame();
  accepted_pose_arr.header.stamp = clock_->now();
  pub_accepted_trajectory_pose_array_->publish(accepted_pose_arr);

  geometry_msgs::msg::PoseArray best_pose_arr;
  trajectory2posearray_cuboids(best_traj, best_pose_arr, cuboids_pcl);
  best_pose_arr.header.frame_id = perception_3d_ros_->getGlobalUtils()->getGblFrame();
  best_pose_arr.header.stamp = clock_->now();
  pub_best_trajectory_pose_->publish(best_pose_arr);

}

void Local_Planner::finalizeContextDerivedData(PlanningContext& ctx){
  if (!ctx.pcl_perception) {
    ctx.pcl_perception.reset(new pcl::PointCloud<pcl::PointXYZI>());
  }
  if (!ctx.pcl_perception_kdtree) {
    ctx.pcl_perception_kdtree.reset(new pcl::KdTreeFLANN<pcl::PointXYZI>());
    if (ctx.pcl_perception->points.size() >= 5) {
      ctx.pcl_perception_kdtree->setInputCloud(ctx.pcl_perception);
    }
  }
  if (!ctx.pcl_prune_plan) {
    ctx.pcl_prune_plan.reset(new pcl::PointCloud<pcl::PointXYZI>());
    ctx.pcl_prune_plan->reserve(ctx.prune_plan.poses.size());
    for (const auto& pose_stamped : ctx.prune_plan.poses) {
      pcl::PointXYZI ipt;
      ipt.x = pose_stamped.pose.position.x;
      ipt.y = pose_stamped.pose.position.y;
      ipt.z = pose_stamped.pose.position.z;
      ipt.intensity = 0.0f;
      ctx.pcl_prune_plan->push_back(ipt);
    }
  }
}

dddmr_sys_core::PlannerState Local_Planner::prepareContext(PlanningContext& ctx){

  bool has_odom = false;
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    has_odom = got_odom_;
  }
  if (!has_odom) {
    RCLCPP_ERROR(this->get_logger().get_child(name_), "Odom is not received.");
    return dddmr_sys_core::TF_FAIL;
  }

  if (!perception_3d_ros_->getStackedPerception()->isSensorOK()) {
    RCLCPP_ERROR(this->get_logger().get_child(name_), "Perception 3D is not ok.");
    return dddmr_sys_core::PERCEPTION_MALFUNCTION;
  }

  ctx = PlanningContext{};
  ctx.stamp = clock_->now();

  {
    std::unique_lock<perception_3d::StackedPerception::mutex_t> pct_lock(
      *(perception_3d_ros_->getStackedPerception()->getMutex()));

    //@ update current observation for scoring
    //@ we need to visualize this for debug/justification
    perception_3d_ros_->getStackedPerception()->aggregateObservations();

    //@ forward_prune_/backward_prune_: should adapt to vehicle speed.
    //@ prune plan is used by trajectory_generators/perception
    //@ prune plan has to come after mutex lock, because global_plan_ros_sub_ resets global plan kd tree
    prunePlan(forward_prune_, backward_prune_);

    auto agg_obs = perception_3d_ros_->getSharedDataPtr()->aggregate_observation_;
    if (agg_obs) {
      sensor_msgs::msg::PointCloud2 ros2_aggregate_observation;
      pcl::toROSMsg(*agg_obs, ros2_aggregate_observation);
      pub_aggregate_observation_->publish(ros2_aggregate_observation);
      //@ Copy observation so pct_lock can be released before KD-tree construction & pair evaluation
      ctx.pcl_perception.reset(new pcl::PointCloud<pcl::PointXYZI>(*agg_obs));
    } else {
      ctx.pcl_perception.reset(new pcl::PointCloud<pcl::PointXYZI>());
    }

    perception_3d_ros_->getSharedDataPtr()->pcl_prune_plan_ = pcl_prune_plan_;

    if ((clock_->now() - last_valid_prune_plan_).seconds() >= prune_plane_timeout_) {
      RCLCPP_FATAL(
        this->get_logger().get_child(name_),
        "Deviate global plan too much, prepareContext() returns PRUNE_PLAN_FAIL.");
      return dddmr_sys_core::PRUNE_PLAN_FAIL;
    }

    ctx.current_allowed_max_linear_speed =
      perception_3d_ros_->getSharedDataPtr()->current_allowed_max_linear_speed_;
    ctx.opinions = perception_3d_ros_->getStackedPerception()->getOpinions();
    ctx.prune_plan = prune_plan_;
  }

  //@ Freeze robot state snapshot consistently once per cycle
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    ctx.robot_pose = trans_gbl2b_;
    ctx.robot_state = robot_state_;
    ctx.ackermann_drive_state = ackermann_drive_state_;
    ctx.heading_deviation = heading_deviation_;
  }

  //@ Build KD-tree & PCL prune plan once for all generators and critics
  finalizeContextDerivedData(ctx);

  return dddmr_sys_core::TRAJECTORY_FOUND;
}

void Local_Planner::bindContextToSubsystems(const PlanningContext& ctx){
  auto tg_sd = trajectory_generators_ros_->getSharedDataPtr();
  tg_sd->robot_pose_ = ctx.robot_pose;
  tg_sd->global_frame_ = ctx.robot_pose.header.frame_id;
  tg_sd->base_frame_ = ctx.robot_pose.child_frame_id;
  tg_sd->robot_state_ = ctx.robot_state;
  tg_sd->ackermann_drive_state_ = ctx.ackermann_drive_state;
  tg_sd->prune_plan_ = ctx.prune_plan;
  tg_sd->current_allowed_max_linear_speed_ = ctx.current_allowed_max_linear_speed;

  //@ Initialize all theories once using the shared snapshot
  trajectory_generators_ros_->initializeTheories_wi_Shared_data();

  auto critic_sd = mpc_critics_ros_->getSharedDataPtr();
  critic_sd->robot_pose_ = ctx.robot_pose;
  critic_sd->global_frame_ = ctx.robot_pose.header.frame_id;
  critic_sd->base_frame_ = ctx.robot_pose.child_frame_id;
  critic_sd->robot_state_ = ctx.robot_state;
  critic_sd->ackermann_drive_state_ = ctx.ackermann_drive_state;
  critic_sd->prune_plan_ = ctx.prune_plan;
  critic_sd->pcl_prune_plan_ = ctx.pcl_prune_plan;
  critic_sd->pcl_perception_ = ctx.pcl_perception;
  critic_sd->pcl_perception_kdtree_ = ctx.pcl_perception_kdtree;
  critic_sd->heading_deviation_ = ctx.heading_deviation;
}

PairEvaluationResult Local_Planner::evaluatePairLocked(const std::string& traj_gen_name){
  PairEvaluationResult result;
  result.pair_name = traj_gen_name;
  result.best_traj.cost_ = -1.0;

  if (!trajectory_generators_ros_->theoryExists(traj_gen_name)) {
    RCLCPP_ERROR(
      this->get_logger().get_child(name_),
      "Specified trajectory generator '%s' is not declared in yaml.",
      traj_gen_name.c_str());
    return result;
  }

  if (!mpc_critics_ros_->hasCritics(traj_gen_name)) {
    RCLCPP_ERROR(
      this->get_logger().get_child(name_),
      "No paired critics configured for trajectory generator '%s'.",
      traj_gen_name.c_str());
    return result;
  }

  auto gen_start = std::chrono::steady_clock::now();
  auto local_trajectories = std::make_shared<std::vector<base_trajectory::Trajectory>>();
  trajectory_generators_ros_->generateAllTrajectories(traj_gen_name, local_trajectories);
  auto gen_end = std::chrono::steady_clock::now();
  result.generation_time_sec = std::chrono::duration<double>(gen_end - gen_start).count();

  auto score_start = std::chrono::steady_clock::now();
  result.all_trajectories = std::move(*local_trajectories);
  result.accepted_trajectories.reserve(result.all_trajectories.size());

  for (auto& traj : result.all_trajectories) {
    mpc_critics_ros_->scoreTrajectory(traj_gen_name, traj);

    if (traj.cost_ >= 0.0) {
      result.accepted_trajectories.push_back(traj);
    }

    result.rejected_trajectories[traj.rejected_by_].push_back(traj);
    result.reject_counts[traj.rejected_by_]++;
  }

  trajectory_generators_ros_->expertScoring(
    traj_gen_name,
    result.accepted_trajectories,
    result.rejected_trajectories,
    result.best_traj);

  auto score_end = std::chrono::steady_clock::now();
  result.scoring_time_sec = std::chrono::duration<double>(score_end - score_start).count();

  result.valid = (result.best_traj.cost_ >= 0.0);
  if (result.valid) {
    result.critic_costs = result.best_traj.critic_costs_;
  }

  RCLCPP_DEBUG(
    this->get_logger().get_child(name_),
    "Pair [%s]: gen=%.4fs score=%.4fs accepted=%zu/%zu valid=%d best_cost=%.4f",
    traj_gen_name.c_str(),
    result.generation_time_sec,
    result.scoring_time_sec,
    result.accepted_trajectories.size(),
    result.all_trajectories.size(),
    result.valid ? 1 : 0,
    result.best_traj.cost_);

  return result;
}

std::vector<PairEvaluationResult> Local_Planner::evaluatePairs(
    PlanningContext& ctx,
    const std::vector<std::string>& traj_gen_names){
  finalizeContextDerivedData(ctx);

  std::unique_lock<trajectory_generators::StackedGenerator::theory_mutex_t> tg_lock(
    *(trajectory_generators_ros_->getStackedGeneratorPtr()->getMutex()));
  std::unique_lock<mpc_critics::StackedScoringModel::model_mutex_t> critics_lock(
    *(mpc_critics_ros_->getStackedScoringModelPtr()->getMutex()));

  //@ Bind prepared context once for all trajectory generators and critics
  bindContextToSubsystems(ctx);

  //@ Ensure temporary shared_ptr references on ModelSharedData are always cleared on exit
  struct CriticsCleanupGuard {
    std::shared_ptr<mpc_critics::ModelSharedData> sd;
    ~CriticsCleanupGuard() {
      if (sd) {
        sd->pcl_perception_.reset(new pcl::PointCloud<pcl::PointXYZI>());
        sd->pcl_perception_kdtree_.reset(new pcl::KdTreeFLANN<pcl::PointXYZI>());
      }
    }
  } cleanup_guard{mpc_critics_ros_->getSharedDataPtr()};

  std::vector<PairEvaluationResult> results;
  results.reserve(traj_gen_names.size());
  for (const auto& traj_gen_name : traj_gen_names) {
    results.push_back(evaluatePairLocked(traj_gen_name));
  }

  return results;
}

void Local_Planner::setTrajectoryArbiter(std::shared_ptr<TrajectoryArbiter> arbiter){
  trajectory_arbiter_ = std::move(arbiter);
  prev_arbitrated_index_ = -1;
  prev_arbitrated_pair_name_.clear();
}

ArbitrationDecision Local_Planner::arbitrateTrajectories(
    const PlanningContext& ctx,
    const std::vector<PairEvaluationResult>& results){
  // Single-pair calls (e.g. heading alignment or single-generator mode) pass through directly
  if (results.size() == 1) {
    ArbitrationDecision decision;
    decision.pair_scores.resize(1, -1.0);
    if (results[0].valid) {
      decision.success = true;
      decision.selected_index = 0;
      decision.selected_pair_name = results[0].pair_name;
      decision.selected_traj = results[0].best_traj;
      decision.reason = "single_pair_passthrough";
      if (!results[0].all_trajectories.empty()) {
        decision.pair_scores[0] =
            static_cast<double>(results[0].accepted_trajectories.size()) /
            static_cast<double>(results[0].all_trajectories.size());
      }
    } else {
      decision.success = false;
      decision.selected_pair_name = results[0].pair_name;
      decision.selected_traj.cost_ = -1.0;
      decision.reason = "single_pair_invalid";
    }
    return decision;
  }

  if (!trajectory_arbiter_) {
    trajectory_arbiter_ = std::make_shared<RejectionThresholdArbiter>(
      arbiter_rejection_threshold_, arbiter_allow_fallback_);
  }

  ArbitrationObservation obs = buildArbitrationObservation(
    ctx, results, prev_arbitrated_index_, prev_arbitrated_pair_name_);

  ArbitrationDecision decision = trajectory_arbiter_->arbitrate(obs, results);

  if (decision.success) {
    prev_arbitrated_index_ = static_cast<int>(decision.selected_index);
    prev_arbitrated_pair_name_ = decision.selected_pair_name;
    const double rej = (decision.selected_index < obs.candidates.size())
        ? obs.candidates[decision.selected_index].rejection_ratio
        : -1.0;
    RCLCPP_DEBUG(
      this->get_logger().get_child(name_),
      "Arbiter [%s] selected pair '%s' (idx=%zu, rej=%.2f, cost=%.3f, reason=%s)",
      trajectory_arbiter_->getName().c_str(),
      decision.selected_pair_name.c_str(),
      decision.selected_index,
      rej,
      decision.selected_traj.cost_,
      decision.reason.c_str());
  } else {
    RCLCPP_DEBUG(
      this->get_logger().get_child(name_),
      "Arbiter [%s] found no valid trajectory (reason=%s)",
      trajectory_arbiter_->getName().c_str(),
      decision.reason.c_str());
  }

  return decision;
}

void Local_Planner::publishEvaluationDebug(
    const std::vector<PairEvaluationResult>& results,
    const ArbitrationDecision* decision){
  geometry_msgs::msg::PoseArray all_pose_arr;
  geometry_msgs::msg::PoseArray accepted_pose_arr;
  geometry_msgs::msg::PoseArray best_pose_arr;
  pcl::PointCloud<pcl::PointXYZ> cuboids_pcl;

  for (const auto& res : results) {
    for (const auto& traj : res.all_trajectories) {
      if (traj.getPosesSize() > 1) {
        trajectory2posearray_cuboids(traj, all_pose_arr, cuboids_pcl);
      }
    }
    for (const auto& traj : res.accepted_trajectories) {
      trajectory2posearray_cuboids(traj, accepted_pose_arr, cuboids_pcl);
    }
    if (decision == nullptr && res.valid) {
      trajectory2posearray_cuboids(res.best_traj, best_pose_arr, cuboids_pcl);
    }
  }
  if (decision != nullptr && decision->success) {
    trajectory2posearray_cuboids(decision->selected_traj, best_pose_arr, cuboids_pcl);
  }

  const auto now = clock_->now();
  const auto frame_id = perception_3d_ros_->getGlobalUtils()->getGblFrame();

  all_pose_arr.header.frame_id = frame_id;
  all_pose_arr.header.stamp = now;
  pub_trajectory_pose_array_->publish(all_pose_arr);

  accepted_pose_arr.header.frame_id = frame_id;
  accepted_pose_arr.header.stamp = now;
  pub_accepted_trajectory_pose_array_->publish(accepted_pose_arr);

  best_pose_arr.header.frame_id = frame_id;
  best_pose_arr.header.stamp = now;
  pub_best_trajectory_pose_->publish(best_pose_arr);
}

dddmr_sys_core::PlannerState Local_Planner::computeVelocityCommands(
    const std::vector<std::string>& traj_gen_names,
    std::vector<PairEvaluationResult>& results){
  ArbitrationDecision decision;
  return computeVelocityCommands(traj_gen_names, decision, &results);
}

dddmr_sys_core::PlannerState Local_Planner::computeVelocityCommands(
    const std::vector<std::string>& traj_gen_names,
    ArbitrationDecision& decision,
    std::vector<PairEvaluationResult>* out_results){
  decision = ArbitrationDecision{};
  decision.selected_traj.cost_ = -1.0;
  if (out_results != nullptr) {
    out_results->clear();
  }

  if (traj_gen_names.empty()) {
    RCLCPP_ERROR(this->get_logger().get_child(name_), "No trajectory generators specified.");
    return dddmr_sys_core::CONFIGURATION_ERROR;
  }

  for (const auto& traj_gen_name : traj_gen_names) {
    if (!trajectory_generators_ros_->theoryExists(traj_gen_name)) {
      RCLCPP_ERROR(
        this->get_logger().get_child(name_),
        "Specified trajectory generator: %s is not declare in yaml nor not consistent",
        traj_gen_name.c_str());
      return dddmr_sys_core::CONFIGURATION_ERROR;
    }
  }

  // for timing that gives real time even in simulation
  control_loop_time_ = clock_->now();

  PlanningContext ctx;
  dddmr_sys_core::PlannerState prep_state = prepareContext(ctx);
  if (prep_state != dddmr_sys_core::TRAJECTORY_FOUND) {
    return prep_state;
  }

  std::vector<PairEvaluationResult> results = evaluatePairs(ctx, traj_gen_names);
  decision = arbitrateTrajectories(ctx, results);
  publishEvaluationDebug(results, &decision);

  if (out_results != nullptr) {
    *out_results = std::move(results);
  }

  auto t_diff = clock_->now() - control_loop_time_;
  RCLCPP_DEBUG(this->get_logger().get_child(name_), "Full control cycle time: %.9f", t_diff.seconds());

  if (t_diff.seconds() > 1. / controller_frequency_) {
    RCLCPP_WARN(
      this->get_logger().get_child(name_),
      "Local planner control time exceed expect time: %.2f but is %.2f",
      1. / controller_frequency_, t_diff.seconds());
  }
  
  /*
  //@ Loop opinions
  for (const auto& opinion : ctx.opinions) {
    if (opinion == perception_3d::PATH_BLOCKED_WAIT) {
      RCLCPP_WARN_THROTTLE(this->get_logger().get_child(name_), *clock_, 5000, "Found the prune plan is blocked, go to wait state.");
      return dddmr_sys_core::PATH_BLOCKED_WAIT;
    } else if (opinion == perception_3d::PATH_BLOCKED_REPLANNING) {
      RCLCPP_WARN_THROTTLE(this->get_logger().get_child(name_), *clock_, 5000, "Found the prune plan is blocked, go to replanning.");
      return dddmr_sys_core::PATH_BLOCKED_REPLANNING;
    }
  }
  */
  if (!decision.success) {
    RCLCPP_WARN_THROTTLE(this->get_logger().get_child(name_), *clock_, 5000, "All trajectories are rejected by critics.");
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }

  return dddmr_sys_core::TRAJECTORY_FOUND;
}

dddmr_sys_core::PlannerState Local_Planner::computeVelocityCommand(std::string traj_gen_name, base_trajectory::Trajectory& best_traj){
  ArbitrationDecision decision;
  dddmr_sys_core::PlannerState state = computeVelocityCommands({traj_gen_name}, decision, nullptr);
  best_traj = decision.selected_traj;
  return state;
}

void Local_Planner::trajectory2posearray_cuboids(const base_trajectory::Trajectory& a_traj, 
                                      geometry_msgs::msg::PoseArray& pose_arr,
                                      pcl::PointCloud<pcl::PointXYZ>& cuboids_pcl){

  for(unsigned int i=0;i<a_traj.getPosesSize();i++){
      auto p = a_traj.getPose(i);
      pose_arr.poses.push_back(p.pose);
      //@ For cuboids debug
      //cuboids_pcl += a_traj.getCuboid(i);       
  }

}

/*
void Local_Planner::cbMCL_ground_normal(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
  
  ground_with_normals_.reset(new pcl::PointCloud<pcl::PointNormal>);
  pcl::fromROSMsg(*msg, *ground_with_normals_);
  if(perception_3d_ros_->getGlobalUtils()->getGblFrame().compare(msg->header.frame_id) != 0)
    ROS_ERROR("%s: the global frame is not consistent with topics and perception setting.", name_.c_str());
  global_frame_ = msg->header.frame_id;
  normal2quaternion();
}

void Local_Planner::normal2quaternion(){

  visualization_msgs::MarkerArray markerArray;
  for(size_t i=0;i<ground_with_normals_->points.size();i++){

    tf2::Vector3 axis_vector(ground_with_normals_->points[i].normal_x, ground_with_normals_->points[i].normal_y, ground_with_normals_->points[i].normal_z);

    tf2::Vector3 up_vector(1.0, 0.0, 0.0);
    tf2::Vector3 right_vector = axis_vector.cross(up_vector);
    right_vector.normalized();
    tf2::Quaternion q(right_vector, -1.0*acos(axis_vector.dot(up_vector)));
    q.normalize();

    //@Create arrow
    visualization_msgs::Marker marker;
    // Set the frame ID and timestamp.  See the TF tutorials for information on these.
    marker.header.frame_id = ground_with_normals_->header.frame_id;
    marker.header.stamp = ros::Time::now();

    // Set the namespace and id for this marker.  This serves to create a unique ID
    // Any marker sent with the same namespace and id will overwrite the old one
    marker.ns = "basic_shapes";
    marker.id = i;

    // Set the marker type.  Initially this is CUBE, and cycles between that and SPHERE, ARROW, and CYLINDER
    marker.type = visualization_msgs::Marker::ARROW;

    // Set the marker action.  Options are ADD, DELETE, and new in ROS Indigo: 3 (DELETEALL)
    marker.action = visualization_msgs::Marker::ADD;

    // Set the pose of the marker.  This is a full 6DOF pose relative to the frame/time specified in the header
    marker.pose.position.x = ground_with_normals_->points[i].x;
    marker.pose.position.y = ground_with_normals_->points[i].y;
    marker.pose.position.z = ground_with_normals_->points[i].z;
    marker.pose.orientation.x = q.getX();
    marker.pose.orientation.y = q.getY();
    marker.pose.orientation.z = q.getZ();
    marker.pose.orientation.w = q.getW();

    // Set the scale of the marker -- 1x1x1 here means 1m on a side
    marker.scale.x = 0.3; //scale.x is the arrow length,
    marker.scale.y = 0.05; //scale.y is the arrow width 
    marker.scale.z = 0.1; //scale.z is the arrow height. 

    double angle = atan2(ground_with_normals_->points[i].normal_z, 
                  sqrt(ground_with_normals_->points[i].normal_x*ground_with_normals_->points[i].normal_x+ ground_with_normals_->points[i].normal_y*ground_with_normals_->points[i].normal_y) ) * 180 / 3.1415926535;

    if(fabs(angle)<=10){
      marker.color.r = 1.0f;
      marker.color.g = 0.5f;
      marker.color.b = 0.0f;      
    }
    else{
      marker.color.r = 0.0f;
      marker.color.g = 0.8f;
      marker.color.b = 0.2f; 
    }

    marker.color.a = 0.6f;   
    markerArray.markers.push_back(marker); 
  }
  pub_pc_normal_.publish(markerArray);
}
*/

}// end of name space