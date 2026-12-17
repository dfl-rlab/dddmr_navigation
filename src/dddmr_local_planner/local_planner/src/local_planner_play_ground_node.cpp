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

#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <perception_3d/perception_3d_ros.h>
#include <trajectory_generators/trajectory_generators_ros.h>
#include <mpc_critics/mpc_critics_ros.h>
#include <local_planner/local_planner.h>
#include "rclcpp/rclcpp.hpp"

namespace local_planner {

struct PairDebugPublishers {
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_all;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_accepted;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_best;
};

class PlayGround : public rclcpp::Node
{
public:
  PlayGround(std::string name);
  void initial(
    const std::shared_ptr<perception_3d::Perception3D_ROS>& perception_3d,
    const std::shared_ptr<mpc_critics::MPC_Critics_ROS>& mpc_critics,
    const std::shared_ptr<trajectory_generators::Trajectory_Generators_ROS>& trajectory_generators,
    const std::shared_ptr<local_planner::Local_Planner>& local_planner);

private:

  std::string name_;
  rclcpp::Clock::SharedPtr clock_;

  std::shared_ptr<perception_3d::Perception3D_ROS> perception_3d_ros_;
  std::shared_ptr<mpc_critics::MPC_Critics_ROS> mpc_critics_ros_;
  std::shared_ptr<trajectory_generators::Trajectory_Generators_ROS> trajectory_generators_ros_;
  std::shared_ptr<local_planner::Local_Planner> local_planner_;

  std::vector<std::string> test_trajectory_generators_;

  visualization_msgs::msg::MarkerArray robot_cuboid_;
  visualization_msgs::msg::Marker marker_edge_;
  
  //@ pub and sub
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_trajectory_pose_array_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_prune_plan_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_best_trajectory_pose_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_accepted_trajectory_pose_array_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_obstacle_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_robot_cuboid_;
  std::map<std::string, PairDebugPublishers> pair_publishers_;

  //@ function
  void parseCuboid();
  void cbClickedPoint(const geometry_msgs::msg::PointStamped::SharedPtr clicked_goal);
  void trajectory2posearray_cuboids(const base_trajectory::Trajectory& a_traj, 
                                      geometry_msgs::msg::PoseArray& pose_arr,
                                      pcl::PointCloud<pcl::PointXYZ>& cuboids_pcl);
}; 

PlayGround::PlayGround(std::string name): Node(name)
{
  name_ = name;
  clock_ = this->get_clock();

  auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  pub_trajectory_pose_array_ = this->create_publisher<geometry_msgs::msg::PoseArray>("all_trajectories", latched_qos);

  clicked_point_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      "clicked_point", 1, 
      std::bind(&PlayGround::cbClickedPoint, this, std::placeholders::_1));
  
  pub_prune_plan_ = this->create_publisher<nav_msgs::msg::Path>("prune_plan", latched_qos);
  pub_best_trajectory_pose_ = this->create_publisher<geometry_msgs::msg::PoseArray>("best_trajectory", latched_qos);
  pub_accepted_trajectory_pose_array_ = this->create_publisher<geometry_msgs::msg::PoseArray>("accepted_trajectories", latched_qos);
  pub_obstacle_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("obstacle", latched_qos);
  pub_robot_cuboid_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("robot_cuboid", latched_qos);
}

void PlayGround::initial(
    const std::shared_ptr<perception_3d::Perception3D_ROS>& perception_3d,
    const std::shared_ptr<mpc_critics::MPC_Critics_ROS>& mpc_critics,
    const std::shared_ptr<trajectory_generators::Trajectory_Generators_ROS>& trajectory_generators,
    const std::shared_ptr<local_planner::Local_Planner>& local_planner){
  perception_3d_ros_ = perception_3d;
  mpc_critics_ros_ = mpc_critics;
  trajectory_generators_ros_ = trajectory_generators;
  local_planner_ = local_planner;

  std::vector<std::string> default_generators = {
    "dd_simple_sim2", "dd_simple_sim5", "dd_simple_backward"
  };
  this->declare_parameter("test_trajectory_generators", rclcpp::ParameterValue(default_generators));
  this->get_parameter("test_trajectory_generators", test_trajectory_generators_);

  auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  for (const auto& gen_name : test_trajectory_generators_) {
    PairDebugPublishers pubs;
    pubs.pub_all = this->create_publisher<geometry_msgs::msg::PoseArray>(
      gen_name + "/all_trajectories", latched_qos);
    pubs.pub_accepted = this->create_publisher<geometry_msgs::msg::PoseArray>(
      gen_name + "/accepted_trajectories", latched_qos);
    pubs.pub_best = this->create_publisher<geometry_msgs::msg::PoseArray>(
      gen_name + "/best_trajectory", latched_qos);
    pair_publishers_[gen_name] = pubs;
    RCLCPP_INFO(
      this->get_logger().get_child(name_),
      "Registered test generator pair: %s (topics: %s/{all,accepted,best}_trajectories)",
      gen_name.c_str(), gen_name.c_str());
  }

  parseCuboid();
}

void PlayGround::parseCuboid(){
  marker_edge_.header.frame_id = perception_3d_ros_->getGlobalUtils()->getRobotFrame();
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

void PlayGround::trajectory2posearray_cuboids(const base_trajectory::Trajectory& a_traj, 
                                      geometry_msgs::msg::PoseArray& pose_arr,
                                      pcl::PointCloud<pcl::PointXYZ>& cuboids_pcl){
  (void)cuboids_pcl;
  for(unsigned int i=0;i<a_traj.getPosesSize();i++){
      auto p = a_traj.getPose(i);
      pose_arr.poses.push_back(p.pose);
  }
}

void PlayGround::cbClickedPoint(const geometry_msgs::msg::PointStamped::SharedPtr clicked_goal){
  
  RCLCPP_INFO(this->get_logger(), "Got clicked point: %.2f, %.2f", clicked_goal->point.x, clicked_goal->point.y);
  
  const auto now = clock_->now();
  const std::string gbl_frame = perception_3d_ros_->getGlobalUtils()->getGblFrame();
  const std::string robot_frame = perception_3d_ros_->getGlobalUtils()->getRobotFrame();

  //@ publish robot cuboid
  robot_cuboid_.markers.clear();
  marker_edge_.header.stamp = now;
  robot_cuboid_.markers.push_back(marker_edge_);
  pub_robot_cuboid_->publish(robot_cuboid_);

  /*
   * Step 1: Prepare ONE frozen PlanningContext snapshot for all generator/critic pairs
   */
  local_planner::PlanningContext ctx;
  ctx.stamp = now;

  ctx.robot_pose.header.frame_id = gbl_frame;
  ctx.robot_pose.header.stamp = now;
  ctx.robot_pose.child_frame_id = robot_frame;
  ctx.robot_pose.transform.translation.x = 0.0;
  ctx.robot_pose.transform.translation.y = 0.0;
  ctx.robot_pose.transform.translation.z = 0.0;
  ctx.robot_pose.transform.rotation.x = 0.0;
  ctx.robot_pose.transform.rotation.y = 0.0;
  ctx.robot_pose.transform.rotation.z = 0.0;
  ctx.robot_pose.transform.rotation.w = 1.0;

  // Simulate current robot speed (change to observe DWA window effects)
  ctx.robot_state.twist.twist.linear.x = 0.4;
  ctx.robot_state.twist.twist.angular.z = 0.0;
  ctx.current_allowed_max_linear_speed = -1.0; // negative ignores speed cap

  // Simulate a pruned plan toward clicked point
  ctx.prune_plan.header.frame_id = gbl_frame;
  ctx.prune_plan.header.stamp = now;
  double dx = clicked_goal->point.x / 20.0;
  double dy = clicked_goal->point.y / 20.0;
  for (int i = 0; i < 20; ++i) {
    geometry_msgs::msg::PoseStamped pst;
    pst.header.frame_id = gbl_frame;
    pst.pose.position.x = dx * i;
    pst.pose.position.y = dy * i;
    pst.pose.orientation.w = 1.0;
    ctx.prune_plan.poses.push_back(pst);
  }
  pub_prune_plan_->publish(ctx.prune_plan);

  //@ Create a synthetic obstacle block in front of robot so collision critics reject colliding trajectories
  pcl::PointCloud<pcl::PointXYZI>::Ptr obstacle(new pcl::PointCloud<pcl::PointXYZI>());
  obstacle->header.frame_id = gbl_frame;
  pcl::PointXYZI pt1, pt2, pt3, pt4, pt5;
  pt1.x = 0.80; pt1.y = 0.60; pt1.z = 0.2;
  pt2.x = 0.75; pt2.y = 0.65; pt2.z = 0.2;
  pt3.x = 0.85; pt3.y = 0.55; pt3.z = 0.2;
  pt4.x = 0.70; pt4.y = 0.70; pt4.z = 0.2;
  pt5.x = 0.90; pt5.y = 0.50; pt5.z = 0.2;
  obstacle->push_back(pt1);
  obstacle->push_back(pt2);
  obstacle->push_back(pt3);
  obstacle->push_back(pt4);
  obstacle->push_back(pt5);

  sensor_msgs::msg::PointCloud2 ros_msg_obstacle;
  pcl::toROSMsg(*obstacle, ros_msg_obstacle);
  pub_obstacle_->publish(ros_msg_obstacle);

  ctx.pcl_perception = obstacle;

  //@ Build KD-tree & PCL prune plan once across all pairs
  local_planner::Local_Planner::finalizeContextDerivedData(ctx);

  /*
   * Step 2: Evaluate all (generator, critic set) pairs against the single PlanningContext
   */
  auto results = local_planner_->evaluatePairs(ctx, test_trajectory_generators_);

  /*
   * Step 3: Arbitrate across pairs ("best among best")
   */
  auto decision = local_planner_->arbitrateTrajectories(ctx, results);

  /*
   * Step 4: Report and visualize each pair + the arbitrated winning trajectory
   */
  geometry_msgs::msg::PoseArray combined_all_arr;
  geometry_msgs::msg::PoseArray combined_accepted_arr;
  geometry_msgs::msg::PoseArray arbitrated_best_arr;
  pcl::PointCloud<pcl::PointXYZ> cuboids_pcl;

  for (const auto& res : results) {
    geometry_msgs::msg::PoseArray pair_all_arr;
    geometry_msgs::msg::PoseArray pair_accepted_arr;
    geometry_msgs::msg::PoseArray pair_best_arr;

    for (const auto& traj : res.all_trajectories) {
      if (traj.getPosesSize() > 1) {
        trajectory2posearray_cuboids(traj, pair_all_arr, cuboids_pcl);
        trajectory2posearray_cuboids(traj, combined_all_arr, cuboids_pcl);
      }
    }
    for (const auto& traj : res.accepted_trajectories) {
      trajectory2posearray_cuboids(traj, pair_accepted_arr, cuboids_pcl);
      trajectory2posearray_cuboids(traj, combined_accepted_arr, cuboids_pcl);
    }
    if (res.valid) {
      trajectory2posearray_cuboids(res.best_traj, pair_best_arr, cuboids_pcl);
    }

    auto pub_it = pair_publishers_.find(res.pair_name);
    if (pub_it != pair_publishers_.end()) {
      pair_all_arr.header.frame_id = gbl_frame;
      pair_all_arr.header.stamp = now;
      pub_it->second.pub_all->publish(pair_all_arr);

      pair_accepted_arr.header.frame_id = gbl_frame;
      pair_accepted_arr.header.stamp = now;
      pub_it->second.pub_accepted->publish(pair_accepted_arr);

      pair_best_arr.header.frame_id = gbl_frame;
      pair_best_arr.header.stamp = now;
      pub_it->second.pub_best->publish(pair_best_arr);
    }

    std::ostringstream critic_ss;
    for (const auto& kv : res.critic_costs) {
      critic_ss << kv.first << "=" << kv.second << " ";
    }
    std::ostringstream reject_ss;
    for (const auto& kv : res.reject_counts) {
      reject_ss << kv.first << ":" << kv.second << " ";
    }
    const double rej_ratio = res.all_trajectories.empty()
        ? 1.0
        : 1.0 - (static_cast<double>(res.accepted_trajectories.size()) /
                 static_cast<double>(res.all_trajectories.size()));

    if (res.valid && res.best_traj.getPosesSize() > 0) {
      const auto end_pose = res.best_traj.getPose(res.best_traj.getPosesSize() - 1).pose.position;
      RCLCPP_INFO(
        this->get_logger(),
        "[%s] VALID | accepted=%zu/%zu (rej=%.2f) | best=(vx=%.2f, wz=%.2f, cost=%.3f, end=(%.2f, %.2f)) | "
        "gen=%.2fms score=%.2fms | critics=[%s] | stats=[%s]",
        res.pair_name.c_str(),
        res.accepted_trajectories.size(),
        res.all_trajectories.size(),
        rej_ratio,
        res.best_traj.xv_,
        res.best_traj.thetav_,
        res.best_traj.cost_,
        end_pose.x,
        end_pose.y,
        res.generation_time_sec * 1000.0,
        res.scoring_time_sec * 1000.0,
        critic_ss.str().c_str(),
        reject_ss.str().c_str());
    } else {
      RCLCPP_WARN(
        this->get_logger(),
        "[%s] REJECTED | accepted=%zu/%zu (rej=%.2f) | gen=%.2fms score=%.2fms | stats=[%s]",
        res.pair_name.c_str(),
        res.accepted_trajectories.size(),
        res.all_trajectories.size(),
        rej_ratio,
        res.generation_time_sec * 1000.0,
        res.scoring_time_sec * 1000.0,
        reject_ss.str().c_str());
    }
  }

  if (decision.success) {
    trajectory2posearray_cuboids(decision.selected_traj, arbitrated_best_arr, cuboids_pcl);
    RCLCPP_INFO(
      this->get_logger(),
      "[ARBITER:%s] SELECTED '%s' (idx=%zu, reason=%s) | cmd=(vx=%.2f, wz=%.2f, cost=%.3f)",
      local_planner_->getTrajectoryArbiter()->getName().c_str(),
      decision.selected_pair_name.c_str(),
      decision.selected_index,
      decision.reason.c_str(),
      decision.selected_traj.xv_,
      decision.selected_traj.thetav_,
      decision.selected_traj.cost_);
  } else {
    RCLCPP_WARN(
      this->get_logger(),
      "[ARBITER:%s] NO WINNER (reason=%s)",
      local_planner_->getTrajectoryArbiter()->getName().c_str(),
      decision.reason.c_str());
  }

  combined_all_arr.header.frame_id = gbl_frame;
  combined_all_arr.header.stamp = now;
  pub_trajectory_pose_array_->publish(combined_all_arr);

  combined_accepted_arr.header.frame_id = gbl_frame;
  combined_accepted_arr.header.stamp = now;
  pub_accepted_trajectory_pose_array_->publish(combined_accepted_arr);

  arbitrated_best_arr.header.frame_id = gbl_frame;
  arbitrated_best_arr.header.stamp = now;
  pub_best_trajectory_pose_->publish(arbitrated_best_arr);
}
}//ns

int main(int argc, char** argv){

  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;

  auto node_tg = std::make_shared<trajectory_generators::Trajectory_Generators_ROS>("trajectory_generators");
  auto node_mc = std::make_shared<mpc_critics::MPC_Critics_ROS>("mpc_critics");
  auto node_p3 = std::make_shared<perception_3d::Perception3D_ROS>("perception_3d_local");
  // Remap Local_Planner's volatile debug topics so they do not clash with PlayGround's transient_local RViz topics
  rclcpp::NodeOptions lp_options;
  lp_options.arguments({
    "--ros-args",
    "-r", "robot_cuboid:=local_planner/robot_cuboid",
    "-r", "prune_plan:=local_planner/prune_plan",
    "-r", "best_trajectory:=local_planner/best_trajectory",
    "-r", "accepted_trajectory:=local_planner/accepted_trajectory",
    "-r", "trajectory:=local_planner/trajectory",
    "-r", "aggregated_pc:=local_planner/aggregated_pc"
  });
  auto node_lp = std::make_shared<local_planner::Local_Planner>("local_planner", lp_options);
  auto node_lppg = std::make_shared<local_planner::PlayGround>("local_planner_play_ground");
 
  executor.add_node(node_tg);
  executor.add_node(node_mc);
  executor.add_node(node_p3);
  executor.add_node(node_lp);
  executor.add_node(node_lppg);

  node_tg->initial();
  node_mc->initial();
  node_p3->initial();
  node_lp->initial(node_p3, node_mc, node_tg);
  node_lppg->initial(node_p3, node_mc, node_tg, node_lp);
  executor.spin();

  rclcpp::shutdown();

}
