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

#ifndef DDDMR_LOCAL_PLANNER_H_
#define DDDMR_LOCAL_PLANNER_H_

/*For graph*/
#include <chrono>
#include <map>
#include <mutex>
#include <unordered_map>
#include <set>
#include <queue> 
#include <angles/angles.h>
/*For perception plugin*/
#include <perception_3d/perception_3d_ros.h>

/*For critics plugin*/
#include <mpc_critics/mpc_critics_ros.h>

/*For trajectory generators plugin*/
#include <trajectory_generators/trajectory_generators_ros.h>

/*For edge markers*/
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>

//@planner state
#include <dddmr_sys_core/dddmr_enum_states.h>

//@trajectory arbiter (best-among-best)
#include <local_planner/trajectory_arbiter.h>

namespace local_planner {

struct PlanningContext {
  rclcpp::Time stamp;
  geometry_msgs::msg::TransformStamped robot_pose;
  nav_msgs::msg::Odometry robot_state;
  ackermann_msgs::msg::AckermannDriveStamped ackermann_drive_state;
  nav_msgs::msg::Path prune_plan;
  pcl::PointCloud<pcl::PointXYZI>::Ptr pcl_prune_plan;
  pcl::PointCloud<pcl::PointXYZI>::Ptr pcl_perception;
  pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr pcl_perception_kdtree;
  double current_allowed_max_linear_speed{-1.0};
  double heading_deviation{0.0};
  std::vector<perception_3d::PerceptionOpinion> opinions;
};

struct PairEvaluationResult {
  std::string pair_name;
  bool valid{false};
  base_trajectory::Trajectory best_traj;
  std::map<std::string, double> critic_costs;
  std::vector<base_trajectory::Trajectory> all_trajectories;
  std::vector<base_trajectory::Trajectory> accepted_trajectories;
  std::map<std::string, std::vector<base_trajectory::Trajectory>> rejected_trajectories;
  std::map<std::string, size_t> reject_counts;
  double generation_time_sec{0.0};
  double scoring_time_sec{0.0};
};

class Local_Planner : public rclcpp::Node {

    public:
      Local_Planner(const std::string& name, const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
      
      void initial(
        const std::shared_ptr<perception_3d::Perception3D_ROS>& perception_3d,
        const std::shared_ptr<mpc_critics::MPC_Critics_ROS>& mpc_critics,
        const std::shared_ptr<trajectory_generators::Trajectory_Generators_ROS>& trajectory_generators);

      ~Local_Planner();

      void setPlan(const std::vector<geometry_msgs::msg::PoseStamped>& orig_global_plan);

      //@ Decoupled multi-generator pipeline:
      //@ 1. prepareContext(): snapshot perception, TF, odom, prune plan, KD-tree once per cycle
      //@ 2. evaluatePairs(): bind context once, evaluate each (generator, critic set) pair, return all bests
      //@ 3. arbitrateTrajectories(): select the winning trajectory across pairs (rule-based or future RL)
      dddmr_sys_core::PlannerState prepareContext(PlanningContext& ctx);
      static void finalizeContextDerivedData(PlanningContext& ctx);
      std::vector<PairEvaluationResult> evaluatePairs(
        PlanningContext& ctx,
        const std::vector<std::string>& traj_gen_names);
      ArbitrationDecision arbitrateTrajectories(
        const PlanningContext& ctx,
        const std::vector<PairEvaluationResult>& results);

      void setTrajectoryArbiter(std::shared_ptr<TrajectoryArbiter> arbiter);
      std::shared_ptr<TrajectoryArbiter> getTrajectoryArbiter() const { return trajectory_arbiter_; }

      //@ Multi-generator one-shot entry points
      dddmr_sys_core::PlannerState computeVelocityCommands(
        const std::vector<std::string>& traj_gen_names,
        std::vector<PairEvaluationResult>& results);
      dddmr_sys_core::PlannerState computeVelocityCommands(
        const std::vector<std::string>& traj_gen_names,
        ArbitrationDecision& decision,
        std::vector<PairEvaluationResult>* out_results = nullptr);

      //@ Legacy single-generator entry point (delegates to computeVelocityCommands)
      dddmr_sys_core::PlannerState computeVelocityCommand(std::string traj_gen_name, base_trajectory::Trajectory& best_traj);
      void getBestTrajectory(std::string traj_gen_name, base_trajectory::Trajectory& best_traj);

      //@ shared data for trajectory generator, we manage the variables by this way for future changed to ROS2
      std::shared_ptr<trajectory_generators::TrajectoryGeneratorSharedData> traj_shared_data_;
      
      bool isGoalReached();
      
      bool isInitialHeadingAligned(double m_tolerance);
      bool isGoalHeadingAligned();

      void updateGlobalPose();
      geometry_msgs::msg::TransformStamped getGlobalPose();
      std::string getControlFrame();

      void syncRobotState(nav_msgs::msg::Odometry& odom, ackermann_msgs::msg::AckermannDriveStamped& ackermann_drive_state);
      
    private: 
      
      rclcpp::Clock::SharedPtr clock_;

      rclcpp::CallbackGroup::SharedPtr cbs_group_;
      rclcpp::CallbackGroup::SharedPtr tf_listener_group_;

      //@ for percertion
      std::shared_ptr<perception_3d::Perception3D_ROS> perception_3d_ros_;
      //@ for critics
      std::shared_ptr<mpc_critics::MPC_Critics_ROS> mpc_critics_ros_;
      //@ for trajectory generator
      std::shared_ptr<trajectory_generators::Trajectory_Generators_ROS> trajectory_generators_ros_;

      std::string global_frame_;
      std::string robot_frame_;
      std::string odom_topic_;
      std::string odom_topic_qos_;
      std::string steering_state_topic_;

      /*For cuboid visualization*/
      visualization_msgs::msg::MarkerArray robot_cuboid_;
      visualization_msgs::msg::Marker marker_edge_;

      /*Original point cloud*/
      pcl::PointCloud<pcl::PointNormal>::Ptr ground_with_normals_;
      
      /*global plan from global planner*/
      std::vector<geometry_msgs::msg::PoseStamped> global_plan_;
      pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kdtree_global_plan_; 
      pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_global_plan_;
      
      /*store global pose*/
      geometry_msgs::msg::TransformStamped trans_gbl2b_;
      
      /*Compute shortest between robot heading and given pose*/
      double getShortestAngleFromPose2RobotHeading(tf2::Transform m_pose);

      /*Pub*/
      rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_robot_cuboid_;
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_aggregate_observation_;
      rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_prune_plan_;
      rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_accepted_trajectory_pose_array_;
      rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_best_trajectory_pose_;
      rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_trajectory_pose_array_;
      //ros::Publisher pub_pc_normal_;
      //ros::Publisher pub_trajectory_cuboids_;
      

      /*Sub*/
      rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_ros_sub_;
      rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr steering_state_ros_sub_;
      
      /*cb*/
      void cbOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
      void cbSteeringState(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg);

      void trajectory2posearray_cuboids(const base_trajectory::Trajectory& a_traj, 
                                      geometry_msgs::msg::PoseArray& pose_arr,
                                      pcl::PointCloud<pcl::PointXYZ>& cuboids);

      void bindContextToSubsystems(const PlanningContext& ctx);
      PairEvaluationResult evaluatePairLocked(const std::string& traj_gen_name);
      void publishEvaluationDebug(
        const std::vector<PairEvaluationResult>& results,
        const ArbitrationDecision* decision = nullptr);
      
      void parseCuboid();
      //void normal2quaternion();
      void prunePlan(double forward_distance, double backward_distance);
      double getDistanceBTWPoseStamp(const geometry_msgs::msg::PoseStamped& a, const geometry_msgs::msg::PoseStamped& b);

      /* Variables for prune. I have no idea to put these variables now.
         This should be optimize in future. The variables affect the control behavior.
         The variable should be adapt to vehicle speed!!!
      */
      double forward_prune_, backward_prune_, heading_tracking_distance_, heading_align_angle_;

      /*Timer for robust system design*/
      double prune_plane_timeout_;
      rclcpp::Time last_valid_prune_plan_;
      bool got_odom_;
      double heading_deviation_{0.0};
      std::mutex robot_state_mutex_;

      double xy_goal_tolerance_, yaw_goal_tolerance_;
      double controller_frequency_;

      rclcpp::Time control_loop_time_;
      
      std::vector<base_trajectory::Trajectory> accepted_trajectories_;
      std::map<std::string, std::vector<base_trajectory::Trajectory>> rejected_trajectories_;

      //@ Cross-pair trajectory arbiter (swappable for future RL-based policy)
      std::shared_ptr<TrajectoryArbiter> trajectory_arbiter_;
      std::string arbiter_type_{"rejection_threshold"};
      double arbiter_rejection_threshold_{0.5};
      bool arbiter_allow_fallback_{true};
      ThreeModeArbiterConfig three_mode_arbiter_config_;
      int prev_arbitrated_index_{-1};
      std::string prev_arbitrated_pair_name_;

    protected:

      std::shared_ptr<tf2_ros::TransformListener> tfl_;
      std::shared_ptr<tf2_ros::Buffer> tf2Buffer_;  ///< @brief Used for transforming point clouds
      nav_msgs::msg::Odometry robot_state_;
      ackermann_msgs::msg::AckermannDriveStamped ackermann_drive_state_;
      std::shared_ptr<std::vector<base_trajectory::Trajectory>> trajectories_;
      nav_msgs::msg::Path prune_plan_;
      pcl::PointCloud<pcl::PointXYZI> pcl_prune_plan_; //@ will be copied to perception_ros, so do not use shared_ptr
      std::string name_;
      
};

} // end of name space

#endif  // DDDMR_LOCAL_PLANNER_H_