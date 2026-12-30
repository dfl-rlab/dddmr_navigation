#ifndef MULTIIMAGEPROJECTION_H
#define MULTIIMAGEPROJECTION_H

#include "utility.h"
#include "channel.h"
#include "imageProjectionUtils.h"
#include <Eigen/QR>

// for tilted lidar
#include <tf2_eigen/tf2_eigen.hpp>

// get robot frame to sensor frame tf
#include "tf2_ros/buffer.h"
#include <tf2_ros/transform_listener.h>
#include "tf2_ros/create_timer_ros.h"

#include "tf2_ros/static_transform_broadcaster.h"

//auto detect cv bridge version to prepare for jazzy
#ifdef ROS_JAZZY
    // ROS 2 Iron, Jazzy, and newer use the .hpp extension
    #include <cv_bridge/cv_bridge.hpp>
#else
    // ROS 2 Humble and older use the .h extension
    #include <cv_bridge/cv_bridge.h>
#endif

#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/opencv.hpp>

#include <chrono>
#include <filesystem>
#include <map>

// omp voxel
#include <small_gicp/util/downsampling_omp.hpp>
#include <small_gicp/pcl/pcl_point_traits.hpp>
#ifdef TRT_ENABLED
#include "dddmr_trt/yolov8.h"
#include <opencv2/cudaimgproc.hpp>
#endif

class MultiImageProjection : public rclcpp::Node 
{
  public:

    MultiImageProjection(std::string name, Channel<ProjectionOut>& output_channel);

    ~MultiImageProjection() = default;
    
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg, const std::string& lidar_name);
    void cloudHandler();
    void tfInitial();
    const std::map<std::string, std::string>& getLidarTopicMap() const { return lidar_topic_map_; }
    
    bool to_fa_;
    bool pc_valid_;
    std::string mapping_dir_string_;
    rclcpp::TimerBase::SharedPtr cloud_handler_timer_;

  private:

    rclcpp::Clock::SharedPtr clock_;
    rclcpp::CallbackGroup::SharedPtr tf_listener_group_;
    rclcpp::CallbackGroup::SharedPtr cloud_handler_cb_group_;

    std::shared_ptr<tf2_ros::TransformListener> tfl_;
    std::shared_ptr<tf2_ros::Buffer> tf2Buffer_;  ///< @brief Used for transforming point clouds

    bool mergeInputClouds(pcl::PointCloud<PointType>::Ptr& merged_cloud, std_msgs::msg::Header& merged_header);
    bool loadSingleLidarXYZIRCloud(pcl::PointCloud<PointXYZIR>::Ptr& cloud_xyzir, std_msgs::msg::Header& header);
    void findStartEndAngle();
    void resetParameters();
    void projectPointCloud();
    void projectPointCloudWithRing();
    void processProjectedImage(cv::Mat& projected_image);
    void fillEmptyRowsByInterpolation(cv::Mat& projected_image);
    void zPitchRollFeatureRemoval();
    void cloudSegmentation();
    void labelComponents(int row, int col);
    void publishClouds();
    bool allEssentialTFReady();
    void getNoPitchPoint(PointType& pt_in, PointType& pt_out);
    
    pcl::PointCloud<PointType>::Ptr _laser_cloud_in;
    pcl::PointCloud<PointXYZIR>::Ptr _laser_cloud_in_xyzir;

    pcl::PointCloud<PointType>::Ptr _full_cloud;
    pcl::PointCloud<PointType>::Ptr _full_info_cloud;

    pcl::PointCloud<PointType>::Ptr _z_pitch_roll_decisive_feature_cloud;
    pcl::PointCloud<PointType>::Ptr _segmented_cloud;
    pcl::PointCloud<PointType>::Ptr _segmented_cloud_pure;
    pcl::PointCloud<PointType>::Ptr _outlier_cloud;
    pcl::PointCloud<PointType>::Ptr patched_ground_;
    pcl::PointCloud<PointType>::Ptr patched_ground_edge_;
    pcl::PointCloud<PointType>::Ptr ds_patched_ground_;
    pcl::PointCloud<PointType>::Ptr ds_patched_ground_edge_;
    pcl::PointCloud<PointType>::Ptr yolo_labelled_point_cloud_;
    pcl::PointCloud<PointType>::Ptr objects_excluding_cloud_;

    pcl::VoxelGrid<PointType> dsf_patched_ground_;

    size_t cloud_size_;
    int _vertical_scans;
    int _horizontal_scans;
    double _scan_period;
    float _ang_bottom;
    float _ang_resolution_X;
    float _ang_resolution_Y;
    float _segment_theta;
    int _segment_valid_point_num;
    int _segment_valid_line_num;
    std::string odom_type_;
    std::string base_ground_frame_, sensor_frame_, odom_child_frame_, projection_reference_frame_;

    Channel<ProjectionOut>& _output_channel;

    std::vector<std::string> lidar_names_;
    std::map<std::string, std::string> lidar_topic_map_;
    std::map<std::string, rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> sub_laser_cloud_map_;
    std::map<std::string, sensor_msgs::msg::PointCloud2::SharedPtr> laser_cloud_msg_map_;
    std::map<std::string, std::string> lidar_sensor_frame_map_;
    std::map<std::string, geometry_msgs::msg::TransformStamped> trans_b2s_map_;
    std::map<std::string, Eigen::Affine3d> tf_b2s_eigen_map_;
    std::mutex laser_cloud_msg_map_mutex_;
    bool has_new_cloud_;
    double cloud_handler_frequency_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr _pub_full_info_cloud;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr _pub_ground_cloud;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr _pub_segmented_cloud;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr _pub_zrollpitchfeature_cloud;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr _pub_segmented_cloud_pure;
    rclcpp::Publisher<cloud_msgs::msg::CloudInfo>::SharedPtr _pub_segmented_cloud_info;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr _pub_outlier_cloud;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_objects_excluding_cloud_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_moving_object_cloud_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_merged_cloud_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr _pub_projected_image;
    
    cloud_msgs::msg::CloudInfo _seg_msg;

    int _label_count;
    
    cv::Mat range_mat_removing_moving_object_;
    cv::Mat range_mat_objects_excluding_object_;
    Eigen::MatrixXf _range_mat;   // range matrix for range image
    Eigen::MatrixXi _label_mat;   // label matrix for segmentaiton marking
    Eigen::Matrix<int8_t,Eigen::Dynamic,Eigen::Dynamic> _ground_mat;  // ground matrix for ground cloud marking

    float _maximum_detection_range;
    float _minimum_detection_range;
    double distance_for_patch_between_rings_;
    int first_frame_processed_;
    bool got_baselink2sensor_tf_;
    geometry_msgs::msg::TransformStamped trans_b2s_, trans_b2g_;
    tf2::Stamped<tf2::Transform> tf2_trans_b2s_, tf2_trans_c2s_;
    geometry_msgs::msg::TransformStamped trans_c2s_;
    geometry_msgs::msg::TransformStamped trans_c2b_;
    geometry_msgs::msg::TransformStamped trans_m2ci_;
    
    //@ list of pointcloud sticher for non-repetitive scan lidar
    std::list<pcl::PointCloud<PointType>> pcl_stitcher_;
    std::list<pcl::PointCloud<PointXYZIR>> pcl_stitcher_xyzir_;
    bool use_ring_projection_;    
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;
    
    double last_save_depth_img_time_;
    double time_step_between_depth_image_;
    
    int stitcher_num_;
    
    bool is_trt_engine_exist_;
    std::string trt_model_path_;
    int projected_image_stack_size_;
    std::vector<int64_t> moving_object_labels_;
    std::vector<int64_t> objects_excluding_labels_;
    double segmentation_threshold_;
    int objects_excluding_close_kernel_size_;
    int yolo_image_size_;
    std::deque<cv::Mat> projected_image_queue_;
    
    double sensor_install_pitch_;
    double ground_slope_tolerance_, ground_dz_tolerance_;
    
    bool patch_first_ring_to_baselink_;

    double ground_fov_bottom_;
    double ground_fov_top_;
    double ground_positive_start_;
    double ground_positive_stop_;
    double ground_negative_start_;
    double ground_negative_stop_;

    double ignore_fov_bottom_;
    double ignore_fov_top_;
    double ignore_positive_start_;
    double ignore_positive_stop_;
    double ignore_negative_start_;
    double ignore_negative_stop_;

    bool use_sensor_height_to_filter_out_ground_;
    
    double yaw_correction_;
    double pitch_correction_;
    tf2::Stamped<tf2::Transform> ideal_sensor_orientation2sensor_;

#ifdef TRT_ENABLED
    std::shared_ptr<YoloV8> yolov8_;
#endif
};

#endif  // MULTIIMAGEPROJECTION_H
