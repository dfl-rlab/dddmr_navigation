#include "imageProjectionTool.h"
#include <chrono>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include "rclcpp/rclcpp.hpp"

// ROS bag
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_cpp/converter_interfaces/serialization_format_converter.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include "rclcpp/serialization.hpp"

//interactive
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "interactive_pose_graph_editor.h"

using namespace std::chrono_literals;

class BagReader : public rclcpp::Node
{
  public:
    BagReader(std::shared_ptr<ImageProjectionTool> ip);
    std::string getBagFilePath(){return bag_file_dir_;}
    std::string getOdometryTopic(){return odometry_topic_;}
    void initPointCloudPublishers(const std::map<std::string, std::string>& lidar_topic_map);
    void writeLog(std::string input_str){RCLCPP_INFO(this->get_logger(), "%s", input_str.c_str());}
    rclcpp::Time first_odom_stamp_, current_odom_stamp_;
    bool pause_mapping_;
    std::string operation_command_;
    bool next_frame_{false};
    bool export_current_selection_{false};
    bool select_all_{false};
    bool clear_selection_{false};
    bool selection_dirty_{false};
    int undo_remove_count_{0};
    std::deque<std::pair<pcl::PointCloud<PointType>::Ptr, std::string>> pending_removals_;
    std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> raw_point_cloud_pub_map_;
    std::string bag_format_;
    pcl::PointCloud<PointType>::Ptr selected_cloud_;
    std::shared_ptr<ImageProjectionTool> ip_;
    float xmax_{50.0f}, xmin_{-50.0f}, ymax_{50.0f}, ymin_{-50.0f}, zmax_{50.0f}, zmin_{-50.0f};

  private:

    std::string bag_file_dir_;
    std::string odometry_topic_;
    
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_pause_;
    void bagPauseCb(const std_msgs::msg::Bool::SharedPtr msg);
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_operation_command_;
    void operationCommandCb(const std_msgs::msg::String::SharedPtr msg);
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_selected_points_;
    void selectedPointsCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_removed_points_;
    void removedPointsCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_removal_command_;
    void removalCommandCb(const std_msgs::msg::String::SharedPtr msg);
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_xmax_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_xmin_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_ymax_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_ymin_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_zmax_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_zmin_;
    void xmaxCb(const std_msgs::msg::Float32::SharedPtr msg);
    void xminCb(const std_msgs::msg::Float32::SharedPtr msg);
    void ymaxCb(const std_msgs::msg::Float32::SharedPtr msg);
    void yminCb(const std_msgs::msg::Float32::SharedPtr msg);
    void zmaxCb(const std_msgs::msg::Float32::SharedPtr msg);
    void zminCb(const std_msgs::msg::Float32::SharedPtr msg);
};

BagReader::BagReader(std::shared_ptr<ImageProjectionTool> ip):Node("bag_reader"), pause_mapping_(true), ip_(ip){
  
  declare_parameter("bag_file_dir", rclcpp::ParameterValue(""));
  this->get_parameter("bag_file_dir", bag_file_dir_);
  RCLCPP_INFO(this->get_logger(), "bag_file_dir: %s", bag_file_dir_.c_str());

  declare_parameter("bag_format", rclcpp::ParameterValue("sqlite3"));
  this->get_parameter("bag_format", bag_format_);
  RCLCPP_INFO(this->get_logger(), "bag_format: %s", bag_format_.c_str());

  declare_parameter("odometry_topic", rclcpp::ParameterValue(""));
  this->get_parameter("odometry_topic", odometry_topic_);
  RCLCPP_INFO(this->get_logger(), "odometry_topic: %s", odometry_topic_.c_str());
  sub_pause_ = this->create_subscription<std_msgs::msg::Bool>(
        "lego_loam_bag_pause", 1,
        std::bind(&BagReader::bagPauseCb, this, std::placeholders::_1));
  sub_operation_command_ = this->create_subscription<std_msgs::msg::String>(
        "operation_command_msg", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
        std::bind(&BagReader::operationCommandCb, this, std::placeholders::_1));
  sub_selected_points_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "point_cloud_selection/selected_points", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
        std::bind(&BagReader::selectedPointsCb, this, std::placeholders::_1));
  sub_removed_points_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "point_cloud_removal/removed_points", rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        std::bind(&BagReader::removedPointsCb, this, std::placeholders::_1));
  sub_removal_command_ = this->create_subscription<std_msgs::msg::String>(
        "point_cloud_removal/command", rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        std::bind(&BagReader::removalCommandCb, this, std::placeholders::_1));
  auto qos_tl = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  sub_xmax_ = this->create_subscription<std_msgs::msg::Float32>(
        "pc2depthimg/xmax", qos_tl, std::bind(&BagReader::xmaxCb, this, std::placeholders::_1));
  sub_xmin_ = this->create_subscription<std_msgs::msg::Float32>(
        "pc2depthimg/xmin", qos_tl, std::bind(&BagReader::xminCb, this, std::placeholders::_1));
  sub_ymax_ = this->create_subscription<std_msgs::msg::Float32>(
        "pc2depthimg/ymax", qos_tl, std::bind(&BagReader::ymaxCb, this, std::placeholders::_1));
  sub_ymin_ = this->create_subscription<std_msgs::msg::Float32>(
        "pc2depthimg/ymin", qos_tl, std::bind(&BagReader::yminCb, this, std::placeholders::_1));
  sub_zmax_ = this->create_subscription<std_msgs::msg::Float32>(
        "pc2depthimg/zmax", qos_tl, std::bind(&BagReader::zmaxCb, this, std::placeholders::_1));
  sub_zmin_ = this->create_subscription<std_msgs::msg::Float32>(
        "pc2depthimg/zmin", qos_tl, std::bind(&BagReader::zminCb, this, std::placeholders::_1));
  selected_cloud_.reset(new pcl::PointCloud<PointType>());
}

void BagReader::bagPauseCb(const std_msgs::msg::Bool::SharedPtr msg){
  pause_mapping_ = msg->data;
}

void BagReader::operationCommandCb(const std_msgs::msg::String::SharedPtr msg){
  operation_command_ = msg->data;
  RCLCPP_INFO(this->get_logger(), "Received operation command: %s", msg->data.c_str());
  if(msg->data == "next_frame"){
    next_frame_ = true;
  }
  else if(msg->data == "export_current_selection"){
    export_current_selection_ = true;
  }
  else if(msg->data == "select_all"){
    select_all_ = true;
  }
  else if(msg->data == "clear_selection"){
    clear_selection_ = true;
  }
}

void BagReader::selectedPointsCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
  selected_cloud_->clear();
  pcl::fromROSMsg(*msg, *selected_cloud_);
  selection_dirty_ = true;
  RCLCPP_INFO(this->get_logger(), "Received selected points: %lu", selected_cloud_->points.size());
}

void BagReader::removedPointsCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
  pcl::PointCloud<PointType>::Ptr remove_cloud(new pcl::PointCloud<PointType>());
  pcl::fromROSMsg(*msg, *remove_cloud);
  if (!remove_cloud->points.empty()) {
    pending_removals_.emplace_back(remove_cloud, msg->header.frame_id);
    RCLCPP_INFO(this->get_logger(), "Received points to remove: %lu", remove_cloud->points.size());
  }
}

void BagReader::removalCommandCb(const std_msgs::msg::String::SharedPtr msg){
  if (msg->data == "undo") {
    ++undo_remove_count_;
    RCLCPP_INFO(this->get_logger(), "Received point_cloud_removal command: undo");
  }
}

void BagReader::xmaxCb(const std_msgs::msg::Float32::SharedPtr msg){ xmax_ = msg->data; ip_->xmax_ = xmax_; ip_->publishProjectedPointClouds(); }
void BagReader::xminCb(const std_msgs::msg::Float32::SharedPtr msg){ xmin_ = msg->data; ip_->xmin_ = xmin_; ip_->publishProjectedPointClouds(); }
void BagReader::ymaxCb(const std_msgs::msg::Float32::SharedPtr msg){ ymax_ = msg->data; ip_->ymax_ = ymax_; ip_->publishProjectedPointClouds(); }
void BagReader::yminCb(const std_msgs::msg::Float32::SharedPtr msg){ ymin_ = msg->data; ip_->ymin_ = ymin_; ip_->publishProjectedPointClouds(); }
void BagReader::zmaxCb(const std_msgs::msg::Float32::SharedPtr msg){ zmax_ = msg->data; ip_->zmax_ = zmax_; ip_->publishProjectedPointClouds(); }
void BagReader::zminCb(const std_msgs::msg::Float32::SharedPtr msg){ zmin_ = msg->data; ip_->zmin_ = zmin_; ip_->publishProjectedPointClouds(); }

void BagReader::initPointCloudPublishers(const std::map<std::string, std::string>& lidar_topic_map){
  for (const auto& [lidar_name, topic_name] : lidar_topic_map) {
    raw_point_cloud_pub_map_[lidar_name] =
        this->create_publisher<sensor_msgs::msg::PointCloud2>(topic_name, 1);
    RCLCPP_INFO(this->get_logger(), "BagReader publishing lidar [%s] on topic: %s",
                lidar_name.c_str(), topic_name.c_str());
  }
}

int main(int argc, char** argv) {

  rclcpp::init(argc, argv);

  Channel<ProjectionOut> projection_out_channel(true);
  auto IP = std::make_shared<ImageProjectionTool>("lego_loam_ip", projection_out_channel);
  IP->cloud_handler_timer_->cancel();
  Channel<AssociationOut> association_out_channel(false);
  //auto FA = std::make_shared<FeatureAssociation>("lego_loam_fa", projection_out_channel, association_out_channel);
  //auto MO = std::make_shared<MapOptimization>("lego_loam_mo", association_out_channel);
  auto BR = std::make_shared<BagReader>(IP);
  //auto IPGE = std::make_shared<InteractivePoseGraphEditor>("interactive_pose_graph_editor", MO);
  IP->tfInitial();

  const auto& lidar_topic_map = IP->getLidarTopicMap();
  BR->initPointCloudPublishers(lidar_topic_map);

  std::map<std::string, std::string> topic_to_lidar_map;
  for (const auto& [lidar_name, topic_name] : lidar_topic_map) {
    topic_to_lidar_map[topic_name] = lidar_name;
    if (!topic_name.empty() && topic_name.front() != '/') {
      topic_to_lidar_map["/" + topic_name] = lidar_name;
    }
  }
  
  rosbag2_storage::StorageOptions storage_options{};
  storage_options.uri = BR->getBagFilePath();
  storage_options.storage_id = BR->bag_format_;

  rosbag2_cpp::ConverterOptions converter_options{};
  converter_options.input_serialization_format = "cdr";
  converter_options.output_serialization_format = "cdr";

  rosbag2_cpp::readers::SequentialReader reader;
  reader.open(storage_options, converter_options);

  //@calculate clock
  double last_wall_time = 0.0;
  double last_global_map_pub_time = 0.0;
  double last_frame_number_print_time = 0.0;
  bool got_first_odom = false;
  struct timeval start, inloop, end;
  gettimeofday(&start, NULL);
  int cycle_cnt = 0;
  last_global_map_pub_time = start.tv_sec + double(start.tv_usec) / 1e6;
  std::set<std::string> received_lidars_in_cycle;
  
  //@ create depth image folder
  std::string mapping_dir_string;
  auto env_p = std::getenv("DDDMR_MAPPING_DIR");
  if ( env_p == NULL ) {
    mapping_dir_string = std::string("/tmp/") + currentDateTime();
    std::filesystem::create_directory(mapping_dir_string);
    BR->writeLog("Create dir: " + mapping_dir_string);
  } else {
    mapping_dir_string = std::string( env_p ) + currentDateTime();
    std::filesystem::create_directory(mapping_dir_string);
    BR->writeLog("Create dir: " + mapping_dir_string);
  }
  IP->mapping_dir_string_ = mapping_dir_string;
  *IP->selected_cloud_ = *BR->selected_cloud_;

  while (rclcpp::ok() && reader.has_next())
  {
    
    if(BR->pause_mapping_){
      rclcpp::spin_some(BR);
      IP->xmax_ = BR->xmax_;
      IP->xmin_ = BR->xmin_;
      IP->ymax_ = BR->ymax_;
      IP->ymin_ = BR->ymin_;
      IP->zmax_ = BR->zmax_;
      IP->zmin_ = BR->zmin_;
      if(BR->select_all_){
        IP->selectAllFilteredPoints();
        *BR->selected_cloud_ = *IP->selected_cloud_;
        BR->select_all_ = false;
        BR->selection_dirty_ = true;
      }
      if(!BR->pending_removals_.empty()){
        *IP->selected_cloud_ = *BR->selected_cloud_;
        while(!BR->pending_removals_.empty()){
          auto removal = BR->pending_removals_.front();
          BR->pending_removals_.pop_front();
          IP->removeSelectedPoints(removal.first, removal.second);
        }
        *BR->selected_cloud_ = *IP->selected_cloud_;
        BR->selection_dirty_ = true;
      }
      if(BR->undo_remove_count_ > 0){
        while(BR->undo_remove_count_ > 0){
          --BR->undo_remove_count_;
          if(IP->undoLastRemoval()){
            *BR->selected_cloud_ = *IP->selected_cloud_;
            BR->selection_dirty_ = true;
          }
        }
      }
      if(BR->clear_selection_){
        BR->selected_cloud_->clear();
        BR->pending_removals_.clear();
        BR->undo_remove_count_ = 0;
        IP->clearSelectedProjection();
        BR->clear_selection_ = false;
        BR->selection_dirty_ = false;
      }
      if(BR->selection_dirty_){
        *IP->selected_cloud_ = *BR->selected_cloud_;
        IP->projectImageBySelection();
        BR->selection_dirty_ = false;
      }
      if(BR->export_current_selection_){
        IP->exportProjectedImages();
        BR->export_current_selection_ = false;
      }
      //rclcpp::spin_some(IPGE);
      if(BR->next_frame_){
        BR->pause_mapping_ = false;
      }
      continue;
    }

    // serialized data
    auto serialized_message = reader.read_next();
    rclcpp::SerializedMessage extracted_serialized_msg(*serialized_message->serialized_data);
    auto topic = serialized_message->topic_name;

    if (topic == BR->getOdometryTopic())
    {
      nav_msgs::msg::Odometry msg;
      auto serializer = rclcpp::Serialization<nav_msgs::msg::Odometry>();
      serializer.deserialize_message(&extracted_serialized_msg, &msg);
      nav_msgs::msg::Odometry::SharedPtr odom;
      odom = std::make_shared<nav_msgs::msg::Odometry>();
      *odom = msg;
      //FA->odomHandler(odom);
      if(!got_first_odom){
        BR->first_odom_stamp_ = msg.header.stamp;
        BR->current_odom_stamp_ = msg.header.stamp;
        got_first_odom = true;
      }
      else{
        BR->current_odom_stamp_ = msg.header.stamp;
      }
    }

    auto lidar_it = topic_to_lidar_map.find(topic);
    if (lidar_it != topic_to_lidar_map.end())
    {
      const std::string& lidar_name = lidar_it->second;
      sensor_msgs::msg::PointCloud2 msg;
      auto zero_time_stamp = msg.header.stamp;
      auto serializer = rclcpp::Serialization<sensor_msgs::msg::PointCloud2>();
      serializer.deserialize_message(&extracted_serialized_msg, &msg);
      sensor_msgs::msg::PointCloud2::SharedPtr laserCloudMsg;
      laserCloudMsg = std::make_shared<sensor_msgs::msg::PointCloud2>();
      *laserCloudMsg = msg;
      msg.header.stamp = zero_time_stamp;
      auto pub_it = BR->raw_point_cloud_pub_map_.find(lidar_name);
      if (pub_it != BR->raw_point_cloud_pub_map_.end()) {
        pub_it->second->publish(msg);
      }

      IP->cloudCallback(laserCloudMsg, lidar_name);
      received_lidars_in_cycle.insert(lidar_name);

      if (received_lidars_in_cycle.size() < lidar_topic_map.size()) {
        continue;
      }
      received_lidars_in_cycle.clear();

      cycle_cnt++;
      IP->xmax_ = BR->xmax_;
      IP->xmin_ = BR->xmin_;
      IP->ymax_ = BR->ymax_;
      IP->ymin_ = BR->ymin_;
      IP->zmax_ = BR->zmax_;
      IP->zmin_ = BR->zmin_;
      while (!IP->allEssentialTFReady() && rclcpp::ok()) {
        rclcpp::spin_some(IP);
        rclcpp::spin_some(BR);
      }
      IP->cloudHandler();
      if (!BR->selected_cloud_->points.empty()) {
        BR->selection_dirty_ = true;
      }
    }
    //@ calculate bag time and wall ime
    double bag_time_diff = (BR->current_odom_stamp_ - BR->first_odom_stamp_).seconds();
    gettimeofday(&end, NULL);
    double start_t, end_t;
    start_t = start.tv_sec + double(start.tv_usec) / 1e6;
    end_t = end.tv_sec + double(end.tv_usec) / 1e6;
    double wall_time_diff = end_t - start_t;
    double processing_speed = bag_time_diff/wall_time_diff;
    if(wall_time_diff - last_wall_time > 5.0){
      BR->writeLog("Processing Speed: " + std::to_string(processing_speed));
      last_wall_time = wall_time_diff;
    }
    if(wall_time_diff - last_frame_number_print_time > 1.0){
      BR->writeLog("Processing Frame Number: " + std::to_string(cycle_cnt));
      last_frame_number_print_time = wall_time_diff;
    }
    rclcpp::spin_some(BR);  
    if(BR->next_frame_){
      BR->pause_mapping_ = true;
      BR->next_frame_ = false;
    }
  }
  rclcpp::shutdown();

  return 0;
}


