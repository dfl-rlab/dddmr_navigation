/*
 * Copyright (c) 2008, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include "dddmr_rviz_default_plugins/tools/point_cloud_removal/point_cloud_removal_tool.hpp"

#include <QKeyEvent>  // NOLINT cpplint cannot handle include order

#include "dddmr_rviz_default_plugins/tools/move/move_tool.hpp"

#include "rviz_common/interaction/selection_manager.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/render_panel.hpp"
#include "rviz_common/viewport_mouse_event.hpp"

namespace dddmr_rviz_default_plugins
{
namespace tools
{

PointCloudRemovalTool::PointCloudRemovalTool()
: Tool(),
  move_tool_(new MoveTool()),
  selecting_(false),
  sel_start_x_(0),
  sel_start_y_(0),
  moving_(false)
{
  shortcut_key_ = 'r';
  access_all_keys_ = true;
}

PointCloudRemovalTool::~PointCloudRemovalTool()
{
  delete move_tool_;
}

void PointCloudRemovalTool::onInitialize()
{
  move_tool_->initialize(context_);
  rclcpp::Node::SharedPtr raw_node = context_->getRosNodeAbstraction().lock()->get_raw_node();
  removed_points_pub_ = raw_node->create_publisher<sensor_msgs::msg::PointCloud2>(
    "point_cloud_removal/removed_points",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  removal_command_pub_ = raw_node->create_publisher<std_msgs::msg::String>(
    "point_cloud_removal/command",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
}

void PointCloudRemovalTool::activate()
{
  setStatus("Click and drag to remove points from the current selection. Hold Alt to move camera. Press Z to undo.");
  context_->getSelectionManager()->setTextureSize(512);
  selecting_ = false;
  moving_ = false;
}

void PointCloudRemovalTool::deactivate()
{
  context_->getSelectionManager()->removeHighlight();
}

void PointCloudRemovalTool::update(float wall_dt, float ros_dt)
{
  (void) wall_dt;
  (void) ros_dt;
  auto sel_manager = context_->getSelectionManager();

  if (!selecting_) {
    sel_manager->removeHighlight();
  }
}

int PointCloudRemovalTool::processMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  auto sel_manager = context_->getSelectionManager();

  int flags = 0;

  if (event.alt()) {
    moving_ = true;
    selecting_ = false;
  } else {
    moving_ = false;

    if (event.leftDown()) {
      selecting_ = true;
      sel_start_x_ = event.x;
      sel_start_y_ = event.y;
    }
  }

  if (selecting_) {
    sel_manager->highlight(
      event.panel->getRenderWindow(),
      sel_start_x_,
      sel_start_y_,
      event.x,
      event.y);

    if (event.leftUp()) {
      sel_manager->select(
        event.panel->getRenderWindow(),
        sel_start_x_,
        sel_start_y_,
        event.x,
        event.y,
        rviz_common::interaction::SelectionManager::Replace);

      selecting_ = false;
      publishSelected();

      sel_manager->select(
        event.panel->getRenderWindow(),
        sel_start_x_,
        sel_start_y_,
        event.x,
        event.y,
        rviz_common::interaction::SelectionManager::Remove);
    }

    flags |= Render;
  } else if (moving_) {
    sel_manager->removeHighlight();

    flags = move_tool_->processMouseEvent(event);

    if (event.type == QEvent::MouseButtonRelease) {
      moving_ = false;
    }
  } else {
    sel_manager->highlight(
      event.panel->getRenderWindow(),
      event.x,
      event.y,
      event.x,
      event.y);
  }

  return flags;
}

void PointCloudRemovalTool::publishSelected()
{
  auto sel_manager = context_->getSelectionManager();
  rviz_common::properties::PropertyTreeModel * model = sel_manager->getPropertyModel();

  pcl::PointCloud<pcl::PointXYZ> removed_points_pcl;
  int num_points = model->rowCount();

  for (int i = 0; i < num_points; ++i) {
    QModelIndex child_index = model->index(i, 0);
    rviz_common::properties::Property * child = model->getProp(child_index);
    if (!child || child->numChildren() < 1) {
      continue;
    }
    auto * subchild = dynamic_cast<rviz_common::properties::VectorProperty *>(child->childAt(0));
    if (!subchild) {
      continue;
    }
    if (child->getNameStd().find("cloud") != std::string::npos) {
      Ogre::Vector3 vec = subchild->getVector();
      pcl::PointXYZ pt;
      pt.x = vec.x;
      pt.y = vec.y;
      pt.z = vec.z;
      removed_points_pcl.push_back(pt);
    }
  }

  if (removed_points_pcl.points.empty()) {
    return;
  }

  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(removed_points_pcl, output);
  output.header.frame_id = context_->getFixedFrame().toStdString();
  removed_points_pub_->publish(output);
  RCLCPP_INFO(
    rclcpp::get_logger("PointCloudRemovalTool"),
    "Publish removal cloud with size: %zu", removed_points_pcl.points.size());
}

int PointCloudRemovalTool::processKeyEvent(QKeyEvent * event, rviz_common::RenderPanel * panel)
{
  (void) panel;
  auto sel_manager = context_->getSelectionManager();

  if (event->key() == Qt::Key_F) {
    sel_manager->focusOnSelection();
  }

  if (event->key() == Qt::Key_Z) {
    std_msgs::msg::String cmd;
    cmd.data = "undo";
    removal_command_pub_->publish(cmd);
    RCLCPP_INFO(rclcpp::get_logger("PointCloudRemovalTool"), "Requested undo of last point removal.");
  }

  return Render;
}

}  // namespace tools
}  // namespace dddmr_rviz_default_plugins

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(dddmr_rviz_default_plugins::tools::PointCloudRemovalTool, rviz_common::Tool)
