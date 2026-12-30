#include "pc2depthimg_panel/pc2depthimg_panel.h"

#include "rviz_common/properties/property_tree_widget.hpp"
#include "rviz_common/interaction/selection_manager.hpp"
#include "rviz_common/visualization_manager.hpp"

namespace pc2depthimg_panel
{

Pc2DepthImgPanel::Pc2DepthImgPanel(QWidget *parent) : rviz_common::Panel(parent)
{  
  //@---------- operation button
  QGroupBox *operation_groupBox = new QGroupBox(tr("PC to Depth Image Panel"));
  pause_btn_ = new QPushButton(this);
  pause_btn_->setText("Pause");
  connect(pause_btn_, SIGNAL(clicked()), this, SLOT(pause()));

  resume_btn_ = new QPushButton(this);
  resume_btn_->setText("Resume");
  connect(resume_btn_, SIGNAL(clicked()), this, SLOT(resume()));

  next_frame_btn_ = new QPushButton(this);
  next_frame_btn_->setText("Next Frame");
  connect(next_frame_btn_, SIGNAL(clicked()), this, SLOT(nextFrame()));

  export_selection_btn_ = new QPushButton(this);
  export_selection_btn_->setText("Export Current Selection");
  connect(export_selection_btn_, SIGNAL(clicked()), this, SLOT(exportCurrentSelection()));

  select_all_btn_ = new QPushButton(this);
  select_all_btn_->setText("Select All");
  connect(select_all_btn_, SIGNAL(clicked()), this, SLOT(selectAll()));

  clear_selection_btn_ = new QPushButton(this);
  clear_selection_btn_->setText("Clear Selection");
  connect(clear_selection_btn_, SIGNAL(clicked()), this, SLOT(clearSelection()));

  //addWidget(*Widget, row, column, rowspan, colspan)
  QGridLayout *pause_resume_grid_layout = new QGridLayout;
  pause_resume_grid_layout->addWidget(pause_btn_, 0, 0, 1, 1);
  pause_resume_grid_layout->addWidget(resume_btn_, 0, 1, 1, 1);
  pause_resume_grid_layout->addWidget(next_frame_btn_, 0, 2, 1, 1);
  pause_resume_grid_layout->addWidget(export_selection_btn_, 1, 0, 1, 1);
  pause_resume_grid_layout->addWidget(select_all_btn_, 1, 1, 1, 1);
  pause_resume_grid_layout->addWidget(clear_selection_btn_, 1, 2, 1, 1);
  operation_groupBox->setLayout(pause_resume_grid_layout);

  //@---------- Bounding Box Sliders
  QGroupBox *bbox_groupBox = new QGroupBox(tr("Bounding Box Filter (m)"));
  QGridLayout *bbox_grid_layout = new QGridLayout;

  QLabel *resolution_label = new QLabel(tr("Resolution:"), this);
  bbox_resolution_spin_ = new QDoubleSpinBox(this);
  bbox_resolution_spin_->setRange(0.001, 10.0);
  bbox_resolution_spin_->setValue(bbox_resolution_);
  bbox_resolution_spin_->setSingleStep(0.05);
  bbox_resolution_spin_->setDecimals(3);
  connect(bbox_resolution_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
          this, &Pc2DepthImgPanel::setBboxResolution);
  bbox_grid_layout->addWidget(resolution_label, 0, 0, 1, 1);
  bbox_grid_layout->addWidget(bbox_resolution_spin_, 0, 1, 1, 2);

  const int init_min = static_cast<int>(std::round(-50.0 / bbox_resolution_));
  const int init_max = static_cast<int>(std::round(50.0 / bbox_resolution_));

  auto createSliderRow = [&](int row, const QString& label_text, QSlider*& slider, QLabel*& val_label,
                             int min_val, int max_val, int init_val, void (Pc2DepthImgPanel::*slot)()) {
    QLabel *name_label = new QLabel(label_text, this);
    slider = new QSlider(Qt::Horizontal, this);
    slider->setFocusPolicy(Qt::StrongFocus);
    slider->setMinimum(min_val);
    slider->setMaximum(max_val);
    slider->setValue(init_val);
    slider->setTickPosition(QSlider::TicksBelow);
    slider->setTickInterval(std::max(1, (max_val - min_val) / 100));
    slider->setSingleStep(1);
    connect(slider, &QSlider::valueChanged, this, slot);
    val_label = new QLabel(this);
    val_label->setText(QString::number(slider->value() * bbox_resolution_, 'f', decimalsForResolution(bbox_resolution_)));
    bbox_grid_layout->addWidget(name_label, row, 0, 1, 1);
    bbox_grid_layout->addWidget(slider, row, 1, 1, 1);
    bbox_grid_layout->addWidget(val_label, row, 2, 1, 1);
  };

  createSliderRow(1, tr("xmax:"), xmax_slider_, xmax_value_, init_min, init_max, init_max, &Pc2DepthImgPanel::setXmaxValue);
  createSliderRow(2, tr("xmin:"), xmin_slider_, xmin_value_, init_min, init_max, init_min, &Pc2DepthImgPanel::setXminValue);
  createSliderRow(3, tr("ymax:"), ymax_slider_, ymax_value_, init_min, init_max, init_max, &Pc2DepthImgPanel::setYmaxValue);
  createSliderRow(4, tr("ymin:"), ymin_slider_, ymin_value_, init_min, init_max, init_min, &Pc2DepthImgPanel::setYminValue);
  createSliderRow(5, tr("zmax:"), zmax_slider_, zmax_value_, init_min, init_max, init_max, &Pc2DepthImgPanel::setZmaxValue);
  createSliderRow(6, tr("zmin:"), zmin_slider_, zmin_value_, init_min, init_max, init_min, &Pc2DepthImgPanel::setZminValue);

  bbox_groupBox->setLayout(bbox_grid_layout);
  
  //@ add everything to layout
  auto layout = new QVBoxLayout();
  layout->setContentsMargins(0, 0, 0, 0);
  layout->addWidget(operation_groupBox);
  layout->addWidget(bbox_groupBox);
  setLayout(layout);
}

void Pc2DepthImgPanel::onInitialize()
{
  //@ ros stuff can only be placed here instead of in constructor
  auto raw_node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  pause_resume_pub_ = raw_node->create_publisher<std_msgs::msg::Bool>("lego_loam_bag_pause", 1);
  operation_command_pub_ = raw_node->create_publisher<std_msgs::msg::String>("operation_command_msg", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  selection_panel_command_pub_ = raw_node->create_publisher<std_msgs::msg::String>("point_cloud_selection/panel_command", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  xmax_pub_ = raw_node->create_publisher<std_msgs::msg::Float32>("pc2depthimg/xmax", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  xmin_pub_ = raw_node->create_publisher<std_msgs::msg::Float32>("pc2depthimg/xmin", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  ymax_pub_ = raw_node->create_publisher<std_msgs::msg::Float32>("pc2depthimg/ymax", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  ymin_pub_ = raw_node->create_publisher<std_msgs::msg::Float32>("pc2depthimg/ymin", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  zmax_pub_ = raw_node->create_publisher<std_msgs::msg::Float32>("pc2depthimg/zmax", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  zmin_pub_ = raw_node->create_publisher<std_msgs::msg::Float32>("pc2depthimg/zmin", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  clock_ = raw_node->get_clock();

}

void Pc2DepthImgPanel::pubOperationCommand(std::string m_string){
  std_msgs::msg::String tmp_str;
  tmp_str.data = m_string;
  operation_command_pub_->publish(tmp_str);
}


void Pc2DepthImgPanel::pause(){
  std_msgs::msg::Bool tmp_bool;
  tmp_bool.data = true;
  pause_resume_pub_->publish(tmp_bool);
}

void Pc2DepthImgPanel::resume(){
  std_msgs::msg::Bool tmp_bool;
  tmp_bool.data = false;
  pause_resume_pub_->publish(tmp_bool);
}

void Pc2DepthImgPanel::nextFrame(){
  pubOperationCommand("next_frame");
}

void Pc2DepthImgPanel::exportCurrentSelection(){
  pubOperationCommand("export_current_selection");
}

void Pc2DepthImgPanel::selectAll(){
  pubOperationCommand("select_all");
}

void Pc2DepthImgPanel::clearSelection(){
  std_msgs::msg::String tmp_str;
  tmp_str.data = "clear";
  selection_panel_command_pub_->publish(tmp_str);
  pubOperationCommand("clear_selection");
}

int Pc2DepthImgPanel::decimalsForResolution(double resolution) const {
  if (std::fabs(resolution * 100.0 - std::round(resolution * 100.0)) > 1e-4) {
    return 3;
  }
  if (std::fabs(resolution * 10.0 - std::round(resolution * 10.0)) > 1e-4) {
    return 2;
  }
  return 1;
}

void Pc2DepthImgPanel::updateSliderRangeAndValue(
    QSlider *slider, QLabel *val_label, double &current_meters,
    const rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr &pub) {
  const int slider_min = static_cast<int>(std::round(-50.0 / bbox_resolution_));
  const int slider_max = static_cast<int>(std::round(50.0 / bbox_resolution_));
  const int new_val = std::clamp(
      static_cast<int>(std::round(current_meters / bbox_resolution_)),
      slider_min, slider_max);

  {
    const QSignalBlocker blocker(slider);
    slider->setMinimum(slider_min);
    slider->setMaximum(slider_max);
    slider->setTickInterval(std::max(1, (slider_max - slider_min) / 100));
    slider->setSingleStep(1);
    slider->setValue(new_val);
  }

  const double snapped_meters = new_val * bbox_resolution_;
  const bool changed = std::fabs(snapped_meters - current_meters) > 1e-6;
  current_meters = snapped_meters;
  val_label->setText(QString::number(current_meters, 'f', decimalsForResolution(bbox_resolution_)));

  if (changed && pub) {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(current_meters);
    pub->publish(msg);
  }
}

void Pc2DepthImgPanel::setBboxResolution(double resolution) {
  if (resolution <= 0.0) {
    return;
  }
  bbox_resolution_ = resolution;
  updateSliderRangeAndValue(xmax_slider_, xmax_value_, xmax_m_, xmax_pub_);
  updateSliderRangeAndValue(xmin_slider_, xmin_value_, xmin_m_, xmin_pub_);
  updateSliderRangeAndValue(ymax_slider_, ymax_value_, ymax_m_, ymax_pub_);
  updateSliderRangeAndValue(ymin_slider_, ymin_value_, ymin_m_, ymin_pub_);
  updateSliderRangeAndValue(zmax_slider_, zmax_value_, zmax_m_, zmax_pub_);
  updateSliderRangeAndValue(zmin_slider_, zmin_value_, zmin_m_, zmin_pub_);
}

void Pc2DepthImgPanel::setXmaxValue(){
  xmax_m_ = xmax_slider_->value() * bbox_resolution_;
  xmax_value_->setText(QString::number(xmax_m_, 'f', decimalsForResolution(bbox_resolution_)));
  if (xmax_pub_) {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(xmax_m_);
    xmax_pub_->publish(msg);
  }
}

void Pc2DepthImgPanel::setXminValue(){
  xmin_m_ = xmin_slider_->value() * bbox_resolution_;
  xmin_value_->setText(QString::number(xmin_m_, 'f', decimalsForResolution(bbox_resolution_)));
  if (xmin_pub_) {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(xmin_m_);
    xmin_pub_->publish(msg);
  }
}

void Pc2DepthImgPanel::setYmaxValue(){
  ymax_m_ = ymax_slider_->value() * bbox_resolution_;
  ymax_value_->setText(QString::number(ymax_m_, 'f', decimalsForResolution(bbox_resolution_)));
  if (ymax_pub_) {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(ymax_m_);
    ymax_pub_->publish(msg);
  }
}

void Pc2DepthImgPanel::setYminValue(){
  ymin_m_ = ymin_slider_->value() * bbox_resolution_;
  ymin_value_->setText(QString::number(ymin_m_, 'f', decimalsForResolution(bbox_resolution_)));
  if (ymin_pub_) {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(ymin_m_);
    ymin_pub_->publish(msg);
  }
}

void Pc2DepthImgPanel::setZmaxValue(){
  zmax_m_ = zmax_slider_->value() * bbox_resolution_;
  zmax_value_->setText(QString::number(zmax_m_, 'f', decimalsForResolution(bbox_resolution_)));
  if (zmax_pub_) {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(zmax_m_);
    zmax_pub_->publish(msg);
  }
}

void Pc2DepthImgPanel::setZminValue(){
  zmin_m_ = zmin_slider_->value() * bbox_resolution_;
  zmin_value_->setText(QString::number(zmin_m_, 'f', decimalsForResolution(bbox_resolution_)));
  if (zmin_pub_) {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(zmin_m_);
    zmin_pub_->publish(msg);
  }
}


}  // namespace pc2depthimg_panel


#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(pc2depthimg_panel::Pc2DepthImgPanel, rviz_common::Panel)
