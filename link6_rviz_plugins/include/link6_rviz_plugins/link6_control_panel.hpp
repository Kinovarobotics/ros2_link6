// Copyright (c) 2026 Kinova inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QStackedWidget>
#include <QTimer>

#include <array>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <control_msgs/action/gripper_command.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <kortex3_hardware/msg/base_feedback.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace link6_rviz_plugins
{

/**
 * RViz panel to operate a Link6 arm running the low-level driver.
 *
 * The panel owns a ROS node that is spun from a Qt timer, so all ROS callbacks
 * run in the GUI thread. All arm motion is "hold to move": it stops when the
 * button is released.
 */
class Link6ControlPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit Link6ControlPanel(QWidget * parent = nullptr);
  ~Link6ControlPanel() override;

private:
  static constexpr std::size_t kJoints = 6;
  using Trigger = std_srvs::srv::Trigger;
  using SwitchController = controller_manager_msgs::srv::SwitchController;
  using ListControllers = controller_manager_msgs::srv::ListControllers;
  using GripperCommand = control_msgs::action::GripperCommand;

  enum class Motion { NONE, TRAJECTORY, VELOCITY, TWIST };

  void buildUi();
  void createRosInterfaces();
  QPushButton * makeButton(const QString & text, const QString & name);
  QPushButton * makeJogButton(const QString & text, const QString & name, Motion type, std::size_t axis,
                              double direction);

  void updateWidgets();
  void requestControllers();
  void onRobotDescription(const std_msgs::msg::String & msg);

  void callTrigger(const rclcpp::Client<Trigger>::SharedPtr & client, const QString & label);
  void switchControllers(const std::vector<std::string> & activate, const std::vector<std::string> & deactivate,
                         std::function<void()> on_success = nullptr);
  void powerOff();
  void sendGripperGoal(double position);

  void startMotion(Motion type, QPushButton * button, std::size_t axis = 0, double direction = 0.0);
  void continueMotion();
  void stopMotion();
  void publishTrajectory(const std::array<double, kJoints> & target, double duration);

  bool feedbackFresh() const;
  bool armOperational() const;
  bool enablingSatisfied() const;
  std::string activeMotionController() const;
  std::vector<std::string> activeMotionControllers() const;
  void setBusy(const QString & what, std::chrono::seconds timeout);
  void clearBusy(const QString & result);

  // --- ROS ---
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  rclcpp::Subscription<kortex3_hardware::msg::BaseFeedback>::SharedPtr feedback_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;
  rclcpp::Client<Trigger>::SharedPtr activate_robot_client_, deactivate_robot_client_;
  rclcpp::Client<Trigger>::SharedPtr clear_faults_client_, exit_recovery_client_;
  rclcpp::Client<ListControllers>::SharedPtr list_client_;
  rclcpp::Client<SwitchController>::SharedPtr switch_client_;
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_client_;

  // --- State ---
  kortex3_hardware::msg::BaseFeedback feedback_;
  std::chrono::steady_clock::time_point feedback_time_{};
  bool feedback_received_ = false;
  std::map<std::string, double> joint_positions_;
  std::map<std::string, std::string> controllers_;  ///< name -> state
  std::string gripper_joint_;
  std::map<std::string, std::pair<double, double>> joint_limits_;
  bool list_pending_ = false;
  std::chrono::steady_clock::time_point list_time_{};
  bool busy_ = false;
  std::chrono::steady_clock::time_point busy_deadline_{};
  bool targets_initialized_ = false;

  Motion motion_ = Motion::NONE;
  QPushButton * motion_button_ = nullptr;
  std::size_t motion_axis_ = 0;
  double motion_direction_ = 0.0;

  // --- Widgets ---
  QTimer * spin_timer_;
  QTimer * ui_timer_;
  QTimer * motion_timer_ = nullptr;
  QLabel * state_label_;
  QLabel * mode_label_;
  QLabel * enabling_label_;
  QLabel * message_label_;
  QPushButton * power_on_button_;
  QPushButton * power_off_button_;
  QPushButton * clear_faults_button_;
  QPushButton * exit_recovery_button_;
  QLabel * controller_label_;
  QComboBox * controller_combo_;
  QPushButton * activate_button_;
  QPushButton * deactivate_button_;
  QStackedWidget * motion_stack_;
  std::array<QDoubleSpinBox *, kJoints> target_spins_;
  std::array<QLabel *, kJoints> position_labels_;
  QPushButton * copy_button_;
  QPushButton * move_button_;
  QDoubleSpinBox * joint_speed_spin_;
  QDoubleSpinBox * jog_speed_spin_;
  QDoubleSpinBox * linear_speed_spin_;
  QDoubleSpinBox * angular_speed_spin_;
  std::vector<QPushButton *> jog_buttons_;
  QGroupBox * gripper_group_;
  QLabel * gripper_label_;
  QSlider * gripper_slider_;
  QPushButton * gripper_open_button_;
  QPushButton * gripper_close_button_;
  QPushButton * gripper_send_button_;
  QPushButton * gripper_activate_button_;
};

}  // namespace link6_rviz_plugins
