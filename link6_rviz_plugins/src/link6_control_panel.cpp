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

#include "link6_rviz_plugins/link6_control_panel.hpp"

#include <QApplication>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QScrollArea>
#include <QScrollBar>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>
#include <urdf/model.h>

namespace link6_rviz_plugins
{
namespace
{
using Feedback = kortex3_hardware::msg::BaseFeedback;
using namespace std::chrono_literals;

const std::array<const char *, 3> kMotionControllers = {
  "joint_trajectory_controller", "joint_velocity_controller", "twist_controller"};
constexpr const char * kGripperController = "robotiq_gripper_controller";

std::string jointName(std::size_t i) { return "joint_" + std::to_string(i + 1); }

/// Strips the Kortex enum prefix, e.g. ARMSTATE_IDLE -> IDLE.
QString shortName(const std::string & name, const std::string & prefix)
{
  return QString::fromStdString(name.rfind(prefix, 0) == 0 ? name.substr(prefix.size()) : name);
}

QDoubleSpinBox * makeSpin(double min, double max, double value, double step, const QString & suffix)
{
  auto * spin = new QDoubleSpinBox();
  spin->setRange(min, max);
  spin->setDecimals(3);
  spin->setSingleStep(step);
  spin->setValue(value);
  spin->setSuffix(suffix);
  return spin;
}
}  // namespace

Link6ControlPanel::Link6ControlPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  buildUi();
  createRosInterfaces();

  spin_timer_ = new QTimer(this);
  connect(spin_timer_, &QTimer::timeout, this, [this]() {
    if (rclcpp::ok()) {
      executor_->spin_some(10ms);
    }
  });
  spin_timer_->start(20);

  ui_timer_ = new QTimer(this);
  connect(ui_timer_, &QTimer::timeout, this, [this]() {
    requestControllers();
    updateWidgets();
  });
  ui_timer_->start(100);

  motion_timer_ = new QTimer(this);
  connect(motion_timer_, &QTimer::timeout, this, [this]() { continueMotion(); });

  updateWidgets();
}

Link6ControlPanel::~Link6ControlPanel()
{
  stopMotion();
}

QPushButton * Link6ControlPanel::makeButton(const QString & text, const QString & name)
{
  auto * button = new QPushButton(text);
  button->setObjectName(name);
  // No keyboard focus: a key press must never move the arm.
  button->setFocusPolicy(Qt::NoFocus);
  return button;
}

QPushButton * Link6ControlPanel::makeJogButton(const QString & text, const QString & name, Motion type,
                                               std::size_t axis, double direction)
{
  auto * button = makeButton(text, name);
  connect(button, &QPushButton::pressed, this,
          [this, button, type, axis, direction]() { startMotion(type, button, axis, direction); });
  connect(button, &QPushButton::released, this, [this]() { stopMotion(); });
  jog_buttons_.push_back(button);
  return button;
}

void Link6ControlPanel::buildUi()
{
  auto * content = new QWidget();
  auto * layout = new QVBoxLayout(content);

  // --- Status ---
  auto * status_group = new QGroupBox("Arm status");
  auto * status_layout = new QFormLayout(status_group);
  state_label_ = new QLabel();
  state_label_->setObjectName("state");
  mode_label_ = new QLabel();
  mode_label_->setObjectName("mode");
  enabling_label_ = new QLabel();
  enabling_label_->setObjectName("enabling");
  status_layout->addRow("Active state:", state_label_);
  status_layout->addRow("Operating mode:", mode_label_);
  status_layout->addRow("Enabling device:", enabling_label_);
  layout->addWidget(status_group);

  // --- Power and faults ---
  auto * power_group = new QGroupBox("Power and faults");
  auto * power_layout = new QGridLayout(power_group);
  power_on_button_ = makeButton("Power on", "power_on");
  power_off_button_ = makeButton("Power off", "power_off");
  clear_faults_button_ = makeButton("Clear faults", "clear_faults");
  exit_recovery_button_ = makeButton("Exit recovery", "exit_recovery");
  exit_recovery_button_->setToolTip("First hand guide the arm to a safe position and release the button.");
  power_layout->addWidget(power_on_button_, 0, 0);
  power_layout->addWidget(power_off_button_, 0, 1);
  power_layout->addWidget(clear_faults_button_, 1, 0);
  power_layout->addWidget(exit_recovery_button_, 1, 1);
  layout->addWidget(power_group);

  connect(power_on_button_, &QPushButton::clicked, this,
          [this]() { callTrigger(activate_robot_client_, "Power on"); });
  connect(power_off_button_, &QPushButton::clicked, this, [this]() { powerOff(); });
  connect(clear_faults_button_, &QPushButton::clicked, this,
          [this]() { callTrigger(clear_faults_client_, "Clear faults"); });
  connect(exit_recovery_button_, &QPushButton::clicked, this,
          [this]() { callTrigger(exit_recovery_client_, "Exit recovery"); });

  // --- Controllers ---
  auto * controller_group = new QGroupBox("Controller");
  auto * controller_layout = new QGridLayout(controller_group);
  controller_label_ = new QLabel();
  controller_label_->setObjectName("active_controller");
  controller_combo_ = new QComboBox();
  controller_combo_->setObjectName("controller_combo");
  for (const auto * name : kMotionControllers) {
    controller_combo_->addItem(name);
  }
  activate_button_ = makeButton("Activate", "activate");
  deactivate_button_ = makeButton("Deactivate all", "deactivate");
  controller_layout->addWidget(new QLabel("Running:"), 0, 0);
  controller_layout->addWidget(controller_label_, 0, 1, 1, 2);
  controller_layout->addWidget(controller_combo_, 1, 0, 1, 3);
  controller_layout->addWidget(activate_button_, 2, 0, 1, 2);
  controller_layout->addWidget(deactivate_button_, 2, 2);
  layout->addWidget(controller_group);

  connect(activate_button_, &QPushButton::clicked, this, [this]() {
    const auto wanted = controller_combo_->currentText().toStdString();
    auto others = activeMotionControllers();
    others.erase(std::remove(others.begin(), others.end(), wanted), others.end());
    switchControllers({wanted}, others);
  });
  connect(deactivate_button_, &QPushButton::clicked, this,
          [this]() { switchControllers({}, activeMotionControllers()); });

  // --- Motion, one page per controller ---
  auto * motion_group = new QGroupBox("Move the arm (hold a button to move)");
  auto * motion_layout = new QVBoxLayout(motion_group);
  motion_stack_ = new QStackedWidget();
  motion_stack_->setObjectName("motion_stack");
  motion_layout->addWidget(motion_stack_);
  layout->addWidget(motion_group);

  auto * none_page = new QLabel("Activate a controller to move the arm.");
  none_page->setWordWrap(true);
  motion_stack_->addWidget(none_page);

  auto * trajectory_page = new QWidget();
  auto * trajectory_layout = new QGridLayout(trajectory_page);
  trajectory_layout->addWidget(new QLabel("Joint"), 0, 0);
  trajectory_layout->addWidget(new QLabel("Current [rad]"), 0, 1);
  trajectory_layout->addWidget(new QLabel("Target [rad]"), 0, 2);
  for (std::size_t i = 0; i < kJoints; ++i) {
    position_labels_[i] = new QLabel("-");
    target_spins_[i] = makeSpin(-2.0 * M_PI, 2.0 * M_PI, 0.0, 0.05, "");
    target_spins_[i]->setObjectName(QString("target_%1").arg(i + 1));
    trajectory_layout->addWidget(new QLabel(QString::fromStdString(jointName(i))), i + 1, 0);
    trajectory_layout->addWidget(position_labels_[i], i + 1, 1);
    trajectory_layout->addWidget(target_spins_[i], i + 1, 2);
  }
  joint_speed_spin_ = makeSpin(0.01, 0.5, 0.1, 0.05, " rad/s");
  copy_button_ = makeButton("Copy current to target", "copy");
  move_button_ = makeButton("Hold to move to target", "move");
  trajectory_layout->addWidget(new QLabel("Max speed"), kJoints + 1, 0);
  trajectory_layout->addWidget(joint_speed_spin_, kJoints + 1, 1, 1, 2);
  trajectory_layout->addWidget(copy_button_, kJoints + 2, 0, 1, 3);
  trajectory_layout->addWidget(move_button_, kJoints + 3, 0, 1, 3);
  motion_stack_->addWidget(trajectory_page);

  connect(copy_button_, &QPushButton::clicked, this, [this]() { targets_initialized_ = false; });
  connect(move_button_, &QPushButton::pressed, this,
          [this]() { startMotion(Motion::TRAJECTORY, move_button_); });
  connect(move_button_, &QPushButton::released, this, [this]() { stopMotion(); });

  auto * velocity_page = new QWidget();
  auto * velocity_layout = new QGridLayout(velocity_page);
  jog_speed_spin_ = makeSpin(0.01, 0.5, 0.1, 0.05, " rad/s");
  velocity_layout->addWidget(new QLabel("Speed"), 0, 0);
  velocity_layout->addWidget(jog_speed_spin_, 0, 1, 1, 2);
  for (std::size_t i = 0; i < kJoints; ++i) {
    velocity_layout->addWidget(new QLabel(QString::fromStdString(jointName(i))), i + 1, 0);
    velocity_layout->addWidget(
      makeJogButton("-", QString("vel_minus_%1").arg(i + 1), Motion::VELOCITY, i, -1.0), i + 1, 1);
    velocity_layout->addWidget(
      makeJogButton("+", QString("vel_plus_%1").arg(i + 1), Motion::VELOCITY, i, 1.0), i + 1, 2);
  }
  motion_stack_->addWidget(velocity_page);

  auto * twist_page = new QWidget();
  auto * twist_layout = new QGridLayout(twist_page);
  linear_speed_spin_ = makeSpin(0.005, 0.1, 0.03, 0.01, " m/s");
  angular_speed_spin_ = makeSpin(0.01, 0.5, 0.1, 0.05, " rad/s");
  twist_layout->addWidget(new QLabel("Linear speed"), 0, 0);
  twist_layout->addWidget(linear_speed_spin_, 0, 1, 1, 2);
  twist_layout->addWidget(new QLabel("Angular speed"), 1, 0);
  twist_layout->addWidget(angular_speed_spin_, 1, 1, 1, 2);
  const std::array<const char *, 6> axes = {"X", "Y", "Z", "Rot X", "Rot Y", "Rot Z"};
  for (std::size_t i = 0; i < axes.size(); ++i) {
    twist_layout->addWidget(new QLabel(axes[i]), i + 2, 0);
    twist_layout->addWidget(makeJogButton("-", QString("twist_minus_%1").arg(i), Motion::TWIST, i, -1.0), i + 2, 1);
    twist_layout->addWidget(makeJogButton("+", QString("twist_plus_%1").arg(i), Motion::TWIST, i, 1.0), i + 2, 2);
  }
  motion_stack_->addWidget(twist_page);

  // --- Gripper ---
  gripper_group_ = new QGroupBox("Gripper (moves without the enabling device)");
  auto * gripper_layout = new QGridLayout(gripper_group_);
  gripper_label_ = new QLabel("-");
  gripper_slider_ = new QSlider(Qt::Horizontal);
  gripper_slider_->setObjectName("gripper_slider");
  gripper_slider_->setRange(0, 100);
  gripper_open_button_ = makeButton("Open", "gripper_open");
  gripper_close_button_ = makeButton("Close", "gripper_close");
  gripper_send_button_ = makeButton("Go to slider", "gripper_send");
  gripper_activate_button_ = makeButton("Activate gripper controller", "gripper_activate");
  gripper_layout->addWidget(gripper_label_, 0, 0, 1, 3);
  gripper_layout->addWidget(gripper_slider_, 1, 0, 1, 3);
  gripper_layout->addWidget(gripper_open_button_, 2, 0);
  gripper_layout->addWidget(gripper_close_button_, 2, 1);
  gripper_layout->addWidget(gripper_send_button_, 2, 2);
  gripper_layout->addWidget(gripper_activate_button_, 3, 0, 1, 3);
  layout->addWidget(gripper_group_);

  const auto upper_limit = [this]() { return joint_limits_[gripper_joint_].second; };
  connect(gripper_open_button_, &QPushButton::clicked, this, [this]() { sendGripperGoal(0.0); });
  connect(gripper_close_button_, &QPushButton::clicked, this,
          [this, upper_limit]() { sendGripperGoal(upper_limit()); });
  connect(gripper_send_button_, &QPushButton::clicked, this, [this, upper_limit]() {
    sendGripperGoal(upper_limit() * gripper_slider_->value() / 100.0);
  });
  connect(gripper_activate_button_, &QPushButton::clicked, this,
          [this]() { switchControllers({kGripperController}, {}); });

  message_label_ = new QLabel();
  message_label_->setObjectName("message");
  message_label_->setWordWrap(true);
  layout->addWidget(message_label_);
  layout->addStretch();

  auto * scroll = new QScrollArea();
  scroll->setWidgetResizable(true);
  scroll->setWidget(content);
  // Wide enough to never clip the content horizontally.
  scroll->setMinimumWidth(content->minimumSizeHint().width() + scroll->verticalScrollBar()->sizeHint().width() + 4);
  auto * outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  outer->addWidget(scroll);
}

void Link6ControlPanel::createRosInterfaces()
{
  // RViz's own remappings (such as __node) must not apply to this node.
  node_ = std::make_shared<rclcpp::Node>("link6_control_panel",
                                         rclcpp::NodeOptions().use_global_arguments(false));
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  feedback_sub_ = node_->create_subscription<Feedback>(
    "/kortex3_hardware/feedback", 10, [this](const Feedback & msg) {
      feedback_ = msg;
      feedback_time_ = std::chrono::steady_clock::now();
      feedback_received_ = true;
    });
  joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, [this](const sensor_msgs::msg::JointState & msg) {
      for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
        joint_positions_[msg.name[i]] = msg.position[i];
      }
    });
  description_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/robot_description", rclcpp::QoS(1).transient_local(),
    [this](const std_msgs::msg::String & msg) { onRobotDescription(msg); });

  trajectory_pub_ = node_->create_publisher<trajectory_msgs::msg::JointTrajectory>(
    "/joint_trajectory_controller/joint_trajectory", 10);
  velocity_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>("/joint_velocity_controller/commands", 10);
  twist_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/twist_controller/commands", 10);

  activate_robot_client_ = node_->create_client<Trigger>("/kortex3_hardware/activate_robot");
  deactivate_robot_client_ = node_->create_client<Trigger>("/kortex3_hardware/deactivate_robot");
  clear_faults_client_ = node_->create_client<Trigger>("/kortex3_hardware/clear_faults");
  exit_recovery_client_ = node_->create_client<Trigger>("/kortex3_hardware/exit_recovery_state");
  list_client_ = node_->create_client<ListControllers>("/controller_manager/list_controllers");
  switch_client_ = node_->create_client<SwitchController>("/controller_manager/switch_controller");
  gripper_client_ = rclcpp_action::create_client<GripperCommand>(
    node_, "/robotiq_gripper_controller/gripper_cmd");
}

void Link6ControlPanel::onRobotDescription(const std_msgs::msg::String & msg)
{
  urdf::Model model;
  if (!model.initString(msg.data)) {
    message_label_->setText("Could not parse the robot description.");
    return;
  }
  for (const auto & [name, joint] : model.joints_) {
    if (joint->limits) {
      joint_limits_[name] = {joint->limits->lower, joint->limits->upper};
    }
  }
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto it = joint_limits_.find(jointName(i));
    if (it != joint_limits_.end() && it->second.first < it->second.second) {
      target_spins_[i]->setRange(it->second.first, it->second.second);
    }
  }
  targets_initialized_ = false;
}

void Link6ControlPanel::requestControllers()
{
  const auto now = std::chrono::steady_clock::now();
  if (list_pending_ && now - list_time_ > 3s) {
    list_client_->prune_pending_requests();
    list_pending_ = false;
  }
  if (!list_client_->service_is_ready()) {
    controllers_.clear();
    return;
  }
  if (list_pending_ || now - list_time_ < 500ms) {
    return;
  }
  list_pending_ = true;
  list_time_ = now;
  list_client_->async_send_request(
    std::make_shared<ListControllers::Request>(), [this](rclcpp::Client<ListControllers>::SharedFuture future) {
      list_pending_ = false;
      controllers_.clear();
      for (const auto & controller : future.get()->controller) {
        controllers_[controller.name] = controller.state;
        if (controller.name == kGripperController && !controller.required_command_interfaces.empty()) {
          const auto & interface = controller.required_command_interfaces.front();
          gripper_joint_ = interface.substr(0, interface.find('/'));
        }
      }
    });
}

bool Link6ControlPanel::feedbackFresh() const
{
  return feedback_received_ && std::chrono::steady_clock::now() - feedback_time_ < 2s;
}

bool Link6ControlPanel::armOperational() const
{
  return feedbackFresh() && feedback_.active_state == Feedback::ARMSTATE_ARM_OPERATIONAL;
}

bool Link6ControlPanel::enablingSatisfied() const
{
  const bool needs_device = feedback_.operating_mode == Feedback::OPERATING_MODE_HOLD_TO_RUN ||
    feedback_.operating_mode == Feedback::OPERATING_MODE_JOG_MANUAL;
  return !needs_device || feedback_.enabling_device_state;
}

std::vector<std::string> Link6ControlPanel::activeMotionControllers() const
{
  std::vector<std::string> active;
  for (const auto * name : kMotionControllers) {
    const auto it = controllers_.find(name);
    if (it != controllers_.end() && it->second == "active") {
      active.emplace_back(name);
    }
  }
  return active;
}

std::string Link6ControlPanel::activeMotionController() const
{
  const auto active = activeMotionControllers();
  return active.empty() ? std::string() : active.front();
}

void Link6ControlPanel::updateWidgets()
{
  if (busy_ && std::chrono::steady_clock::now() > busy_deadline_) {
    clearBusy("No response from the driver. Check the launch terminal.");
  }

  const bool fresh = feedbackFresh();
  const auto state = fresh ? feedback_.active_state : Feedback::ARMSTATE_UNSPECIFIED;

  if (!fresh) {
    state_label_->setText(busy_ ? "Waiting for the driver..." : "No feedback from the driver");
    state_label_->setStyleSheet("color: gray;");
    mode_label_->setText("-");
    enabling_label_->setText("-");
  } else {
    state_label_->setText(shortName(feedback_.active_state_name, "ARMSTATE_"));
    QString color = "#c77c00";
    if (state == Feedback::ARMSTATE_ARM_OPERATIONAL) {
      color = "#1a8f3c";
    } else if (state == Feedback::ARMSTATE_IN_FAULT || state == Feedback::ARMSTATE_IN_FAULT_POWERED_OFF ||
      state == Feedback::ARMSTATE_IN_UNRECOVERABLE_FAULT)
    {
      color = "#c62828";
    }
    state_label_->setStyleSheet("font-weight: bold; color: " + color + ";");
    mode_label_->setText(shortName(feedback_.operating_mode_name, "OPERATING_MODE_"));
    enabling_label_->setText(feedback_.enabling_device_state ? "Pressed" : "Not pressed");
  }

  power_on_button_->setEnabled(!busy_ && state == Feedback::ARMSTATE_IDLE);
  power_off_button_->setEnabled(!busy_ && state == Feedback::ARMSTATE_ARM_OPERATIONAL);
  clear_faults_button_->setEnabled(
    !busy_ && (state == Feedback::ARMSTATE_IN_FAULT || state == Feedback::ARMSTATE_IN_FAULT_POWERED_OFF));
  exit_recovery_button_->setEnabled(!busy_ && state == Feedback::ARMSTATE_RECOVERY);

  const auto active = activeMotionController();
  if (controllers_.empty()) {
    controller_label_->setText("Controller manager not available");
  } else {
    controller_label_->setText(active.empty() ? "None" : QString::fromStdString(active));
  }
  activate_button_->setEnabled(!busy_ && armOperational() && !controllers_.empty());
  deactivate_button_->setEnabled(!busy_ && !active.empty());

  int page = 0;
  for (std::size_t i = 0; i < kMotionControllers.size(); ++i) {
    if (active == kMotionControllers[i]) {
      page = static_cast<int>(i) + 1;
    }
  }
  motion_stack_->setCurrentIndex(page);

  bool all_joints = true;
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto it = joint_positions_.find(jointName(i));
    if (it == joint_positions_.end()) {
      all_joints = false;
      continue;
    }
    position_labels_[i]->setText(QString::number(it->second, 'f', 3));
  }
  // Targets follow the arm until the trajectory controller is in use, so they never start stale.
  if (all_joints && (!targets_initialized_ || page != 1)) {
    for (std::size_t i = 0; i < kJoints; ++i) {
      target_spins_[i]->setValue(joint_positions_[jointName(i)]);
    }
    targets_initialized_ = true;
  }

  const bool can_move = !busy_ && armOperational();
  move_button_->setEnabled(can_move && all_joints && enablingSatisfied());
  move_button_->setText(enablingSatisfied() ? "Hold to move to target" : "Press the enabling device to move");
  for (auto * button : jog_buttons_) {
    button->setEnabled(can_move);
  }

  const bool has_gripper = controllers_.count(kGripperController) > 0;
  gripper_group_->setVisible(has_gripper);
  if (has_gripper) {
    const bool gripper_active = controllers_[kGripperController] == "active";
    const auto it = joint_positions_.find(gripper_joint_);
    gripper_label_->setText(
      QString("Controller %1, position %2")
      .arg(gripper_active ? "active" : "inactive")
      .arg(it == joint_positions_.end() ? QString("-") : QString::number(it->second, 'f', 3) + " rad"));
    const bool can_grip = can_move && gripper_active && joint_limits_.count(gripper_joint_) > 0;
    gripper_open_button_->setEnabled(can_grip);
    gripper_close_button_->setEnabled(can_grip);
    gripper_send_button_->setEnabled(can_grip);
    gripper_activate_button_->setVisible(!gripper_active);
    gripper_activate_button_->setEnabled(!busy_ && armOperational());
  }
}

void Link6ControlPanel::setBusy(const QString & what, std::chrono::seconds timeout)
{
  stopMotion();
  busy_ = true;
  busy_deadline_ = std::chrono::steady_clock::now() + timeout;
  message_label_->setText(what + "...");
  updateWidgets();
}

void Link6ControlPanel::clearBusy(const QString & result)
{
  busy_ = false;
  message_label_->setText(result);
}

void Link6ControlPanel::callTrigger(const rclcpp::Client<Trigger>::SharedPtr & client, const QString & label)
{
  if (!client->service_is_ready()) {
    clearBusy(label + ": service not available.");
    return;
  }
  // Powering on can take up to 60 s in the driver.
  setBusy(label, 90s);
  client->async_send_request(
    std::make_shared<Trigger::Request>(), [this, label](rclcpp::Client<Trigger>::SharedFuture future) {
      const auto response = future.get();
      clearBusy(label + (response->success ? ": " : " failed: ") + QString::fromStdString(response->message));
      updateWidgets();
    });
}

void Link6ControlPanel::switchControllers(const std::vector<std::string> & activate,
                                          const std::vector<std::string> & deactivate,
                                          std::function<void()> on_success)
{
  if (!switch_client_->service_is_ready()) {
    clearBusy("Controller manager not available.");
    return;
  }
  setBusy("Switching controllers", 30s);
  auto request = std::make_shared<SwitchController::Request>();
  request->activate_controllers = activate;
  request->deactivate_controllers = deactivate;
  request->strictness = SwitchController::Request::STRICT;
  switch_client_->async_send_request(
    request, [this, on_success](rclcpp::Client<SwitchController>::SharedFuture future) {
      const bool ok = future.get()->ok;
      clearBusy(ok ? "Controllers switched." : "Controller switch failed. Check the launch terminal.");
      targets_initialized_ = false;
      list_time_ = {};
      if (ok && on_success) {
        on_success();
      }
      updateWidgets();
    });
}

void Link6ControlPanel::powerOff()
{
  const auto power_off = [this]() { callTrigger(deactivate_robot_client_, "Power off"); };
  const auto active = activeMotionControllers();
  if (active.empty()) {
    power_off();
  } else {
    // Release the motion controllers first, so none of them is left commanding an unpowered arm.
    switchControllers({}, active, power_off);
  }
}

void Link6ControlPanel::sendGripperGoal(double position)
{
  if (!gripper_client_->action_server_is_ready()) {
    message_label_->setText("Gripper action server not available.");
    return;
  }
  GripperCommand::Goal goal;
  goal.command.position = position;
  goal.command.max_effort = 100.0;
  gripper_client_->async_send_goal(goal);
  message_label_->setText(QString("Gripper commanded to %1 rad.").arg(position, 0, 'f', 2));
}

void Link6ControlPanel::startMotion(Motion type, QPushButton * button, std::size_t axis, double direction)
{
  stopMotion();
  if (busy_ || !armOperational()) {
    return;
  }
  motion_ = type;
  motion_button_ = button;
  motion_axis_ = axis;
  motion_direction_ = direction;

  if (type == Motion::TRAJECTORY) {
    if (!enablingSatisfied()) {
      motion_ = Motion::NONE;
      return;
    }
    std::array<double, kJoints> target;
    double distance = 0.0;
    for (std::size_t i = 0; i < kJoints; ++i) {
      target[i] = target_spins_[i]->value();
      distance = std::max(distance, std::abs(target[i] - joint_positions_[jointName(i)]));
    }
    // 1.5 accounts for the peak velocity of the cubic spline the controller follows.
    publishTrajectory(target, std::max(0.5, 1.5 * distance / joint_speed_spin_->value()));
  }
  motion_timer_->start(20);
  continueMotion();
}

void Link6ControlPanel::continueMotion()
{
  if (motion_ == Motion::NONE) {
    return;
  }
  // Qt does not emit released() if a button gets disabled or loses the mouse grab, so check here.
  const bool held = motion_button_->isDown() && motion_button_->isEnabled() &&
    (QApplication::mouseButtons() & Qt::LeftButton);
  if (!held || !armOperational() || (motion_ == Motion::TRAJECTORY && !enablingSatisfied())) {
    stopMotion();
    return;
  }

  if (motion_ == Motion::VELOCITY) {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.assign(kJoints, 0.0);
    msg.data[motion_axis_] = motion_direction_ * jog_speed_spin_->value();
    velocity_pub_->publish(msg);
  } else if (motion_ == Motion::TWIST) {
    geometry_msgs::msg::Twist msg;
    std::array<double *, 6> fields = {&msg.linear.x, &msg.linear.y, &msg.linear.z,
      &msg.angular.x, &msg.angular.y, &msg.angular.z};
    const auto * spin = motion_axis_ < 3 ? linear_speed_spin_ : angular_speed_spin_;
    *fields[motion_axis_] = motion_direction_ * spin->value();
    twist_pub_->publish(msg);
  }
}

void Link6ControlPanel::stopMotion()
{
  const auto stopped = motion_;
  motion_ = Motion::NONE;
  if (motion_timer_ != nullptr) {
    motion_timer_->stop();
  }
  if (stopped == Motion::VELOCITY) {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.assign(kJoints, 0.0);
    velocity_pub_->publish(msg);
  } else if (stopped == Motion::TWIST) {
    twist_pub_->publish(geometry_msgs::msg::Twist());
  } else if (stopped == Motion::TRAJECTORY) {
    std::array<double, kJoints> current;
    for (std::size_t i = 0; i < kJoints; ++i) {
      current[i] = joint_positions_[jointName(i)];
    }
    publishTrajectory(current, 0.2);
  }
}

void Link6ControlPanel::publishTrajectory(const std::array<double, kJoints> & target, double duration)
{
  trajectory_msgs::msg::JointTrajectory msg;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  for (std::size_t i = 0; i < kJoints; ++i) {
    msg.joint_names.push_back(jointName(i));
    point.positions.push_back(target[i]);
    point.velocities.push_back(0.0);
  }
  point.time_from_start = rclcpp::Duration::from_seconds(duration);
  msg.points.push_back(point);
  trajectory_pub_->publish(msg);
}

}  // namespace link6_rviz_plugins

PLUGINLIB_EXPORT_CLASS(link6_rviz_plugins::Link6ControlPanel, rviz_common::Panel)
