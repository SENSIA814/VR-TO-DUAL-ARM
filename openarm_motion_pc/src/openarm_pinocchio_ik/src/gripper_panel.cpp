#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <optional>

#include <QGridLayout>
#include <QLabel>
#include <QSignalBlocker>
#include <QSlider>
#include <QTimer>
#include <moveit/motion_planning_rviz_plugin/motion_planning_display.h>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace dual_arm
{
using Display = moveit_rviz_plugin::MotionPlanningDisplay;
using Clock = std::chrono::steady_clock;

struct Gripper
{
  const char* label;
  const char* group;
  const char* joint;
};
constexpr std::array<Gripper, 2> grippers{{
    {"左夹爪", "left_gripper", "openarm_left_finger_joint1"},
    {"右夹爪", "right_gripper", "openarm_right_finger_joint1"},
}};

struct Stroke
{
  double closed, open;
  double angle(int percent) const { return closed + (open - closed) * percent / 100.; }
  int percent(double q) const
  {
    return std::lround((q - closed) / (open - closed) * 100.);
  }
};

static std::optional<Stroke> stroke(const moveit::core::RobotState& state, const Gripper& hand)
{
  auto group = state.getJointModelGroup(hand.group);
  std::map<std::string, double> closed, open;
  if (!group || !group->getVariableDefaultPositions("closed", closed) ||
      !group->getVariableDefaultPositions("open", open) ||
      !closed.count(hand.joint) || !open.count(hand.joint) || open.at(hand.joint) == closed.at(hand.joint))
    return std::nullopt;
  return Stroke{closed.at(hand.joint), open.at(hand.joint)};
}

struct Feedback
{
  std::mutex mutex;
  std::array<std::optional<double>, 2> angles;
  Clock::time_point received;
};

class GripperPanel : public rviz_common::Panel
{
public:
  GripperPanel()
  {
    auto* grid = new QGridLayout(this);
    grid->addWidget(new QLabel("目标开度"), 0, 1);
    grid->addWidget(new QLabel("反馈"), 0, 3);
    for (size_t i = 0; i < grippers.size(); ++i)
    {
      auto& row = rows_[i];
      row.slider = new QSlider(Qt::Horizontal);
      row.slider->setAccessibleName(QString(grippers[i].label) + "目标开度");
      row.slider->setRange(0, 100);
      row.slider->setEnabled(false);
      row.target = new QLabel("—");
      row.measured = new QLabel("—");
      grid->addWidget(new QLabel(grippers[i].label), i + 1, 0);
      grid->addWidget(row.slider, i + 1, 1);
      grid->addWidget(row.target, i + 1, 2);
      grid->addWidget(row.measured, i + 1, 3);
      connect(row.slider, &QSlider::valueChanged, this, [this, i](int value) { edit(i, value); });
    }
    auto* hint = new QLabel("0% 闭合，100% 对应实测行程的 95%。拖动预览，点击 Plan 查看轨迹。");
    hint->setWordWrap(true);
    grid->addWidget(hint, 3, 0, 1, 4);
    grid->setColumnStretch(1, 1);
    grid->setRowStretch(4, 1);
  }

  void onInitialize() override
  {
    auto ros = getDisplayContext()->getRosNodeAbstraction().lock();
    if (ros)
      subscription_ = ros->get_raw_node()->create_subscription<sensor_msgs::msg::JointState>(
          "/joint_states", rclcpp::SensorDataQoS().keep_last(1),
          [cache = feedback_](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
            std::array<std::optional<double>, 2> angles{};
            for (size_t n = 0; n < std::min(msg->name.size(), msg->position.size()); ++n)
              for (size_t i = 0; i < grippers.size(); ++i)
                if (msg->name[n] == grippers[i].joint && std::isfinite(msg->position[n]))
                  angles[i] = msg->position[n];
            std::lock_guard<std::mutex> lock(cache->mutex);
            cache->angles = angles;
            cache->received = Clock::now();
          });
    auto* timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this] { refresh(); });
    timer->start(100);
  }

private:
  struct Row { QSlider* slider; QLabel* target; QLabel* measured; };
  std::array<Row, 2> rows_{};
  std::shared_ptr<Feedback> feedback_ = std::make_shared<Feedback>();
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;

  Display* planning() const
  {
    auto* root = getDisplayContext()->getRootDisplayGroup();
    for (int i = 0; i < root->numDisplays(); ++i)
    {
      auto* display = dynamic_cast<Display*>(root->getDisplayAt(i));
      if (display && display->isEnabled() && display->getQueryGoalStateHandler())
        return display;
    }
    return nullptr;
  }

  void edit(size_t i, int percent)
  {
    auto* display = planning();
    if (!display) return;
    const auto& hand = grippers[i];
    auto travel = stroke(*display->getQueryGoalState(), hand);
    if (!travel) return;
    if (display->getCurrentPlanningGroup() != hand.group)
      display->changePlanningGroup(hand.group);
    display->subProp("Planning Request")->subProp("Query Goal State")->setValue(true);
    moveit::core::RobotState goal(*display->getQueryGoalState());
    goal.setVariablePosition(hand.joint, travel->angle(percent));  // MoveIt updates the mimic finger.
    goal.update();
    display->setQueryGoalState(goal);
    rows_[i].target->setText(QString::number(percent) + "%");
  }

  void refresh()
  {
    auto* display = planning();
    auto state = display ? display->getQueryGoalState() : nullptr;
    std::array<std::optional<double>, 2> measured{};
    {
      std::lock_guard<std::mutex> lock(feedback_->mutex);
      if (Clock::now() - feedback_->received < std::chrono::milliseconds(350))
        measured = feedback_->angles;
    }
    for (size_t i = 0; i < rows_.size(); ++i)
    {
      auto& row = rows_[i];
      auto travel = state ? stroke(*state, grippers[i]) : std::nullopt;
      row.slider->setEnabled(travel.has_value());
      row.measured->setText(travel && measured[i] ? QString::number(travel->percent(*measured[i])) + "%" : "—");
      if (!travel) { row.target->setText("—"); continue; }
      if (!row.slider->isSliderDown())
      {
        QSignalBlocker block(row.slider);
        row.slider->setValue(travel->percent(state->getVariablePosition(grippers[i].joint)));
        row.target->setText(QString::number(row.slider->value()) + "%");
      }
    }
  }
};
}  // namespace dual_arm

PLUGINLIB_EXPORT_CLASS(dual_arm::GripperPanel, rviz_common::Panel)
