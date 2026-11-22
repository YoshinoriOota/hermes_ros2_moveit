#include "arm_pico_hardware/pico_system.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace arm_pico_hardware
{

static const std::array<std::string, 6> kChannelNames = {
  "joint_1", "joint_2", "joint_3", "joint_4", "joint_5",
  "gripper_joint"};

hardware_interface::CallbackReturn PicoSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  size_t ch = 0;
  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.empty()) {
      continue;   // mimic 関節など、駆動しない関節は対象外
    }
    if (ch >= kNumCh) {
      RCLCPP_ERROR(rclcpp::get_logger("PicoSystem"),
                   "駆動対象の関節が６個を超えています。");
      return CallbackReturn::ERROR;
    }
    auto it = std::find(kChannelNames.begin(), kChannelNames.end(), joint.name);
    if (it == kChannelNames.end()) {
      RCLCPP_ERROR(rclcpp::get_logger("PicoSystem"),
                   "未知の関節名: %s", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    joint_names_[ch] = joint.name;
    ch_of_[ch] = std::distance(kChannelNames.begin(), it);
    ch++;
  }
  if (ch != kNumCh) {
    RCLCPP_ERROR(rclcpp::get_logger("PicoSystem"),
                 "駆動対象の関節数が一致しません：%zu 個。", ch);
    return CallbackReturn::ERROR;
  }

  auto gripper_it = std::find(joint_names_, joint_names_ + kNumCh,
                              std::string(kMirrorSourceJointName));
  if (gripper_it == joint_names_ + kNumCh) {
    RCLCPP_ERROR(rclcpp::get_logger("PicoSystem"), 
                                    "gripper_joint が見つかりません");
    return CallbackReturn::ERROR;
  }
  gripper_ch_index_ = std::distance(joint_names_, gripper_it);

  positions_.assign(kNumCh, 0.0);
  commands_.assign(kNumCh, 0.0);

  // 内部ノード"pico_hardware_bridge"を生成し、コマンド出力用パブリッシャと
  // 状態受信用のサブスクライバを生成し、スレッドで回し続ける
  node_ = std::make_shared<rclcpp::Node>("pico_hardware_bridge");
  cmd_pub_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>(
      "/joint_command", 10);
  state_sub_ = node_->create_subscription<std_msgs::msg::Float32MultiArray>(
      "/pico_joint_states", 10,
      [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() != kNumCh) return;
        for (size_t i = 0; i < kNumCh; i++) {
          latest_state_[i].store(msg->data[i]);
        }
        state_received_.store(true);
      });
  cmd_msg_.data.resize(kNumCh);

  // パブリッシャを生かすため、別スレッドでこのノードを回し続ける
  spin_exec_.add_node(node_);
  spin_thread_ = std::thread([this]() { spin_exec_.spin(); });

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PicoSystem::on_activate(
    const rclcpp_lifecycle::State &)
{
  // Pico の起動を待つ（最大３秒）。来なければ起動失敗
  for (int i = 0; i < 30 && !state_received_.load(); i++) {
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  if (!state_received_.load()) {
    RCLCPP_ERROR(rclcpp::get_logger("PicoSystem"),
        "Pico から状態が届きません。エージェント起動・USB接続・"
        "ファームウェアを確認してください");
    return CallbackReturn::ERROR;
  }

  // コマンドの初期値 = 今の状態 にする。
  // 起動の瞬間に予測不能の挙動にならないようにする
  for (size_t i = 0; i < kNumCh; i++) {
    positions_[i] = latest_state_[ch_of_[i]].load();
    commands_[i]  = positions_[i];
  }
  mirror_position_ = -positions_[gripper_ch_index_];
  RCLCPP_INFO(rclcpp::get_logger("PicoSystem"), 
      "Pico と接続。現姿勢に同期しました。");
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PicoSystem::on_deactivate(
    const rclcpp_lifecycle::State &)
{
  return CallbackReturn::SUCCESS;   // 停止時は何もしない
}

hardware_interface::return_type PicoSystem::read(
    const rclcpp::Time &, const rclcpp::Duration &)
{
  for (size_t i = 0; i < kNumCh; i++) {
    positions_[i] = latest_state_[ch_of_[i]].load(); // 最新の状態を反映
  }
  // mimic関節の値をURDFの<mimic multiplier="-1" offset="0"/>通りに算出
  mirror_position_ = -positions_[gripper_ch_index_];
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type PicoSystem::write(
    const rclcpp::Time &, const rclcpp::Duration &)
{
  for (size_t i = 0; i < kNumCh; i++) {
    cmd_msg_.data[ch_of_[i]] = static_cast<float>(commands_[i]);
  }
  cmd_pub_->publish(cmd_msg_);
  return hardware_interface::return_type::OK;
}

std::vector<hardware_interface::StateInterface>
PicoSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> ifs;
  for (size_t i = 0; i < kNumCh; i++) {
    ifs.emplace_back(joint_names_[i],
                     hardware_interface::HW_IF_POSITION, &positions_[i]);
  }
  // mimic関節(gripper_mirror_joint)。command_interfaceは持たず、
  // gripper_joint の値から multiplier=-1 で毎周期算出する(read()参照)
  ifs.emplace_back(kMirrorJointName,
                   hardware_interface::HW_IF_POSITION, &mirror_position_);
  return ifs;
}

std::vector<hardware_interface::CommandInterface>
PicoSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> ifs;
  for (size_t i = 0; i < kNumCh; i++) {
    ifs.emplace_back(joint_names_[i],
                     hardware_interface::HW_IF_POSITION, &commands_[i]);
  }
  return ifs;
}

}  // namespace arm_pico_hardware

// プラグインの宣言
PLUGINLIB_EXPORT_CLASS(arm_pico_hardware::PicoSystem,
                       hardware_interface::SystemInterface)
