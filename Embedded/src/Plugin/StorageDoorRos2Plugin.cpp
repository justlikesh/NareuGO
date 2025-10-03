#include <gazebo/physics/Model.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh> // Events 헤더 추가
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <memory>
#include <thread> // thread 헤더 추가

namespace gazebo_plugins
{
class StorageDoorRos2Plugin : public gazebo::ModelPlugin
{
public:
  StorageDoorRos2Plugin() = default;
  ~StorageDoorRos2Plugin() = default;

  void Load(gazebo::physics::ModelPtr _model, sdf::ElementPtr _sdf) override
  {
    this->model_ = _model;
    this->door_joint_ = this->model_->GetJoint("door_hinge_joint");

    if (!this->door_joint_) {
      RCLCPP_ERROR(rclcpp::get_logger("StorageDoorPlugin"), "door_hinge_joint not found!");
      return;
    }
    
    // 목표 각도를 현재 각도로 초기화
    this->target_angle_ = this->door_joint_->Position(0);
    this->is_loaded_ = false; // 초기에는 빈 상태

    // Gazebo의 월드 업데이트 이벤트에 OnUpdate 함수를 연결
    this->update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&StorageDoorRos2Plugin::OnUpdate, this));

    // ROS 2 노드 및 구독자 설정
    this->ros_node_ = rclcpp::Node::make_shared("storage_door_controller_plugin");
    this->subscription_ = this->ros_node_->create_subscription<std_msgs::msg::String>(
      "/door_control", 10,
      std::bind(&StorageDoorRos2Plugin::OnControlMsg, this, std::placeholders::_1));
    
    this->ros_thread_ = std::thread([this]() { rclcpp::spin(this->ros_node_); });

    RCLCPP_INFO(this->ros_node_->get_logger(), "Storage Door Plugin loaded successfully.");
  }

private:
  // ROS 메시지를 받으면 목표 각도만 설정
  void OnControlMsg(const std_msgs::msg::String::SharedPtr msg)
  {
    if (msg->data == "open") {
      this->target_angle_ = -1.83; // 목표 각도: 열림
      this->is_loaded_ = true; // 배송 중이므로 상자가 있다고 가정
      RCLCPP_INFO(this->ros_node_->get_logger(), "Command received: Open door (with cargo).");
    } else if (msg->data == "open_empty") {
      this->target_angle_ = -1.83; // 목표 각도: 열림
      this->is_loaded_ = false; // 픽업 대기 중이므로 상자가 없음
      RCLCPP_INFO(this->ros_node_->get_logger(), "Command received: Open door (empty).");
    } else if (msg->data == "close") {
      this->target_angle_ = 0.0;   // 목표 각도: 닫힘
      RCLCPP_INFO(this->ros_node_->get_logger(), "Command received: Close door.");
    }
  }

  // 매 시뮬레이션 스텝마다 호출되는 함수
  void OnUpdate()
  {
    double current_angle = this->door_joint_->Position(0);
    double error = this->target_angle_ - current_angle;

    // 로봇이 상자를 운반 중일 때는 더 부드럽게 문을 열어 충격을 줄입니다
    double kp = this->is_loaded_ ? 5.0 : 10.0; // 상자가 있을 때는 절반의 힘으로
    double velocity = error * kp;

    // 속도 제한을 추가하여 급격한 움직임 방지
    double max_velocity = this->is_loaded_ ? 2.0 : 4.0; // 상자가 있을 때는 더 천천히
    if (velocity > max_velocity) velocity = max_velocity;
    if (velocity < -max_velocity) velocity = -max_velocity;

    this->door_joint_->SetVelocity(0, velocity);
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::JointPtr door_joint_;
  
  // Gazebo 이벤트 및 목표 각도를 저장할 변수들 추가
  gazebo::event::ConnectionPtr update_connection_;
  double target_angle_;
  bool is_loaded_; // 로봇에 상자가 있는지 여부

  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  std::thread ros_thread_;
};

GZ_REGISTER_MODEL_PLUGIN(StorageDoorRos2Plugin)
}
