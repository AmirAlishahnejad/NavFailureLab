#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <gazebo_ros/node.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <atomic>
#include <algorithm>
#include <cmath>

namespace gazebo
{

class CrossingObstacle : public ModelPlugin
{
public:

  void Load(
    physics::ModelPtr model,
    sdf::ElementPtr sdf) override
  {
    model_ = model;
    link_ = model_->GetLink("link");
    joint_ = model_->GetJoint("crossing_slide");

    if (!link_ || !joint_)
    {
      gzerr << "Crossing motor: missing link or joint\n";
      return;
    }

    initial_pose_ = link_->WorldPose();

    motor_force_ = sdf->Get<double>("motor_force");

    joint_->SetParam("fmax", 0, motor_force_);
    joint_->SetParam("vel", 0, 0.0);

    speed_ = sdf->Get<double>("speed");
    end_y_ = sdf->Get<double>("end_y");

    ros_ = gazebo_ros::Node::Get(sdf);

    pose_pub_ = ros_->create_publisher<
      geometry_msgs::msg::PoseStamped>(
        "obstacle_pose", 10);

    start_service_ = ros_->create_service<
      std_srvs::srv::Trigger>(
        "start_crossing",
        [this](
          const std::shared_ptr<
            std_srvs::srv::Trigger::Request>,
          std::shared_ptr<
            std_srvs::srv::Trigger::Response> response)
        {
          response->success = !requested_.exchange(true);

          response->message = response->success
            ? "Crossing requested"
            : "Crossing already requested";
        });

    connection_ =
      event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info)
        {
          this->Update(info);
        });

    RCLCPP_INFO(
      ros_->get_logger(),
      "Crossing obstacle ready");
  }

private:

  void Update(const common::UpdateInfo &info)
  {
    if (!requested_.load())
      return;

    const double now = info.simTime.Double();

    if (start_time_ < 0.0)
    {
      start_time_ = now;

      RCLCPP_INFO(
        ros_->get_logger(),
        "Crossing started at %.3f sim seconds",
        now);
    }

    // Force-limited velocity motor.
    if (now - last_motion_ >= 0.01)
    {
      const double current_y =
        link_->WorldPose().Pos().Y();

      const double error = end_y_ - current_y;

      const double velocity = std::clamp(
        4.0 * error, -speed_, speed_);

      joint_->SetParam("vel", 0, velocity);

      last_motion_ = now;
    }

    // Publish actual model pose at approximately 20 Hz.
    if (now - last_publish_ >= 0.05)
    {
      const auto pose = link_->WorldPose();

      geometry_msgs::msg::PoseStamped msg;

      msg.header.frame_id = "world";
      msg.header.stamp.sec = info.simTime.sec;
      msg.header.stamp.nanosec = info.simTime.nsec;

      msg.pose.position.x = pose.Pos().X();
      msg.pose.position.y = pose.Pos().Y();
      msg.pose.position.z = pose.Pos().Z();

      msg.pose.orientation.x = pose.Rot().X();
      msg.pose.orientation.y = pose.Rot().Y();
      msg.pose.orientation.z = pose.Rot().Z();
      msg.pose.orientation.w = pose.Rot().W();

      pose_pub_->publish(msg);

      last_publish_ = now;
    }
  }

  physics::ModelPtr model_;
  physics::LinkPtr link_;
  physics::JointPtr joint_;
  double motor_force_{10.0};
  ignition::math::Pose3d initial_pose_;

  gazebo_ros::Node::SharedPtr ros_;

  rclcpp::Publisher<
    geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;

  rclcpp::Service<
    std_srvs::srv::Trigger>::SharedPtr start_service_;

  std::atomic<bool> requested_{false};

  double speed_{0.2};
  double end_y_{-2.0};

  double start_time_{-1.0};
  double last_publish_{-1.0};
  double last_motion_{-1.0};

  event::ConnectionPtr connection_;
};

GZ_REGISTER_MODEL_PLUGIN(CrossingObstacle)

}
