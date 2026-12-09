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
    initial_pose_ = model_->WorldPose();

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

    const double elapsed = now - start_time_;
    const double initial_y = initial_pose_.Pos().Y();

    const double direction =
      end_y_ >= initial_y ? 1.0 : -1.0;

    const double distance =
      std::min(
        speed_ * elapsed,
        std::abs(end_y_ - initial_y)
      );

    const double y =
      initial_y + direction * distance;

    // Update obstacle motion at up to 100 Hz.
    if (now - last_motion_ >= 0.01)
    {
      auto pose = initial_pose_;
      pose.Pos().Y(y);

      if (std::abs(
        model_->WorldPose().Pos().Y() - y) > 1e-8)
      {
        model_->SetWorldPose(pose);
      }

      last_motion_ = now;
    }

    // Publish actual model pose at approximately 20 Hz.
    if (now - last_publish_ >= 0.05)
    {
      const auto pose = model_->WorldPose();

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
