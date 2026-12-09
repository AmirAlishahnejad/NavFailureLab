#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/common/Events.hh>

#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/u_int64.hpp>

#include <functional>
#include <string>
#include <cstdint>

namespace gazebo
{

class NavFailureLabMetrics : public WorldPlugin
{
public:

  void Load(physics::WorldPtr world,
            sdf::ElementPtr sdf) override
  {
    world_ = world;
    ros_ = gazebo_ros::Node::Get(sdf);

    manager_ = world_->Physics()->GetContactManager();
    manager_->SetNeverDropContacts(true);

    pose_pub_ = ros_->create_publisher<
      geometry_msgs::msg::PoseStamped>(
        "robot_pose", 10);

    collision_pub_ = ros_->create_publisher<
      std_msgs::msg::UInt64>(
        "collision_count", 10);

    connection_ =
      event::Events::ConnectWorldUpdateEnd(
        std::bind(
          &NavFailureLabMetrics::OnUpdate, this));

    RCLCPP_INFO(
      ros_->get_logger(),
      "NavFailureLab metrics plugin loaded");
  }

private:

  static bool StartsWith(
    const std::string &value,
    const std::string &prefix)
  {
    return value.rfind(prefix, 0) == 0;
  }

  static bool IsRobot(const std::string &name)
  {
    return StartsWith(name, "burger::");
  }

  static bool IsGround(const std::string &name)
  {
    return StartsWith(name, "ground_plane::");
  }

  static bool IsSupportLink(const std::string &name)
  {
    return
      StartsWith(name, "burger::wheel_right_link::") ||
      StartsWith(name, "burger::wheel_left_link::") ||
      StartsWith(name, "burger::caster_back_link::");
  }

  void OnUpdate()
  {
    auto robot = world_->ModelByName("burger");

    if (!robot)
      return;

    const auto sim_time = world_->SimTime();
    const double now = sim_time.Double();

    bool touching = false;
    bool new_episode = false;

    std::string obstacle;

    for (unsigned int i = 0;
         i < manager_->GetContactCount(); ++i)
    {
      auto *contact = manager_->GetContact(i);

      if (!contact ||
          !contact->collision1 ||
          !contact->collision2 ||
          contact->count == 0)
        continue;

      const std::string a =
        contact->collision1->GetScopedName();

      const std::string b =
        contact->collision2->GetScopedName();

      const bool robot_a = IsRobot(a);
      const bool robot_b = IsRobot(b);

      // Ignore unrelated contacts and self-collisions.
      if (robot_a == robot_b)
        continue;

      const std::string robot_part = robot_a ? a : b;
      const std::string other = robot_a ? b : a;

      // Ignore normal wheel and caster support contacts.
      if (IsGround(other) && IsSupportLink(robot_part))
        continue;

      touching = true;
      obstacle = other;
      break;
    }

    // Merge contacts separated by less than 0.1 sim seconds.
    if (touching)
    {
      if (last_contact_ < 0.0 ||
          now - last_contact_ > 0.1)
      {
        ++collision_count_;
        new_episode = true;

        RCLCPP_INFO(
          ros_->get_logger(),
          "Collision %llu at %.3f s with %s",
          static_cast<unsigned long long>(collision_count_),
          now,
          obstacle.c_str());
      }

      last_contact_ = now;
    }

    // Publish at 20 Hz and immediately on a new collision.
    if (!new_episode && now - last_publish_ < 0.05)
      return;

    last_publish_ = now;

    const auto pose = robot->WorldPose();

    geometry_msgs::msg::PoseStamped msg;

    msg.header.frame_id = "world";
    msg.header.stamp.sec = sim_time.sec;
    msg.header.stamp.nanosec = sim_time.nsec;

    msg.pose.position.x = pose.Pos().X();
    msg.pose.position.y = pose.Pos().Y();
    msg.pose.position.z = pose.Pos().Z();

    msg.pose.orientation.x = pose.Rot().X();
    msg.pose.orientation.y = pose.Rot().Y();
    msg.pose.orientation.z = pose.Rot().Z();
    msg.pose.orientation.w = pose.Rot().W();

    pose_pub_->publish(msg);

    std_msgs::msg::UInt64 count;
    count.data = collision_count_;

    collision_pub_->publish(count);
  }

  physics::WorldPtr world_;
  physics::ContactManager *manager_{nullptr};

  gazebo_ros::Node::SharedPtr ros_;

  rclcpp::Publisher<
    geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;

  rclcpp::Publisher<
    std_msgs::msg::UInt64>::SharedPtr collision_pub_;

  uint64_t collision_count_{0};

  double last_contact_{-1.0};
  double last_publish_{-1.0};

  event::ConnectionPtr connection_;
};

GZ_REGISTER_WORLD_PLUGIN(NavFailureLabMetrics)

}
