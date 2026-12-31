#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.hpp"


class OdomTfBroadcaster : public rclcpp::Node
{
public:
  OdomTfBroadcaster()
  : Node("odom_tf_broadcaster")
  {
    tf_broadcaster_ =
      std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    subscription_ =
      this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom",
        10,
        std::bind(
          &OdomTfBroadcaster::odomCallback,
          this,
          std::placeholders::_1));
  }

private:

  void odomCallback(
    const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    geometry_msgs::msg::TransformStamped transform;

    transform.header.stamp = msg->header.stamp;

    transform.header.frame_id = msg->header.frame_id;

    transform.child_frame_id = msg->child_frame_id;

    transform.transform.translation.x =
      msg->pose.pose.position.x;

    transform.transform.translation.y =
      msg->pose.pose.position.y;

    transform.transform.translation.z =
      msg->pose.pose.position.z;

    transform.transform.rotation =
      msg->pose.pose.orientation;

    tf_broadcaster_->sendTransform(transform);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
    subscription_;

  std::unique_ptr<tf2_ros::TransformBroadcaster>
    tf_broadcaster_;
};


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::spin(
    std::make_shared<OdomTfBroadcaster>());

  rclcpp::shutdown();

  return 0;
}
