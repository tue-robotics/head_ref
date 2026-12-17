#include <geometry_msgs/msg/twist.hpp>
#include <head_ref_interfaces/action/head_reference.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/utilities.hpp>
#include <rclcpp_action/client.hpp>
#include <rclcpp_action/create_client.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>

using HeadReferenceAction = head_ref_interfaces::action::HeadReference;

/**
 * @brief Looks in the direction the base is driving to, based on the base velocity references
 */
class CmdVelClient : public rclcpp::Node
{
public:
    CmdVelClient() : rclcpp::Node("cmd_vel_client")
    {
        dt_ = declare_parameter<double>("dt", 2.0);
        frame_ = declare_parameter<std::string>("frame", "base_link");

        RCLCPP_INFO(get_logger(),
                    "Cmd vel client on frame '%s' initialized on priority %d with velocity (%3f,%3f)",
                    frame_.c_str(),
                    PRIORITY,
                    VEL,
                    VEL);

        ac_ = rclcpp_action::create_client<HeadReferenceAction>(this, "head_ref/action_server");
        sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 1, [this](const geometry_msgs::msg::Twist::ConstSharedPtr& tw) { cmdVelCallback(tw); });
    }

private:
    static constexpr int PRIORITY = 5;
    static constexpr double VEL = 0.2;
    static constexpr double PI = std::numbers::pi;

    void cmdVelCallback(const geometry_msgs::msg::Twist::ConstSharedPtr& tw)
    {
        if (tw->linear.x == 0.0 && tw->linear.y == 0.0 && tw->angular.z == 0.0)
        {
            return;
        }

        if (!ac_->action_server_is_ready())
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Head reference action server is not available");
            return;
        }

        // send a goal to the action
        HeadReferenceAction::Goal goal;
        goal.target_point.header.frame_id = frame_;
        goal.target_point.header.stamp = now();

        const double x =
            dt_ * ((tw->linear.x * std::cos(tw->angular.z)) + (tw->linear.y * std::cos((PI / 2) + tw->angular.z)));
        const double y =
            dt_ * ((tw->linear.x * std::sin(tw->angular.z)) + (tw->linear.y * std::sin((PI / 2) + tw->angular.z)));

        double th = std::atan2(y, x);

        //! When only turning
        if ((tw->linear.y * tw->linear.y) + (tw->linear.x * tw->linear.x) < 0.1 * 0.1)
        {
            if (tw->angular.z > 0)
            {
                th = .2 * PI;
            }
            else if (tw->angular.z < 0)
            {
                th = -.2 * PI;
            }
        }

        //! Limit -.5*PI till .5*PI
        th = std::clamp(th, -.5 * PI, .5 * PI);

        //! At least 1 m
        const double r = std::max(1.0, (y * y) + (x * x));

        goal.target_point.point.x = std::cos(th) * r;
        goal.target_point.point.y = std::sin(th) * r;
        goal.target_point.point.z = 0;

        goal.goal_type = HeadReferenceAction::Goal::LOOKAT;

        goal.priority = PRIORITY;

        goal.pan_vel = VEL;
        goal.tilt_vel = VEL;

        goal.end_time = now().seconds() + 0.2;

        // Send goal
        ac_->async_send_goal(goal);
    }

    double dt_;
    std::string frame_;

    rclcpp_action::Client<HeadReferenceAction>::SharedPtr ac_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CmdVelClient>());
    rclcpp::shutdown();
    return 0;
}
