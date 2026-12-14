#include <geometry_msgs/msg/twist.hpp>
#include <head_ref_interfaces/action/head_reference.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>
#include <rclcpp/utilities.hpp>
#include <rclcpp_action/client.hpp>
#include <rclcpp_action/client_goal_handle.hpp>
#include <rclcpp_action/create_client.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

using HeadReferenceAction = head_ref_interfaces::action::HeadReference;
using GoalHandle = rclcpp_action::ClientGoalHandle<HeadReferenceAction>;

/**
 * @brief Cycles the head through a list of pan/tilt or look at states, while the base is not driving
 */
class LookAroundClient : public rclcpp::Node
{
public:
    LookAroundClient() : rclcpp::Node("look_around_client"), last_cmd_vel_(0, 0, get_clock()->get_clock_type())
    {
        const double duration = declare_parameter<double>("duration", 3.0);
        priority_ = static_cast<int>(declare_parameter<std::int64_t>("priority", 10));
        pan_vel_ = declare_parameter<double>("pan_vel", .5);
        tilt_vel_ = declare_parameter<double>("tilt_vel", .5);
        cmd_vel_timeout_ = declare_parameter<double>("cmd_vel_timeout", 10.0);
        xs_ = declare_parameter<std::vector<double>>("states.x", std::vector<double>{});
        ys_ = declare_parameter<std::vector<double>>("states.y", std::vector<double>{});
        zs_ = declare_parameter<std::vector<double>>("states.z", std::vector<double>{});
        pans_ = declare_parameter<std::vector<double>>("states.pan", std::vector<double>{});
        tilts_ = declare_parameter<std::vector<double>>("states.tilt", std::vector<double>{});
        frame_id_ = declare_parameter<std::string>("frame_id", "");

        sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 1, [this](const geometry_msgs::msg::Twist::ConstSharedPtr&) { last_cmd_vel_ = now(); });

        RCLCPP_INFO(get_logger(),
                    "Look around client initialized on priority %d with velocity (%3f,%3f)",
                    priority_,
                    pan_vel_,
                    tilt_vel_);

        std::function<void()> callback;
        if (!xs_.empty() && xs_.size() == ys_.size() && xs_.size() == zs_.size())
        {
            if (frame_id_.empty())
            {
                RCLCPP_ERROR(get_logger(), "Please specify the frame_id for the head_look_around_client");
                return;
            }
            callback = [this] { lookAtCallback(); };
        }
        else if (!pans_.empty() && pans_.size() == tilts_.size())
        {
            callback = [this] { panTiltCallback(); };
        }
        else
        {
            RCLCPP_ERROR(get_logger(), "Please specify states.pan and states.tilt of the same length.");
            return;
        }

        ac_ = rclcpp_action::create_client<HeadReferenceAction>(this, "head_ref/action_server");
        timer_ = create_wall_timer(std::chrono::duration<double>(duration), callback);
    }

    /**
     * @brief valid Whether the parameters were valid, so the client is running
     */
    bool valid() const { return static_cast<bool>(timer_); }

private:
    /**
     * @brief Cancels the last goal if the base was driving recently
     * @return true if the base was driving recently
     */
    bool cancelIfDriving()
    {
        if ((now() - last_cmd_vel_).seconds() >= cmd_vel_timeout_)
        {
            return false;
        }

        if (last_goal_)
        {
            ac_->async_cancel_goal(last_goal_);
            last_goal_.reset();
        }
        return true;
    }

    void sendGoal(const HeadReferenceAction::Goal& goal)
    {
        if (!ac_->action_server_is_ready())
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Head reference action server is not available");
            return;
        }

        rclcpp_action::Client<HeadReferenceAction>::SendGoalOptions options;
        options.goal_response_callback = [this](const GoalHandle::SharedPtr& gh) { last_goal_ = gh; };
        ac_->async_send_goal(goal, options);
    }

    void panTiltCallback()
    {
        if (cancelIfDriving())
        {
            return;
        }

        // send a goal to the action
        HeadReferenceAction::Goal goal;

        goal.goal_type = HeadReferenceAction::Goal::PAN_TILT;
        goal.priority = priority_;
        goal.pan_vel = pan_vel_;
        goal.tilt_vel = tilt_vel_;
        goal.pan = pans_[state_];
        goal.tilt = tilts_[state_];

        sendGoal(goal);

        state_ = (state_ + 1) % pans_.size();
    }

    void lookAtCallback()
    {
        if (cancelIfDriving())
        {
            return;
        }

        // send a goal to the action
        HeadReferenceAction::Goal goal;

        goal.target_point.point.x = xs_[state_];
        goal.target_point.point.y = ys_[state_];
        goal.target_point.point.z = zs_[state_];
        goal.target_point.header.frame_id = frame_id_;

        goal.goal_type = HeadReferenceAction::Goal::LOOKAT;
        goal.priority = priority_;
        goal.pan_vel = pan_vel_;
        goal.tilt_vel = tilt_vel_;

        sendGoal(goal);

        state_ = (state_ + 1) % xs_.size();
    }

    int priority_;
    double pan_vel_, tilt_vel_, cmd_vel_timeout_;
    std::vector<double> pans_, tilts_;
    std::vector<double> xs_, ys_, zs_;
    std::string frame_id_;
    std::size_t state_ = 0;
    rclcpp::Time last_cmd_vel_;

    rclcpp_action::Client<HeadReferenceAction>::SharedPtr ac_;
    GoalHandle::SharedPtr last_goal_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto client = std::make_shared<LookAroundClient>();
    if (!client->valid())
    {
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::spin(client);
    rclcpp::shutdown();
    return 0;
}
