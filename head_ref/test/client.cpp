#include <head_ref_interfaces/action/head_reference.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/future_return_code.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/rate.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/utilities.hpp>
#include <rclcpp_action/create_client.hpp>

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

using HeadReferenceAction = head_ref_interfaces::action::HeadReference;

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    const std::vector<std::string> args = rclcpp::remove_ros_arguments(argc, argv);

    if (args.size() < 2)
    {
        std::cerr << "Usage: ros2 run head_ref test_client DURATION NODE_NAME FRAME X Y Z PAN TILT TYPE "
                     "[0=pan/tilt,1=lookat] PRIORITY"
                  << std::endl;
        rclcpp::shutdown();
        return 1;
    }

    const auto arg = [&args](std::size_t i, double default_value)
    { return args.size() > i ? std::atof(args[i].c_str()) : default_value; };

    const double TIME = arg(1, 5);
    const std::string NAME = args.size() > 2 ? args[2] : "test_client";
    const std::string FRAME = args.size() > 3 ? args[3] : "map";
    const double X = arg(4, 0);
    const double Y = arg(5, 0);
    const double Z = arg(6, 0);
    const double PAN = arg(7, 0);
    const double TILT = arg(8, 0);
    const bool TYPE = arg(9, 1) != 0;
    const int PRIORITY = static_cast<int>(arg(10, 0));

    std::cout << "NAME: " << NAME << std::endl;
    std::cout << "FRAME: " << FRAME << std::endl;
    std::cout << "(X,Y,Z): " << "(" << X << "," << Y << "," << Z << ")" << std::endl;
    std::cout << "PAN/TILT: " << PAN << ";" << TILT << std::endl;
    std::cout << "TYPE: " << TYPE << std::endl;
    std::cout << "PRIORITY: " << PRIORITY << std::endl;
    std::cout << "DURATION: " << TIME << std::endl;

    auto node = rclcpp::Node::make_shared(NAME);
    auto ac = rclcpp_action::create_client<HeadReferenceAction>(node, "HeadReference");

    if (!ac->wait_for_action_server(std::chrono::seconds(2)))
    {
        RCLCPP_ERROR(node->get_logger(), "Action server 'HeadReference' is not available");
        rclcpp::shutdown();
        return 1;
    }

    // send a goal to the action
    HeadReferenceAction::Goal goal;
    goal.target_point.header.frame_id = FRAME;
    goal.target_point.header.stamp = node->now();
    goal.target_point.point.x = X;
    goal.target_point.point.y = Y;
    goal.target_point.point.z = Z;
    goal.pan = PAN;
    goal.tilt = TILT;
    goal.goal_type = TYPE ? HeadReferenceAction::Goal::LOOKAT : HeadReferenceAction::Goal::PAN_TILT;
    goal.priority = PRIORITY;

    auto goal_handle_future = ac->async_send_goal(goal);
    if (rclcpp::spin_until_future_complete(node, goal_handle_future) != rclcpp::FutureReturnCode::SUCCESS ||
        !goal_handle_future.get())
    {
        RCLCPP_ERROR(node->get_logger(), "Goal was rejected");
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::WallRate r(10);
    const rclcpp::Time t_start = node->now();
    while (rclcpp::ok() && (node->now() - t_start).seconds() < TIME)
    {
        rclcpp::spin_some(node);
        r.sleep();
    }

    auto cancel_future = ac->async_cancel_goal(goal_handle_future.get());
    rclcpp::spin_until_future_complete(node, cancel_future, std::chrono::seconds(2));

    rclcpp::shutdown();
    return 0;
}
