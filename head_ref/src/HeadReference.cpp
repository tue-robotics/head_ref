#include "head_ref/HeadReference.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp_action/create_server.hpp>
#include <rclcpp_action/server.hpp>
#include <rclcpp_action/types.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp> // IWYU pragma: keep
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
// urdf 2.12 added model.hpp and deprecated model.h, which is removed in 2.15
#if __has_include(<urdf/model.hpp>)
#include <urdf/model.hpp>
#else
#include <urdf/model.h>
#endif
#include <urdf_model/types.h>
#include <visualization_msgs/msg/marker.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>

namespace head_ref
{

HeadReference::HeadReference(const rclcpp::NodeOptions& options) : rclcpp::Node("head_ref", options)
{
    RCLCPP_DEBUG(get_logger(), "Init HeadReference");

    RCLCPP_DEBUG(get_logger(), "Constructing listener");
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this);

    // Get tf prefix
    RCLCPP_DEBUG(get_logger(), "Getting parameters");
    tf_prefix_ = declare_parameter<std::string>("tf_prefix", "");
    pan_joint_props_.name = declare_parameter<std::string>("pan_joint_name", "neck_pan_joint");
    tilt_joint_props_.name = declare_parameter<std::string>("tilt_joint_name", "neck_tilt_joint");
    default_pan_ = declare_parameter<double>("default_pan", 0.0);
    default_tilt_ = declare_parameter<double>("default_tilt", 0.0);
    float_topics_ = declare_parameter<bool>("float_topics", false);

    if (!tf_prefix_.empty())
    {
        frame_mount_ = tf_prefix_ + "/" + frame_mount_;
        frame_neck_ = tf_prefix_ + "/" + frame_neck_;
        frame_head_ = tf_prefix_ + "/" + frame_head_;
    }

    // ROS publishers
    RCLCPP_DEBUG(get_logger(), "Creating reference publisher");
    if (float_topics_)
    {
        pan_pub_ = create_publisher<std_msgs::msg::Float64>("pan_controller/command", 1);
        tilt_pub_ = create_publisher<std_msgs::msg::Float64>("tilt_controller/command", 1);
    }
    else
    {
        head_pub_ = create_publisher<sensor_msgs::msg::JointState>("neck/references", 50);
    }
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("~/head_target_marker", 1);

    // ROS subscribers
    RCLCPP_DEBUG(get_logger(), "Creating subscribers");
    // measurements @ 100 Hz will need a queue of 100/25=4
    measurement_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "neck/measurements",
        5,
        [this](const sensor_msgs::msg::JointState::ConstSharedPtr& msg) { measurementCallback(msg); });
    // The robot description is published once by robot_state_publisher, latched
    robot_description_sub_ = create_subscription<std_msgs::msg::String>(
        "robot_description",
        rclcpp::QoS(1).transient_local().reliable(),
        [this](const std_msgs::msg::String::ConstSharedPtr& msg) { robotDescriptionCallback(msg); });

    timer_ = create_wall_timer(std::chrono::milliseconds(40), [this] { generateReferences(); }); // 25 Hz
}

HeadReference::~HeadReference()
{
    // End the remaining goals before their handles are destroyed. A handle that is destroyed while its goal is still
    // active ends it itself, which throws when the action server already dropped the goal (on shutdown) and terminates
    // the process. Here the goal is ended too, only the publishing of the result fails, so that is caught.
    for (const std::shared_ptr<GoalHandle>& gh : goal_handles_)
    {
        try
        {
            if (gh->is_active())
            {
                auto result = std::make_shared<HeadReferenceAction::Result>();
                result->error = "head_ref is shutting down";
                gh->abort(result);
            }
        }
        catch (const std::exception& e)
        {
            RCLCPP_DEBUG(get_logger(), "Could not publish the result of a goal aborted on shutdown: %s", e.what());
        }
    }
    goal_handles_.clear();
}

void HeadReference::robotDescriptionCallback(const std_msgs::msg::String::ConstSharedPtr& msg)
{
    RCLCPP_DEBUG(get_logger(), "Getting joints info");
    joints_info_valid_ = getJointsInfo(msg->data);
    if (!joints_info_valid_ || as_)
    {
        return;
    }

    // The action server is only offered once the joint limits are known
    RCLCPP_DEBUG(get_logger(), "Starting action server");
    as_ = rclcpp_action::create_server<HeadReferenceAction>(
        this,
        "~/action_server",
        [this](const rclcpp_action::GoalUUID& uuid, const std::shared_ptr<const HeadReferenceAction::Goal>& goal)
        { return handleGoal(uuid, goal); },
        [this](const std::shared_ptr<GoalHandle>& gh) { return handleCancel(gh); },
        [this](const std::shared_ptr<GoalHandle>& gh) { handleAccepted(gh); });
}

void HeadReference::measurementCallback(const sensor_msgs::msg::JointState::ConstSharedPtr& msg)
{
    RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 1000, "Received joint measurement");
    for (unsigned int i = 0; i < msg->name.size() && i < msg->position.size(); ++i)
    {
        if (msg->name[i] == pan_joint_props_.name)
        {
            RCLCPP_DEBUG_STREAM_THROTTLE(
                get_logger(), *get_clock(), 1000, "Updating neck pan joint to " << msg->position[i]);
            current_pan_ = msg->position[i];
        }
        else if (msg->name[i] == tilt_joint_props_.name)
        {
            RCLCPP_DEBUG_STREAM_THROTTLE(
                get_logger(), *get_clock(), 1000, "Updating neck tilt joint to " << msg->position[i]);
            current_tilt_ = msg->position[i];
        }
    }
}

rclcpp_action::GoalResponse HeadReference::handleGoal(const rclcpp_action::GoalUUID& /*uuid*/,
                                                      const std::shared_ptr<const HeadReferenceAction::Goal>& goal)
{
    RCLCPP_DEBUG_STREAM(get_logger(), "HR: Goal Callback of priority " << static_cast<int>(goal->priority));
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void HeadReference::handleAccepted(const std::shared_ptr<GoalHandle>& gh)
{
    const auto goal = gh->get_goal();

    // ROBOCUP HACK
    if (goal->goal_type == HeadReferenceAction::Goal::LOOKAT_AND_FREEZE)
    {
        // Update pan and tilt
        targetToPanTilt(goal->target_point, lookat_and_freeze_goal_.pan, lookat_and_freeze_goal_.tilt);
    }

    // abort goal with same priority
    abortGoalWithSamePriority(goal->priority);

    // Push back goal handle
    goal_handles_.push_back(gh);

    // Sort goal handles on priority
    std::ranges::stable_sort(goal_handles_,
                             [](const std::shared_ptr<GoalHandle>& a, const std::shared_ptr<GoalHandle>& b)
                             { return a->get_goal()->priority < b->get_goal()->priority; });
}

void HeadReference::abortGoalWithSamePriority(unsigned int priority)
{
    for (auto it = goal_handles_.begin(); it != goal_handles_.end(); ++it)
    {
        if ((*it)->get_goal()->priority == priority)
        {
            auto result = std::make_shared<HeadReferenceAction::Result>();
            result->error = "Client with same priority registered.";
            RCLCPP_DEBUG_STREAM(get_logger(),
                                "HR: Client with same priority " << priority << " registered. Aborting old client.");
            (*it)->abort(result);
            goal_handles_.erase(it);
            return;
        }
    }
}

void HeadReference::checkTimeOuts()
{
    const double now_sec = now().seconds();
    for (auto it = goal_handles_.begin(); it != goal_handles_.end();)
    {
        const double end_time = (*it)->get_goal()->end_time;

        if (end_time > 0 && now_sec > end_time)
        {
            auto result = std::make_shared<HeadReferenceAction::Result>();
            result->error = "TimeOut exceeded!";
            (*it)->abort(result);
            it = goal_handles_.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

rclcpp_action::CancelResponse HeadReference::handleCancel(const std::shared_ptr<GoalHandle>& gh)
{
    RCLCPP_DEBUG_STREAM(get_logger(),
                        "HR: Cancel callback with priority " << static_cast<int>(gh->get_goal()->priority));
    // The goal is removed and marked as canceled in the next cycle, see finishCanceledGoals
    return rclcpp_action::CancelResponse::ACCEPT;
}

void HeadReference::finishCanceledGoals()
{
    for (auto it = goal_handles_.begin(); it != goal_handles_.end();)
    {
        if ((*it)->is_canceling())
        {
            (*it)->canceled(std::make_shared<HeadReferenceAction::Result>());
            it = goal_handles_.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void HeadReference::generateReferences()
{
    if (!joints_info_valid_)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for a valid robot_description");
        return;
    }

    finishCanceledGoals();
    checkTimeOuts();

    HeadReferenceAction::Goal goal;

    if (!goal_handles_.empty())
    {
        // Take the highest priority goal
        const std::shared_ptr<GoalHandle> gh = goal_handles_.front();
        goal = *gh->get_goal();

        if (goal.goal_type == HeadReferenceAction::Goal::LOOKAT ||
            goal.goal_type == HeadReferenceAction::Goal::LOOKAT_AND_FREEZE)
        {
            // Update pan and tilt, using the latest transforms
            goal.target_point.header.stamp = builtin_interfaces::msg::Time();
            double pan_goal = 0.0;
            double tilt_goal = 0.0;
            if (!targetToPanTilt(goal.target_point, pan_goal, tilt_goal))
            {
                auto result = std::make_shared<HeadReferenceAction::Result>();
                result->error = "Could not transform the target point";
                gh->abort(result);
                goal_handles_.erase(goal_handles_.begin());
                return;
            }

            goal.pan = limitReferences(pan_joint_props_, pan_goal * pan_joint_props_.direction);
            goal.tilt = limitReferences(tilt_joint_props_, tilt_goal * tilt_joint_props_.direction);
            publishMarker(goal.target_point);
        }
        else if (goal.goal_type == HeadReferenceAction::Goal::PAN_TILT)
        {
            goal.pan = limitReferences(pan_joint_props_, goal.pan * pan_joint_props_.direction);
            goal.tilt = limitReferences(tilt_joint_props_, goal.tilt * tilt_joint_props_.direction);
        }

        // Check whether we are there
        auto fb = std::make_shared<HeadReferenceAction::Feedback>();
        const double pan_error = goal.pan - current_pan_;
        const double tilt_error = goal.tilt - current_tilt_;
        if (std::fabs(pan_error) < goal_error_tolerance_ && std::fabs(tilt_error) < goal_error_tolerance_)
        {
            fb->at_setpoint = true;
            gh->publish_feedback(fb);
            return;
        }

        RCLCPP_DEBUG_STREAM_THROTTLE(
            get_logger(), *get_clock(), 1000, "Pan error: " << pan_error << ", tilt error: " << tilt_error);
        fb->at_setpoint = false;
        gh->publish_feedback(fb);
    }
    else
    {
        goal.goal_type = HeadReferenceAction::Goal::PAN_TILT;
        goal.pan = default_pan_;
        goal.tilt = default_tilt_;
    }

    RCLCPP_DEBUG_THROTTLE(
        get_logger(), *get_clock(), 1000, "Current head goal (pan/tilt): %.3f,%.3f", goal.pan, goal.tilt);

    // ROBOCUP HACK
    if (goal.goal_type == HeadReferenceAction::Goal::LOOKAT_AND_FREEZE)
    {
        goal = lookat_and_freeze_goal_;
        goal.goal_type = HeadReferenceAction::Goal::PAN_TILT;
        goal.pan = limitReferences(pan_joint_props_, goal.pan * pan_joint_props_.direction);
        goal.tilt = limitReferences(tilt_joint_props_, goal.tilt * tilt_joint_props_.direction);
        goal.tilt_vel = 1.0;
        goal.pan_vel = 1.0;
    }

    publishReferences(goal);
}

double HeadReference::limitReferences(const JointProps& props, double reference)
{
    if (reference < props.lower || reference > props.upper)
    {
        RCLCPP_WARN_STREAM_THROTTLE(get_logger(),
                                    *get_clock(),
                                    1000,
                                    "Reference for joint " << props.name << " (" << reference << ") exceeds limits ("
                                                           << props.lower << ", " << props.upper << "), overwriting");
        return std::clamp(reference, props.lower, props.upper);
    }
    return reference;
}

void HeadReference::publishReferences(const HeadReferenceAction::Goal& goal)
{
    // Publish angles over ROS
    if (float_topics_)
    {
        // Populate msgs
        std_msgs::msg::Float64 pan_ref;
        std_msgs::msg::Float64 tilt_ref;
        pan_ref.data = goal.pan;
        tilt_ref.data = goal.tilt;

        pan_pub_->publish(pan_ref);
        tilt_pub_->publish(tilt_ref);
    }
    else
    {
        // Populate msg
        sensor_msgs::msg::JointState head_ref;
        head_ref.name = {pan_joint_props_.name, tilt_joint_props_.name};
        head_ref.position = {goal.pan, goal.tilt};
        head_ref.velocity = {goal.pan_vel, goal.tilt_vel};

        head_pub_->publish(head_ref);
    }
}

bool HeadReference::targetToPanTilt(const geometry_msgs::msg::PointStamped& target, double& pan, double& tilt)
{
    geometry_msgs::msg::PointStamped target_mount;
    geometry_msgs::msg::PointStamped target_neck;
    double mount_to_neck = 0.0;
    double neck_to_head_vert = 0.0;
    try
    {
        target_mount = tf_buffer_->transform(target, frame_mount_);
        target_neck = tf_buffer_->transform(target, frame_neck_);
        mount_to_neck =
            tf_buffer_->lookupTransform(frame_mount_, frame_neck_, tf2::TimePointZero).transform.translation.x;
        neck_to_head_vert =
            tf_buffer_->lookupTransform(frame_neck_, frame_head_, tf2::TimePointZero).transform.translation.z;
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_ERROR(get_logger(), "%s", ex.what());
        return false;
    }

    const geometry_msgs::msg::Point& p_mount = target_mount.point;
    const geometry_msgs::msg::Point& p_neck = target_neck.point;

    pan = -std::atan2(p_mount.y, p_mount.z);

    const double neck_to_target = std::sqrt((p_neck.x * p_neck.x) + (p_neck.y * p_neck.y) + (p_neck.z * p_neck.z));

    const double target_to_neck_vert = p_mount.x - mount_to_neck;

    const double head_mount_to_target_flat = std::sqrt((p_mount.y * p_mount.y) + (p_mount.z * p_mount.z));

    const double tilt_basic = -std::atan(target_to_neck_vert / head_mount_to_target_flat);
    const double tilt_camera_offset_correction = std::asin(neck_to_head_vert / neck_to_target);

    tilt = tilt_basic + tilt_camera_offset_correction;

    return true;
}

bool HeadReference::getJointsInfo(const std::string& urdf_xml)
{
    urdf::Model model;
    if (!model.initString(urdf_xml))
    {
        RCLCPP_ERROR(get_logger(), "Cannot parse the URDF model from robot_description");
        return false;
    }

    return getJointInfo(model, pan_joint_props_) && getJointInfo(model, tilt_joint_props_);
}

bool HeadReference::getJointInfo(const urdf::Model& model, JointProps& props)
{
    // Get joint info from urdf model
    const urdf::JointConstSharedPtr joint_ptr = model.getJoint(props.name);
    if (joint_ptr == nullptr)
    {
        RCLCPP_ERROR_STREAM(get_logger(), "Could not get joint '" << props.name << "' from the urdf model");
        return false;
    }

    // Get joint limits from joint info
    if (joint_ptr->limits == nullptr)
    {
        RCLCPP_ERROR_STREAM(get_logger(), "Joint '" << props.name << "' has no limits in the urdf model");
        return false;
    }
    props.lower = joint_ptr->limits->lower;
    props.upper = joint_ptr->limits->upper;

    // Get direction from joint info
    if (joint_ptr->axis.x > 0.99 || joint_ptr->axis.y > 0.99 || joint_ptr->axis.z > 0.99)
    {
        props.direction = 1.0;
    }
    else if (joint_ptr->axis.x < -0.99 || joint_ptr->axis.y < -0.99 || joint_ptr->axis.z < -0.99)
    {
        props.direction = -1.0;
    }
    else
    {
        RCLCPP_ERROR_STREAM(get_logger(),
                            "Don't know how to define the direction of joint "
                                << props.name << " (this is not supported), "
                                << "axis of rotation should coincide with one of the principle axes "
                                   "(x, y, z, -x, -y, -z) of the joint");
        return false;
    }

    RCLCPP_INFO_STREAM(get_logger(),
                       "Limits for " << props.name << ": " << props.lower << ", " << props.upper
                                     << ", direction: " << props.direction);

    // All is well
    return true;
}

void HeadReference::publishMarker(const geometry_msgs::msg::PointStamped& target)
{
    // create marker object
    visualization_msgs::msg::Marker marker;

    // Set the frame ID and timestamp.
    marker.header.frame_id = target.header.frame_id;
    marker.header.stamp = now();

    marker.ns = "head_target";
    marker.id = 0;

    // Set the marker type.
    marker.type = visualization_msgs::msg::Marker::SPHERE;

    // Set the marker action.
    marker.action = visualization_msgs::msg::Marker::ADD;

    // Set the pose of the marker, the orientation defaults to identity
    marker.pose.position = target.point;

    // Set the scale of the marker -- 1x1x1 here means 1m on a side
    marker.scale.x = 0.08;
    marker.scale.y = 0.08;
    marker.scale.z = 0.08;

    // Set the color -- be sure to set alpha to something non-zero!
    marker.color.r = 1.0F;
    marker.color.g = 0.0F;
    marker.color.b = 1.0F;
    marker.color.a = 0.6F;

    // Publish the marker
    marker_pub_->publish(marker);
}

} // namespace head_ref

RCLCPP_COMPONENTS_REGISTER_NODE(head_ref::HeadReference)
