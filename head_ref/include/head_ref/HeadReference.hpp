#ifndef HEAD_REF_HEAD_REFERENCES_HPP_
#define HEAD_REF_HEAD_REFERENCES_HPP_

#include <geometry_msgs/msg/point_stamped.hpp>
#include <head_ref_interfaces/action/head_reference.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>
#include <rclcpp_action/server.hpp>
#include <rclcpp_action/server_goal_handle.hpp>
#include <rclcpp_action/types.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <memory>
#include <string>
#include <vector>

namespace urdf
{
class Model; // Forward declare urdf model class
}

namespace head_ref
{

struct JointProps
{
    std::string name;
    double lower = 0.0;
    double upper = 0.0;
    double direction = 1.0;
};

class HeadReference : public rclcpp::Node
{
public:
    using HeadReferenceAction = head_ref_interfaces::action::HeadReference;
    using GoalHandle = rclcpp_action::ServerGoalHandle<HeadReferenceAction>;

    explicit HeadReference(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~HeadReference() override;

    HeadReference(const HeadReference&) = delete;
    HeadReference& operator=(const HeadReference&) = delete;
    HeadReference(HeadReference&&) = delete;
    HeadReference& operator=(HeadReference&&) = delete;

    void generateReferences();

private:
    rclcpp_action::GoalResponse handleGoal(const rclcpp_action::GoalUUID& uuid,
                                           const std::shared_ptr<const HeadReferenceAction::Goal>& goal);
    rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle>& gh);
    void handleAccepted(const std::shared_ptr<GoalHandle>& gh);

    void measurementCallback(const sensor_msgs::msg::JointState::ConstSharedPtr& msg);
    void robotDescriptionCallback(const std_msgs::msg::String::ConstSharedPtr& msg);

    void abortGoalWithSamePriority(unsigned int priority);

    bool targetToPanTilt(const geometry_msgs::msg::PointStamped& target, double& pan, double& tilt);
    void publishMarker(const geometry_msgs::msg::PointStamped& target);

    /**
     * @brief finishCanceledGoals Removes the goals of which a cancel was accepted and marks them as canceled
     */
    void finishCanceledGoals();

    void checkTimeOuts();

    /**
     * @brief getJointsInfo gets joint limits etc. from the urdf model for all joints
     * @param urdf_xml robot description
     * @return success or failure
     */
    bool getJointsInfo(const std::string& urdf_xml);

    /**
     * @brief getJointInfo updates the props of the joint
     * @param model urdf model to get the data from
     * @param props Joint info to be updated
     * @return success or failure
     */
    bool getJointInfo(const urdf::Model& model, JointProps& props);

    /**
     * @brief limitReferences Saturates a reference value
     * @param props joint properties of the relevant joint
     * @param reference value to be limited
     * @return limited value
     */
    double limitReferences(const JointProps& props, double reference);

    /**
     * @brief publishReferences publishes the references of the goal
     * @param goal goal to publish
     */
    void publishReferences(const HeadReferenceAction::Goal& goal);

    rclcpp_action::Server<HeadReferenceAction>::SharedPtr as_;
    std::vector<std::shared_ptr<GoalHandle>> goal_handles_;

    bool float_topics_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr head_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pan_pub_, tilt_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr measurement_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    double current_pan_ = 0.0, current_tilt_ = 0.0, goal_error_tolerance_ = 0.05;

    std::string tf_prefix_;
    std::string frame_mount_ = "head_mount";
    std::string frame_neck_ = "neck_tilt";
    std::string frame_head_ = "top_kinect/openni_camera";

    /// Joint properties
    JointProps pan_joint_props_, tilt_joint_props_;
    bool joints_info_valid_ = false;

    double default_pan_, default_tilt_;

    HeadReferenceAction::Goal lookat_and_freeze_goal_;
};

} // namespace head_ref

#endif /* HEAD_REF_HEAD_REFERENCES_HPP_ */
