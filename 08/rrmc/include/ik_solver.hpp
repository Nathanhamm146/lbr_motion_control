#ifndef IK_SOLVER_HPP_
#define IK_SOLVER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tuple>

class IKSolver : public rclcpp::Node {
private:
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_sub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr joint_velocity_pub;

    KDL::Chain chain;
    KDL::ChainFkSolverPos_recursive* fk_solver = nullptr;
    KDL::ChainIkSolverVel_pinv* ik_solver = nullptr;
    KDL::JntArrayVel current_joint_state;

    std::string base_frame;
    std::string tool_frame;

    double tolerance;
    bool desired_position_received;

    geometry_msgs::msg::PoseStamped target_pose;

public:
    IKSolver(const std::string& name);
    void clickedPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void computeJointVelocities();
    std::tuple<double, double, double, double> calculatePoseDifference(const KDL::Frame& current_pose);
    void resetVelocities();
    KDL::Twist computeTwist(double dx, double dy, double dz);
    void publishVelocities();
};

#endif 
