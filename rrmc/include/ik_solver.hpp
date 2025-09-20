#ifndef IK_SOLVER_HPP_
#define IK_SOLVER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainiksolverpos_nr_jl.hpp>      
#include <kdl/frames.hpp>
#include <kdl/jntarrayvel.hpp>
#include <kdl/framevel.hpp>
#include <kdl/jntarray.hpp>                    

#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <tuple>
#include <memory>


#include <libreflexxestype2/TypeIIRMLPosition.h>
#include <libreflexxestype2/RMLPositionInputParameters.h>
#include <libreflexxestype2/RMLPositionOutputParameters.h>
#include <libreflexxestype2/RMLPositionFlags.h>
#include <libreflexxestype2/ReflexxesAPI.h>

class IKSolver : public rclcpp::Node {
private:
    // ROS2 components
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_sub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr joint_velocity_pub;
    rclcpp::TimerBase::SharedPtr control_timer_;
    
    // Trajectory visualization publishers
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr trajectory_pos_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr trajectory_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr trajectory_acc_pub_;
    
    // TF2 for coordinate transformations
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // KDL components
    KDL::Chain chain;
    KDL::ChainFkSolverPos_recursive* fk_solver = nullptr;
    KDL::ChainIkSolverVel_pinv* ik_solver = nullptr;
    KDL::ChainIkSolverPos_NR_JL* ik_pos_solver = nullptr;  
    KDL::JntArrayVel current_joint_state;
    
    // Joint limits for IK solver
    KDL::JntArray joint_min_limits_;
    KDL::JntArray joint_max_limits_;

    // Parameters and state
    std::string base_frame;
    std::string tool_frame;
    double tolerance;
    size_t dof_;
    bool desired_position_received;
    bool joint_state_received_;
    bool new_target_received_;
    geometry_msgs::msg::PoseStamped target_pose;
    
    // IK solver parameters
    int max_ik_iterations_;
    double ik_tolerance_;

    // Reflexxes components
    std::unique_ptr<TypeIIRMLPosition> reflexxes_profile_;
    std::unique_ptr<RMLPositionInputParameters> reflexxes_input_;
    std::unique_ptr<RMLPositionOutputParameters> reflexxes_output_;
    std::unique_ptr<RMLPositionFlags> reflexxes_flags_;

public:
    IKSolver(const std::string& name);
    
    // Callback methods
    void clickedPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void controlLoop();  // Main Reflexxes control loop

    // IK solving methods
    void computeJointVelocities();  
    bool solveIKToJointTarget(const geometry_msgs::msg::PointStamped& point);  
    
    // Coordinate transformation method
    bool transformPointToBaseFrame(const geometry_msgs::msg::PointStamped& input_point, 
                                  geometry_msgs::msg::PointStamped& output_point);

    // Utility methods
    std::tuple<double, double, double, double> calculatePoseDifference(const KDL::Frame& current_pose);
    KDL::Twist computeTwist(double dx, double dy, double dz);
    void resetVelocities();
    void publishVelocities();
    
    // Reflexxes methods
    void initializeReflexes();
    void publishTrajectoryData();  
    
    // Joint limits loading methods for your specific YAML format
    bool loadJointLimitsFromYAML();
    void setDefaultJointLimits();
    void printJointLimitsDebugInfo();  
};

#endif // IK_SOLVER_HPP_