#include "ik_solver.hpp"
#include <tf2_kdl/tf2_kdl.hpp>

IKSolver::IKSolver(const std::string& name) : Node(name) {
    this->declare_parameter<std::string>("base_frame", "lbr_link_0");
    this->declare_parameter<std::string>("tool_frame", "lbr_link_ee");
    this->declare_parameter<double>("tolerance", 0.01);

    this->get_parameter("base_frame", base_frame);
    this->get_parameter("tool_frame", tool_frame);
    this->get_parameter("tolerance", tolerance);

    rclcpp::ParameterValue new_string = declare_parameter( "robot_description",
        rclcpp::ParameterType::PARAMETER_STRING );

    std::string robot_description = new_string.get<std::string>();

    KDL::Tree tree;
    desired_position_received = false;
    if (kdl_parser::treeFromString(robot_description, tree)) {
        if (tree.getChain(base_frame, tool_frame, chain)) {
            fk_solver = new KDL::ChainFkSolverPos_recursive(chain);
            ik_solver = new KDL::ChainIkSolverVel_pinv(chain);
        } else {
            RCLCPP_ERROR(this->get_logger(), "Failed to parse chain from %s to %s", base_frame.c_str(), tool_frame.c_str());
            return;
        }
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse robot description into tree.");
        return;
    }

    joint_state_sub = this->create_subscription<sensor_msgs::msg::JointState>(
        "/lbr/joint_states", 10, 
        std::bind(&IKSolver::jointStateCallback, this, std::placeholders::_1));

    clicked_point_sub = this->create_subscription<geometry_msgs::msg::PointStamped>(
        "/clicked_point", 10, 
        std::bind(&IKSolver::clickedPointCallback, this, std::placeholders::_1));

    joint_velocity_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/lbr/joint_velocities/commands", 10);
}

void IKSolver::clickedPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
    target_pose.pose.position.x = msg->point.x;
    target_pose.pose.position.y = msg->point.y;
    target_pose.pose.position.z = msg->point.z;
    desired_position_received = true;
}

void IKSolver::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (desired_position_received && fk_solver != NULL && ik_solver != NULL) {
        KDL::JntArray q(msg->position.size());
        for (size_t i = 0; i < msg->position.size(); ++i) {
            q(i) = msg->position[i];
        }
        current_joint_state = KDL::JntArrayVel(q); 

        computeJointVelocities(); 
    } else {
        // RCLCPP_ERROR(this->get_logger(), "Desired position not received or solver(s) not initialized.");
    }
}

void IKSolver::computeJointVelocities() {
    KDL::Frame current_pose;
    if(fk_solver->JntToCart(current_joint_state.q, current_pose) < 0){
        RCLCPP_ERROR(get_logger(), "Invalid point, forward kinematics cannot be computed.");
        resetVelocities();
        return;
    }

    auto [dx, dy, dz, distance] = calculatePoseDifference(current_pose);
    if(distance < tolerance){
        resetVelocities();
        desired_position_received = false;
    } else {
        KDL::Twist twist = computeTwist(dx, dy, dz);
        if(ik_solver->CartToJnt(current_joint_state.q, twist, current_joint_state.qdot) < 0){
            RCLCPP_ERROR(get_logger(), "Invalid point, inverse kinematics cannot be computed.");
            resetVelocities();
        } else {
            publishVelocities();
        }
    }
}

std::tuple<double, double, double, double> IKSolver::calculatePoseDifference(const KDL::Frame& current_pose) {
    double dx = target_pose.pose.position.x - current_pose.p.x();
    double dy = target_pose.pose.position.y - current_pose.p.y();
    double dz = target_pose.pose.position.z - current_pose.p.z();
    double distance = sqrt(dx*dx + dy*dy + dz*dz);
    return {dx, dy, dz, distance};
}

void IKSolver::resetVelocities() {
    current_joint_state.qdot.data.setZero();
    auto msg = std::make_unique<std_msgs::msg::Float64MultiArray>();
    for (size_t i = 0; i < current_joint_state.qdot.data.size(); i++) {
        msg->data.push_back(0.0);
    }
    joint_velocity_pub->publish(std::move(msg));
}

KDL::Twist IKSolver::computeTwist(double dx, double dy, double dz) {
    KDL::Twist twist;
    twist.vel.x(dx);
    twist.vel.y(dy);
    twist.vel.z(dz);
    twist.rot.Zero();
    return twist;
}

void IKSolver::publishVelocities() {
    auto msg = std::make_unique<std_msgs::msg::Float64MultiArray>();
    for (size_t i = 0; i < current_joint_state.qdot.data.size(); i++) {
        msg->data.push_back(current_joint_state.qdot(i));
    }
    joint_velocity_pub->publish(std::move(msg));
}

