#include "ik_solver.hpp"
#include <tf2_kdl/tf2_kdl.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

const int RML_WORKING_CONST = 0;
const int RML_FINAL_STATE_REACHED_CONST = 1;

IKSolver::IKSolver(const std::string& name) : Node(name) {
    this->declare_parameter<std::string>("base_frame", "lbr_link_0");
    this->declare_parameter<std::string>("tool_frame", "lbr_link_ee");
    this->declare_parameter<double>("tolerance", 0.01);
    this->declare_parameter<int>("max_ik_iterations", 100);
    this->declare_parameter<double>("ik_tolerance", 1e-6);

    this->get_parameter("base_frame", base_frame);
    this->get_parameter("tool_frame", tool_frame);
    this->get_parameter("tolerance", tolerance);
    this->get_parameter("max_ik_iterations", max_ik_iterations_);
    this->get_parameter("ik_tolerance", ik_tolerance_);

    
    std::vector<std::string> joint_names = {"A1", "A2", "A3", "A4", "A5", "A6", "A7"};
    
    for (const auto& joint : joint_names) {
        this->declare_parameter<double>(joint + ".lower", -170.0);
        this->declare_parameter<double>(joint + ".upper", 170.0);
        this->declare_parameter<double>(joint + ".velocity", 100.0);
        this->declare_parameter<double>(joint + ".effort", 200.0);
    }

    rclcpp::ParameterValue new_string = declare_parameter( "robot_description",
        rclcpp::ParameterType::PARAMETER_STRING );

    std::string robot_description = new_string.get<std::string>();

    KDL::Tree tree;
    desired_position_received = false;
    joint_state_received_ = false;
    new_target_received_ = false;

    // Initialize TF2 buffer and listener for coordinate transformations
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    if (kdl_parser::treeFromString(robot_description, tree)) {
        if (tree.getChain(base_frame, tool_frame, chain)) {
            fk_solver = new KDL::ChainFkSolverPos_recursive(chain);
            ik_solver = new KDL::ChainIkSolverVel_pinv(chain);
            
            dof_ = chain.getNrOfJoints();
            
            // Load joint limits from parameters 
            if (!loadJointLimitsFromYAML()) {
                RCLCPP_ERROR(this->get_logger(), "Failed to load joint limits");
                return;
            }
            
            // Print loaded joint limits
            printJointLimitsDebugInfo();
            
            // Create proper position IK solver for iterative solving
            ik_pos_solver = new KDL::ChainIkSolverPos_NR_JL(
                chain,
                joint_min_limits_,
                joint_max_limits_,
                *fk_solver,
                *ik_solver,
                max_ik_iterations_,
                ik_tolerance_
            );
            
            RCLCPP_INFO(this->get_logger(), "Successfully created kinematic chain from %s to %s with %zu joints", 
                       base_frame.c_str(), tool_frame.c_str(), dof_);
            
            // Initialize Reflexxes after successful KDL setup
            initializeReflexes();
            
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

    // Create trajectory visualization publishers
    trajectory_pos_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/trajectory/positions", 10);
    trajectory_vel_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/trajectory/velocities", 10);
    trajectory_acc_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/trajectory/accelerations", 10);

    // Control timer for Reflexxes
    control_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10),  // 100Hz control loop
        std::bind(&IKSolver::controlLoop, this));

    RCLCPP_INFO(this->get_logger(), "IK Solver with Reflexxes and proper IK solving initialized successfully");
}

void IKSolver::initializeReflexes() {
    // Initialize Reflexxes 
    double cycle_time = 0.01;  // 100Hz
    
    // Create TypeIIRMLPosition object
    reflexxes_profile_ = std::make_unique<TypeIIRMLPosition>(dof_, cycle_time);
    
    // Create input and output parameters
    reflexxes_input_ = std::make_unique<RMLPositionInputParameters>(dof_);
    reflexxes_output_ = std::make_unique<RMLPositionOutputParameters>(dof_);
    reflexxes_flags_ = std::make_unique<RMLPositionFlags>();

    // Set constraints for safety
    for (size_t i = 0; i < dof_; ++i) {
        reflexxes_input_->MaxVelocityVector->VecData[i] = 0.5;      // 0.5 rad/s
        reflexxes_input_->MaxAccelerationVector->VecData[i] = 1.0;  // 1.0 rad/s²
        reflexxes_input_->SelectionVector->VecData[i] = true;
        
        // Initialize current state
        reflexxes_input_->CurrentPositionVector->VecData[i] = 0.0;
        reflexxes_input_->CurrentVelocityVector->VecData[i] = 0.0;
        reflexxes_input_->CurrentAccelerationVector->VecData[i] = 0.0;
        
        // Initialize target state
        reflexxes_input_->TargetPositionVector->VecData[i] = 0.0;
        reflexxes_input_->TargetVelocityVector->VecData[i] = 0.0;
    }

    RCLCPP_INFO(this->get_logger(), "Reflexxes initialized with %zu DOF", dof_);
}

void IKSolver::clickedPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
    RCLCPP_INFO(this->get_logger(), "Received clicked point: [%.3f, %.3f, %.3f] in frame %s", 
               msg->point.x, msg->point.y, msg->point.z, msg->header.frame_id.c_str());
    
    // Transform the point to robot base frame
    geometry_msgs::msg::PointStamped point_in_base;
    if (!transformPointToBaseFrame(*msg, point_in_base)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to transform point to base frame");
        return;
    }
    
    RCLCPP_INFO(this->get_logger(), "Transformed point: [%.3f, %.3f, %.3f] in frame %s", 
               point_in_base.point.x, point_in_base.point.y, point_in_base.point.z, 
               point_in_base.header.frame_id.c_str());

    target_pose.pose.position.x = point_in_base.point.x;
    target_pose.pose.position.y = point_in_base.point.y;
    target_pose.pose.position.z = point_in_base.point.z;
    desired_position_received = true;

    if (solveIKToJointTarget(point_in_base)) {
        new_target_received_ = true;
    }
}

bool IKSolver::transformPointToBaseFrame(const geometry_msgs::msg::PointStamped& input_point, 
                                        geometry_msgs::msg::PointStamped& output_point) {
    try {
        // Transform the point to robot base frame
        tf_buffer_->transform(input_point, output_point, base_frame, tf2::durationFromSec(1.0));
        return true;
    } catch (tf2::TransformException& ex) {
        RCLCPP_WARN(this->get_logger(), "Could not transform point: %s", ex.what());
        
        // If transformation fails and point is already in base frame or no frame specified, use current point
        if (input_point.header.frame_id.empty() || input_point.header.frame_id == base_frame) {
            output_point = input_point;
            output_point.header.frame_id = base_frame;
            return true;
        }
        return false;
    }
}

bool IKSolver::solveIKToJointTarget(const geometry_msgs::msg::PointStamped& point) {
    if (!joint_state_received_) {
        RCLCPP_WARN(this->get_logger(), "No joint state received yet, cannot solve IK");
        return false;
    }

    // Lock wrist orientation by getting current end-effector pose
    KDL::Frame current_pose;
    if (fk_solver->JntToCart(current_joint_state.q, current_pose) < 0) {
        RCLCPP_ERROR(this->get_logger(), "Forward kinematics failed");
        return false;
    }

    // Create target frame with locked orientation
    KDL::Frame target_frame;
    target_frame.p.x(point.point.x);
    target_frame.p.y(point.point.y);
    target_frame.p.z(point.point.z);
    target_frame.M = current_pose.M; 

    KDL::JntArray target_joints(dof_);
    
    // Current joint positions used as initial guess for IK solver
    int ik_result = ik_pos_solver->CartToJnt(current_joint_state.q, target_frame, target_joints);
    
    if (ik_result < 0) {
        RCLCPP_ERROR(this->get_logger(), "IK solver failed to find solution (error code: %d)", ik_result);
        return false;
    }

    // Verify the solution by checking forward kinematics
    KDL::Frame verification_pose;
    if (fk_solver->JntToCart(target_joints, verification_pose) >= 0) {
        double position_error = (verification_pose.p - target_frame.p).Norm();
        RCLCPP_INFO(this->get_logger(), "IK solution found with position error: %.6f m", position_error);
        
        if (position_error > tolerance * 10) {  
            RCLCPP_WARN(this->get_logger(), "IK solution has large position error: %.6f m", position_error);
        }
    }

    // Set the properly solved joint positions as Reflexxes targets
    for (size_t i = 0; i < dof_; ++i) {
        reflexxes_input_->TargetPositionVector->VecData[i] = target_joints(i);
        reflexxes_input_->TargetVelocityVector->VecData[i] = 0.0;  // Come to rest at target
    }

    RCLCPP_INFO(this->get_logger(), "Proper IK target computed and set for Reflexxes");
    return true;
}

void IKSolver::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (msg->position.size() != dof_) {
        RCLCPP_WARN(this->get_logger(), "Joint state size mismatch: expected %zu, got %zu", 
                   dof_, msg->position.size());
        return;
    }

    // Update KDL joint state
    KDL::JntArray q(msg->position.size());
    for (size_t i = 0; i < msg->position.size(); ++i) {
        q(i) = msg->position[i];
    }
    current_joint_state = KDL::JntArrayVel(q);

    // Update Reflexxes current state
    for (size_t i = 0; i < dof_; ++i) {
        reflexxes_input_->CurrentPositionVector->VecData[i] = msg->position[i];
        reflexxes_input_->CurrentVelocityVector->VecData[i] = 
            (i < msg->velocity.size()) ? msg->velocity[i] : 0.0;
        reflexxes_input_->CurrentAccelerationVector->VecData[i] = 0.0;
    }
    
    joint_state_received_ = true;
}

// Main Reflexxes control loop

void IKSolver::controlLoop() {
    if (!joint_state_received_ || !new_target_received_) {
        return;
    }

    // Execute Reflexxes trajectory computation
    int result = reflexxes_profile_->GetNextStateOfMotion(*reflexxes_input_, 
                                                          reflexxes_output_.get(), 
                                                          *reflexxes_flags_);
    
    // Check if target is reached
    if (result == RML_FINAL_STATE_REACHED_CONST) {
        RCLCPP_INFO(this->get_logger(), "Reflexxes target reached!");
        new_target_received_ = false;
        desired_position_received = false;
    } else if (result != RML_WORKING_CONST) {
        RCLCPP_WARN(this->get_logger(), "Reflexxes returned error code: %d", result);
        return;
    }

    // Publish smooth joint velocity commands
    auto cmd_msg = std::make_unique<std_msgs::msg::Float64MultiArray>();
    cmd_msg->data.resize(dof_);
    
    for (size_t i = 0; i < dof_; ++i) {
        cmd_msg->data[i] = reflexxes_output_->NewVelocityVector->VecData[i];
    }
    
    joint_velocity_pub->publish(std::move(cmd_msg));

    // Publish detailed trajectory data for visualization
    publishTrajectoryData();

    // Update Reflexxes input for next iteration
    for (size_t i = 0; i < dof_; ++i) {
        reflexxes_input_->CurrentPositionVector->VecData[i] = reflexxes_output_->NewPositionVector->VecData[i];
        reflexxes_input_->CurrentVelocityVector->VecData[i] = reflexxes_output_->NewVelocityVector->VecData[i];
        reflexxes_input_->CurrentAccelerationVector->VecData[i] = reflexxes_output_->NewAccelerationVector->VecData[i];
    }
}

void IKSolver::publishTrajectoryData() {
    // Publish joint positions
    auto pos_msg = std::make_unique<std_msgs::msg::Float64MultiArray>();
    pos_msg->data.resize(dof_);
    for (size_t i = 0; i < dof_; ++i) {
        pos_msg->data[i] = reflexxes_output_->NewPositionVector->VecData[i];
    }
    trajectory_pos_pub_->publish(std::move(pos_msg));

    // Publish joint velocities  
    auto vel_msg = std::make_unique<std_msgs::msg::Float64MultiArray>();
    vel_msg->data.resize(dof_);
    for (size_t i = 0; i < dof_; ++i) {
        vel_msg->data[i] = reflexxes_output_->NewVelocityVector->VecData[i];
    }
    trajectory_vel_pub_->publish(std::move(vel_msg));

    // Publish joint accelerations
    auto acc_msg = std::make_unique<std_msgs::msg::Float64MultiArray>();
    acc_msg->data.resize(dof_);
    for (size_t i = 0; i < dof_; ++i) {
        acc_msg->data[i] = reflexxes_output_->NewAccelerationVector->VecData[i];
    }
    trajectory_acc_pub_->publish(std::move(acc_msg));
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
    for (int i = 0; i < current_joint_state.qdot.data.size(); i++) {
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
    for (int i = 0; i < current_joint_state.qdot.data.size(); i++) {
        msg->data.push_back(current_joint_state.qdot(i));
    }
    joint_velocity_pub->publish(std::move(msg));
}

bool IKSolver::loadJointLimitsFromYAML() {
    // Current YAML structure: A1: {lower: -170, upper: 170, ...} in degrees
    std::vector<std::string> joint_names = {"A1", "A2", "A3", "A4", "A5", "A6", "A7"};
    
    // Check if we have the expected number of joints
    if (joint_names.size() != dof_) {
        RCLCPP_WARN(this->get_logger(), 
            "Joint names count (%zu) doesn't match DOF (%zu), using defaults", 
            joint_names.size(), dof_);
        setDefaultJointLimits();
        return true;
    }
    
    // Initialize joint limit arrays
    joint_min_limits_.resize(dof_);
    joint_max_limits_.resize(dof_);
    
    try {
        RCLCPP_INFO(this->get_logger(), "Loading joint limits from YAML (degrees -> radians)");
        
        for (size_t i = 0; i < dof_; ++i) {
            std::string joint_name = joint_names[i];
            
            // Get limits in degrees
            double lower_deg = this->get_parameter(joint_name + ".lower").as_double();
            double upper_deg = this->get_parameter(joint_name + ".upper").as_double();
            
            // Convert to radians
            joint_min_limits_(i) = lower_deg * M_PI / 180.0;
            joint_max_limits_(i) = upper_deg * M_PI / 180.0;
            
            RCLCPP_INFO(this->get_logger(), 
                "Joint %s [%zu]: %.0f° to %.0f° = %.3f to %.3f rad", 
                joint_name.c_str(), i, lower_deg, upper_deg, 
                joint_min_limits_(i), joint_max_limits_(i));
                
            double velocity_limit = this->get_parameter(joint_name + ".velocity").as_double();
            double effort_limit = this->get_parameter(joint_name + ".effort").as_double();
            
            RCLCPP_DEBUG(this->get_logger(), 
                "Joint %s: velocity=%.0f°/s, effort=%.0fNm", 
                joint_name.c_str(), velocity_limit, effort_limit);
        }
        
        // Validate limits
        for (size_t i = 0; i < dof_; ++i) {
            if (joint_min_limits_(i) >= joint_max_limits_(i)) {
                RCLCPP_ERROR(this->get_logger(), 
                    "Joint %s has invalid limits: min >= max", joint_names[i].c_str());
                return false;
            }
        }
        
        RCLCPP_INFO(this->get_logger(), "Successfully loaded joint limits for %zu joints", dof_);
        return true;
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error loading joint limits: %s", e.what());
        RCLCPP_WARN(this->get_logger(), "Falling back to default joint limits");
        setDefaultJointLimits();
        return true; 
    }
}

void IKSolver::setDefaultJointLimits() {
    RCLCPP_INFO(this->get_logger(), "Setting default joint limits: ±160 degrees for all joints");
    
    for (size_t i = 0; i < dof_; ++i) {
        joint_min_limits_(i) = -2.8;  // ~160 degrees in radians
        joint_max_limits_(i) = 2.8;   // ~160 degrees in radians
        
        RCLCPP_INFO(this->get_logger(), "Joint %zu: default limits [%.3f, %.3f] rad", 
                   i, joint_min_limits_(i), joint_max_limits_(i));
    }
}


void IKSolver::printJointLimitsDebugInfo() {
    std::vector<std::string> joint_names = {"A1", "A2", "A3", "A4", "A5", "A6", "A7"};
    
    RCLCPP_INFO(this->get_logger(), "JOINT LIMITS DEBUG ");
    RCLCPP_INFO(this->get_logger(), "Number of DOF: %zu", dof_);
    
    for (size_t i = 0; i < dof_; ++i) {
        double min_deg = joint_min_limits_(i) * 180.0 / M_PI;
        double max_deg = joint_max_limits_(i) * 180.0 / M_PI;
        
        std::string joint_name = (i < joint_names.size()) ? joint_names[i] : "Joint" + std::to_string(i);
        
        RCLCPP_INFO(this->get_logger(), 
            "%s [%zu]: [%.3f, %.3f] rad = [%.0f°, %.0f°]", 
            joint_name.c_str(), i, joint_min_limits_(i), joint_max_limits_(i), min_deg, max_deg);
    }
    
    // Check if limits are reasonable
    for (size_t i = 0; i < dof_; ++i) {
        std::string joint_name = (i < joint_names.size()) ? joint_names[i] : "Joint" + std::to_string(i);
        
        if (joint_min_limits_(i) >= joint_max_limits_(i)) {
            RCLCPP_ERROR(this->get_logger(), 
                "%s has invalid limits: min (%.3f) >= max (%.3f)", 
                joint_name.c_str(), joint_min_limits_(i), joint_max_limits_(i));
        }
        
        double range = joint_max_limits_(i) - joint_min_limits_(i);
        if (range < 0.1) {  // Less than ~6 degrees
            RCLCPP_WARN(this->get_logger(), 
                "%s has very small range: %.3f rad (%.0f°)", 
                joint_name.c_str(), range, range * 180.0 / M_PI);
        }
        
        if (std::abs(joint_min_limits_(i)) > 6.28 || std::abs(joint_max_limits_(i)) > 6.28) {
            RCLCPP_WARN(this->get_logger(), 
                "%s has limits > 360°, check if values are in radians", joint_name.c_str());
        }
    }
    
    RCLCPP_INFO(this->get_logger(), " END JOINT LIMITS DEBUG ");
}