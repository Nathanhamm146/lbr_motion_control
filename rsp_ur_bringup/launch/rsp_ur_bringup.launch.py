from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch.substitutions import PathJoinSubstitution, Command, FindExecutable, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    controllers_config =  PathJoinSubstitution([
        FindPackageShare('lbr_description'), 'ros2_control', 'lbr_controllers.yaml'
    ])

    initial_position_config =  PathJoinSubstitution([
        FindPackageShare('lbr_description'), 'ros2_control', 'initial_positions.yaml'
    ])

    joint_limits_config = PathJoinSubstitution([
        FindPackageShare('rsp_ur_bringup'), 'config', 'joint_limits.yaml'
    ])

    robot_description_content_sim = Command(
    [
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution([FindPackageShare("rsp_ur_bringup"), "urdf", "med14.xacro"]),
        " ",
        "robot_name:=",
        "lbr",
        " ",
        "mode:=",
        "gazebo",
        " ",
        "system_config_path:=",
        controllers_config,
        " ", 
        "initial_joint_positions_path:=",
        initial_position_config
    ]
    )

    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare('rsp_ur_bringup'), "rviz", "rsp_ur.rviz"]
    )

    world_config_file = PathJoinSubstitution(
        [FindPackageShare('rsp_ur_bringup'), "worlds", "world.sdf"]
    )

    robot_description = {"robot_description": robot_description_content_sim}

    joint_state_publisher_node = Node(
            package='ros_ign_bridge',
            executable='parameter_bridge',
            name='model_param_bridge',
            arguments=['/world/empty/model/lbr/joint_state@sensor_msgs/msg/JointState@ignition.msgs.Model'],
        )


    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="lbr",
        output="both",
        parameters=[robot_description],
    )

    gz_sim_command = ExecuteProcess(
        cmd=[
            'ros2', 'launch', 'ros_gz_sim', 'gz_sim.launch.py',
            ['gz_args:=-v 4 -r ', world_config_file]
        ],
        output='screen'
    )

    create_command = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create', '-string', 
            robot_description_content_sim
        ],
        output='screen'
    )

    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/lbr/controller_manager"],
    )


    joint_command_velocity = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_velocities", "-c", "/lbr/controller_manager"],
    )

    ign_rviz_bridge = Node(
        package='ros_ign_bridge',
        executable='parameter_bridge',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['/rgbd_camera/image@sensor_msgs/msg/Image@ignition.msgs.Image',
                   '/rgbd_camera/points@sensor_msgs/msg/PointCloud2@ignition.msgs.PointCloudPacked',
                   ],
        output='screen'
    )

    rgbd_static_pub = Node(package='tf2_ros',
            executable='static_transform_publisher',
            name='rgbd_static_transform_publisher',
            output='log',
            arguments=['0.0', '0.0', '0.0', '0', '0', '0', 
                    'camera_bottom_screw_frame',
                    'rgbd_camera/camera_bottom_screw_frame/rgbd_camera'])
    
    ik_solver_node = Node(
        package='rrmc', 
        executable='ik_solver',
        name='ik_solver',
        output='screen',
        parameters=[robot_description, joint_limits_config],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
    )

    ros_tcp_endpoint = Node(
        package='ros_tcp_endpoint',
        executable='default_server_endpoint',
        name='ros_tcp_endpoint',
        parameters=[{'ROS_IP': '0.0.0.0'}],  
        output='screen'
    )
    return LaunchDescription([
        gz_sim_command,
        create_command,
        robot_state_publisher_node,
        joint_state_publisher_node,
        joint_state_broadcaster,
        joint_command_velocity,
        ign_rviz_bridge,
        rgbd_static_pub,
        ik_solver_node,
        rviz_node,
        ros_tcp_endpoint
    ])
