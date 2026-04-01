import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_name = 'promax'
    pkg_share = get_package_share_directory(pkg_name)
    
    # 1. Process the URDF (Xacro) file
    urdf_path = os.path.join(pkg_share, 'urdf', 'bot.urdf.xacro')
    doc = xacro.process_file(urdf_path)
    robot_description = {'robot_description': doc.toxml()}

    # 2. Start Gazebo with your custom dirt track
    world_file = os.path.join(pkg_share, 'worlds', 'dirt_track.sdf')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'{world_file} -r'}.items() 
    )

    # 3. Start the Robot State Publisher
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    # 4. Spawn the Robot into Gazebo
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'agri_bot',
            '-z', '0.5' # Drop it slightly from the sky
        ]
    )

    # 5. The ROS-Gazebo Bridge (Motors, Odometry, and Camera)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image'
        ],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        node_robot_state_publisher,
        spawn_entity,
        bridge
    ])