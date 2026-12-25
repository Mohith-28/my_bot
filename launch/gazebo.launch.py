import os 
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression, PathJoinSubstitution
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    robotXacroName="robot"
    namePackage="my_bot"

    modelFileRelativePath="description/robot.urdf.xacro"
    pathModelFile = os.path.join(get_package_share_directory(namePackage),modelFileRelativePath)
    # world:=<file> picks a world from this package's worlds/ folder (default box_world.sdf)
    world=LaunchConfiguration('world')
    declareWorld=DeclareLaunchArgument(
        'world',
        default_value='box_world.sdf',
        description='World file name in my_bot/worlds (e.g. box_world.sdf, maze_test.sdf)')
    pathWorldFile=PathJoinSubstitution([get_package_share_directory(namePackage),'worlds',world])
    
    rvizRelativePath='config/view.rviz'
    rviz_config_path=os.path.join(get_package_share_directory(namePackage),rvizRelativePath)

    robotDescription=xacro.process_file(pathModelFile).toxml()

    gazebo_rosPackageLaunch=PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'),'launch','gz_sim.launch.py'))

    # headless:=true runs only the Gazebo server (no GUI window), which saves a lot of CPU
    headless=LaunchConfiguration('headless')
    declareHeadless=DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo without its GUI (server only)')
    serverOnlyFlag=PythonExpression(["' -s' if '", headless, "'.lower() == 'true' else ''"])

    gazeboLaunch=IncludeLaunchDescription(gazebo_rosPackageLaunch,launch_arguments={'gz_args':[pathWorldFile,' -r',serverOnlyFlag],'on_exit_shutdown':'true'}.items())


    spawnModelNodeGazebo=Node(
        package='ros_gz_sim',
        executable='create',
        # base_link is at wheel-axle height (wheels/caster reach 0.05 m below it),
        # so spawn slightly above the ground instead of at z=0 (which buries the wheels)
        arguments=['-name',robotXacroName,'-topic','robot_description','-z','0.06'],
        output='screen',
    )

    nodeRobotStatePublisher=Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robotDescription,'use_sim_time':True}]
    )

    bridge_params=os.path.join(get_package_share_directory(namePackage),'parameters','bridge_parameters.yaml')

    start_gazebo_ros_bridge_cmd=Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args','-p',f'config_file:={bridge_params}'],
        output='screen'
    )

    # use_ekf:=true (default) fuses wheel odometry with the IMU gyro in robot_localization,
    # which then publishes odom -> base_link. use_ekf:=false uses Gazebo's wheel odometry TF.
    use_ekf=LaunchConfiguration('use_ekf')
    declareUseEkf=DeclareLaunchArgument(
        'use_ekf',
        default_value='true',
        description='Fuse wheel odometry and IMU with an EKF (robot_localization)')

    wheelOdomCovariance=Node(
        package=namePackage,
        executable='wheel_odom_covariance.py',
        output='screen',
        parameters=[{'use_sim_time':True}],
        condition=IfCondition(use_ekf))

    ekfNode=Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(get_package_share_directory(namePackage),'config','ekf.yaml')],
        condition=IfCondition(use_ekf))

    wheelTfBridge=Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='wheel_tf_bridge',
        arguments=['/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        output='screen',
        condition=UnlessCondition(use_ekf))

    # slam_enable:=true starts slam_toolbox (online async) together with the simulation
    slam_enable=LaunchConfiguration('slam_enable')
    declareSlamEnable=DeclareLaunchArgument(
        'slam_enable',
        default_value='false',
        description='Start slam_toolbox (online async mapping) with the simulation')

    # nav_enable:=true starts Nav2 and the frontier explorer (idle until /explore/start).
    # Nav2 needs the map frame, so it also starts SLAM even if slam_enable is false.
    nav_enable=LaunchConfiguration('nav_enable')
    declareNavEnable=DeclareLaunchArgument(
        'nav_enable',
        default_value='false',
        description='Start Nav2 and the frontier explorer (also starts SLAM)')

    slamRequired=PythonExpression(["'", slam_enable, "'.lower() == 'true' or '", nav_enable, "'.lower() == 'true'"])

    slam_params=os.path.join(get_package_share_directory(namePackage),'config','mapper_params_online_async.yaml')
    slamLaunch=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('slam_toolbox'),'launch','online_async_launch.py')),
        launch_arguments={'slam_params_file':slam_params,'use_sim_time':'true'}.items(),
        condition=IfCondition(slamRequired))

    navigationLaunch=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(namePackage),'launch','navigation.launch.py')),
        condition=IfCondition(nav_enable))

    frontierExplorer=Node(
        package=namePackage,
        executable='frontier_explorer.py',
        output='screen',
        parameters=[os.path.join(get_package_share_directory(namePackage),'config','explore.yaml')],
        condition=IfCondition(nav_enable))

    # The map frame only exists while SLAM runs, so RViz uses map with SLAM and odom without it
    rvizFixedFrame=PythonExpression(["'map' if (", slamRequired, ") else 'odom'"])

    # rviz:=false skips RViz (saves CPU, e.g. for benchmark runs)
    rviz=LaunchConfiguration('rviz')
    declareRviz=DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Start RViz')

    rviz2=Node(
        package="rviz2",
        executable="rviz2",
        arguments=['-d',rviz_config_path,'-f',rvizFixedFrame],
        parameters=[{'use_sim_time':True}],
        condition=IfCondition(rviz))
    
    '''map_tf=Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_to_base_footprint_broadcaster",
        arguments=['0','0','0','0','0','0','1','map','odom']
    )'''

    LaunchDescriptionObject=LaunchDescription()

    LaunchDescriptionObject.add_action(declareWorld)
    LaunchDescriptionObject.add_action(declareSlamEnable)
    LaunchDescriptionObject.add_action(declareUseEkf)
    LaunchDescriptionObject.add_action(declareNavEnable)
    LaunchDescriptionObject.add_action(declareHeadless)
    LaunchDescriptionObject.add_action(declareRviz)
    LaunchDescriptionObject.add_action(gazeboLaunch)

    LaunchDescriptionObject.add_action(spawnModelNodeGazebo)
    LaunchDescriptionObject.add_action(nodeRobotStatePublisher)
    LaunchDescriptionObject.add_action(start_gazebo_ros_bridge_cmd)
    LaunchDescriptionObject.add_action(wheelOdomCovariance)
    LaunchDescriptionObject.add_action(ekfNode)
    LaunchDescriptionObject.add_action(wheelTfBridge)
    LaunchDescriptionObject.add_action(slamLaunch)
    LaunchDescriptionObject.add_action(navigationLaunch)
    LaunchDescriptionObject.add_action(frontierExplorer)
    LaunchDescriptionObject.add_action(rviz2)
    #LaunchDescriptionObject.add_action(map_tf)

    return LaunchDescriptionObject
        