import os 
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    robotXacroName="robot"
    namePackage="my_bot"

    modelFileRelativePath="description/robot.urdf.xacro"
    pathModelFile = os.path.join(get_package_share_directory(namePackage),modelFileRelativePath)
    worldFileRelativePath="worlds/box_world.sdf"
    pathWorldFile= os.path.join(get_package_share_directory(namePackage),worldFileRelativePath)
    
    rvizRelativePath='config/view.rviz'
    rviz_config_path=os.path.join(get_package_share_directory(namePackage),rvizRelativePath)

    robotDescription=xacro.process_file(pathModelFile).toxml()

    gazebo_rosPackageLaunch=PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'),'launch','gz_sim.launch.py'))

    gazeboLaunch=IncludeLaunchDescription(gazebo_rosPackageLaunch,launch_arguments={'gz_args':[f"{pathWorldFile} -r"],'on_exit_shutdown':'true'}.items())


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

    # slam_enable:=true starts slam_toolbox (online async) together with the simulation
    slam_enable=LaunchConfiguration('slam_enable')
    declareSlamEnable=DeclareLaunchArgument(
        'slam_enable',
        default_value='false',
        description='Start slam_toolbox (online async mapping) with the simulation')

    slam_params=os.path.join(get_package_share_directory(namePackage),'config','mapper_params_online_async.yaml')
    slamLaunch=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('slam_toolbox'),'launch','online_async_launch.py')),
        launch_arguments={'slam_params_file':slam_params,'use_sim_time':'true'}.items(),
        condition=IfCondition(slam_enable))

    # The map frame only exists while SLAM runs, so RViz uses map with SLAM and odom without it
    rvizFixedFrame=PythonExpression(["'map' if '", slam_enable, "'.lower() == 'true' else 'odom'"])

    rviz2=Node(
        package="rviz2",
        executable="rviz2",
        arguments=['-d',rviz_config_path,'-f',rvizFixedFrame],
        parameters=[{'use_sim_time':True}])
    
    '''map_tf=Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_to_base_footprint_broadcaster",
        arguments=['0','0','0','0','0','0','1','map','odom']
    )'''

    LaunchDescriptionObject=LaunchDescription()

    LaunchDescriptionObject.add_action(declareSlamEnable)
    LaunchDescriptionObject.add_action(gazeboLaunch)

    LaunchDescriptionObject.add_action(spawnModelNodeGazebo)
    LaunchDescriptionObject.add_action(nodeRobotStatePublisher)
    LaunchDescriptionObject.add_action(start_gazebo_ros_bridge_cmd)
    LaunchDescriptionObject.add_action(slamLaunch)
    LaunchDescriptionObject.add_action(rviz2)
    #LaunchDescriptionObject.add_action(map_tf)

    return LaunchDescriptionObject
        