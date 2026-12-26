import os 
import shutil
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription, DeclareLaunchArgument, EmitEvent, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
import xacro

MAP_MODES = ('auto', 'new', 'load')
MAP_EXTENSIONS = ('pgm', 'yaml', 'posegraph', 'data')


def backupMap(mapPath):
    """Copy the saved map files to maps/backup/ before this session can overwrite them.

    The copy keeps the original file names, so the backup .yaml still points at its own
    .pgm and the backup folder can be loaded as it is. Returns the backup folder, or None.
    """
    existing=[f'{mapPath}.{ext}' for ext in MAP_EXTENSIONS if os.path.isfile(f'{mapPath}.{ext}')]
    if not existing:
        return None
    backupDir=os.path.join(os.path.dirname(mapPath),'backup')
    os.makedirs(backupDir,exist_ok=True)
    for file in existing:
        shutil.copy2(file,backupDir)
    return backupDir


def launchSlam(context,slamParams):
    """Start slam_toolbox according to map_mode (auto / new / load).

    auto  continue the saved map of this world if there is one, else start a new map
    new   start a new, empty map (the saved one is backed up and overwritten on the next save)
    load  localize on the saved map without changing it (slam_toolbox localization mode)
    The saved map is the pose graph <map_path>.posegraph + .data. Loading puts the robot at
    the map's first pose ("dock"), which is where it spawns, so the map frame matches.
    """
    mapMode=LaunchConfiguration('map_mode').perform(context).strip().lower()
    mapPath=LaunchConfiguration('map_path').perform(context).strip()
    if mapMode not in MAP_MODES:
        raise RuntimeError(f"map_mode must be one of {', '.join(MAP_MODES)}, not '{mapMode}'")
    if mapPath:
        mapPath=os.path.abspath(os.path.expanduser(mapPath))
    savedMap=bool(mapPath) and all(os.path.isfile(f'{mapPath}.{ext}') for ext in ('posegraph','data'))

    overrides={'use_sim_time':True,'use_lifecycle_manager':False,'mode':'mapping'}
    executable='async_slam_toolbox_node'
    if mapMode=='load':
        if not savedMap:
            raise RuntimeError(f"map_mode:=load needs a saved map, but {mapPath or '(empty map_path)'}"
                               '.posegraph/.data does not exist. Map the world first (map_mode:=auto).')
        executable='localization_slam_toolbox_node'
        overrides.update({'mode':'localization','map_file_name':mapPath,'map_start_at_dock':True})
        message=f'map_mode load: localizing on {mapPath} (the map is not changed)'
    elif mapMode=='auto' and savedMap:
        overrides.update({'map_file_name':mapPath,'map_start_at_dock':True})
        message=f'map_mode auto: continuing the saved map {mapPath}'
    elif mapMode=='auto':
        message=f'map_mode auto: no saved map at {mapPath or "(empty map_path)"}, starting a new map'
    else:
        message='map_mode new: starting a new, empty map'

    if mapMode!='load' and mapPath:
        backupDir=backupMap(mapPath)
        if backupDir:
            message+=f' (previous map backed up to {backupDir})'

    # Same start-up as slam_toolbox's own launch files: a lifecycle node that is configured
    # and then activated. Started here instead of including those files because they don't
    # accept extra parameters such as map_file_name.
    slamNode=LifecycleNode(
        package='slam_toolbox',
        executable=executable,
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[slamParams,overrides])
    configure=EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slamNode),
        transition_id=Transition.TRANSITION_CONFIGURE))
    activate=RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slamNode,
        start_state='configuring',
        goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slamNode),
            transition_id=Transition.TRANSITION_ACTIVATE))]))
    return [LogInfo(msg=message),slamNode,configure,activate]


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

    # map_path:=<path without extension> is this world's one saved map: loaded at start-up
    # (see map_mode) and updated by the explorer's saves. The default is maps/<world name> in
    # the package source folder (/ws/src/my_bot inside the Docker container, which is the
    # catkin_ws folder on the host), so maps survive container restarts.
    # map_path:='' disables loading and saving.
    map_path=LaunchConfiguration('map_path')
    declareMapPath=DeclareLaunchArgument(
        'map_path',
        default_value=PythonExpression(["'/ws/src/my_bot/maps/' + '", world, "'.rsplit('.', 1)[0]"]),
        description='Saved map of this world, without extension (empty = no loading or saving)')

    # map_mode:=auto (default) continues the saved map if there is one, new starts an empty
    # map, load only localizes on the saved map (no mapping, no explorer).
    map_mode=LaunchConfiguration('map_mode')
    declareMapMode=DeclareLaunchArgument(
        'map_mode',
        default_value='auto',
        description="auto = continue the saved map if any, new = start an empty map, "
                    "load = use the saved map without changing it")

    slamLaunch=OpaqueFunction(
        function=launchSlam,
        args=[slam_params],
        condition=IfCondition(slamRequired))

    navigationLaunch=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(namePackage),'launch','navigation.launch.py')),
        condition=IfCondition(nav_enable))

    # The explorer saves to map_path. With map_mode:=load the map must stay unchanged and
    # there is nothing to explore, so the explorer is not started.
    frontierExplorer=Node(
        package=namePackage,
        executable='frontier_explorer.py',
        output='screen',
        parameters=[os.path.join(get_package_share_directory(namePackage),'config','explore.yaml'),
                    {'save_map_path': map_path}],
        condition=IfCondition(PythonExpression(
            ["'", nav_enable, "'.lower() == 'true' and '", map_mode, "'.strip().lower() != 'load'"])))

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
    LaunchDescriptionObject.add_action(declareMapPath)
    LaunchDescriptionObject.add_action(declareMapMode)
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
        