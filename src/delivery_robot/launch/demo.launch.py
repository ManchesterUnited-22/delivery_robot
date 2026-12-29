import atexit
import math
import os
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET

from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
    LogInfo,
    EmitEvent
)

from launch.event_handlers import OnProcessExit

from launch.events import Shutdown

from launch_ros.actions import Node

from delivery_robot.campus import (
    WORLD,
    START,
    CAMPUS_CX,
    CAMPUS_CY,
    CAMPUS_WIDTH,
    CAMPUS_HEIGHT,
    create_world,
    camera_config
)


# =====================================================
# CAMERA CONFIGURATION
# =====================================================

PREVIEW_TOPIC = "/delivery/preview"

PREVIEW_MODEL = "delivery_preview_camera"

PREVIEW_WIDTH = 480

PREVIEW_HEIGHT = 270

PREVIEW_FPS = 8


# =====================================================
# CONFIGURE DUAL CAMERA VIEW
# =====================================================

def configure_dual_view(world_file):

    tree = ET.parse(world_file)

    root = tree.getroot()

    world = root.find("world")

    if world is None:

        raise RuntimeError(
            "Generated SDF has no world"
        )

    gui = world.find("gui")

    if gui is None:

        raise RuntimeError(
            "Generated SDF has no GUI"
        )


    # =================================================
    # MAIN GAZEBO VIEW
    # =================================================

    main = gui.find(
        "plugin[@filename='MinimalScene']"
    )

    if main is None:

        raise RuntimeError(
            "Generated SDF has no MinimalScene"
        )


    # Initial camera near the robot.
    # User can rotate and zoom after startup.

    camera_settings = [

        (
            "camera_pose",
            camera_config("robot")[1]
        ),

        (
            "horizontal_fov",
            "90"
        ),

        (
            "view_controller",
            "orbit"
        )

    ]

    for key, value in camera_settings:

        element = main.find(key)

        if element is None:

            element = ET.SubElement(
                main,
                key
            )

        element.text = value


    # =================================================
    # REMOVE OLD CUSTOM CAMERA PLUGINS
    # =================================================

    old_plugins = {

        "DeliveryCameraPanel",

        "DeliveryDualView",

        "CameraTrackingConfig",

        "ViewAngle",

        "ImageDisplay"

    }

    for plugin in list(gui.findall("plugin")):

        if plugin.get("filename") in old_plugins:

            gui.remove(plugin)


    # =================================================
    # CHECK NATIVE CAMERA PLUGIN
    # =================================================

    plugin_paths = [

        Path.home() / ".gz" / "gui" / "plugins"

    ]

    plugin_paths += [

        Path(p)

        for p in os.environ.get(
            "GZ_GUI_PLUGIN_PATH",
            ""
        ).split(os.pathsep)

        if p

    ]

    installed = any(

        (
            path / "libDeliveryDualView.so"
        ).is_file()

        for path in plugin_paths

    )


    # =================================================
    # CALCULATE OVERVIEW CAMERA ALTITUDE
    # =================================================

    altitude = 1.15 * max(

        CAMPUS_WIDTH / 2.0,

        CAMPUS_HEIGHT
        * PREVIEW_WIDTH
        / PREVIEW_HEIGHT
        / 2.0

    )


    # =================================================
    # REMOVE PREVIOUS PREVIEW CAMERA MODEL
    # =================================================

    old_camera = world.find(

        f"model[@name='{PREVIEW_MODEL}']"

    )

    if old_camera is not None:

        world.remove(old_camera)


    # =================================================
    # CREATE LOW RESOLUTION SECONDARY CAMERA
    # =================================================

    preview_camera = ET.fromstring(f"""

        <model name="{PREVIEW_MODEL}">

            <static>true</static>

            <pose>

                {CAMPUS_CX}
                {CAMPUS_CY}
                {altitude}

                0
                {math.pi / 2}
                {math.pi / 2}

            </pose>

            <link name="preview_link">

                <sensor
                    name="preview"
                    type="camera"
                >

                    <always_on>true</always_on>

                    <update_rate>
                        {PREVIEW_FPS}
                    </update_rate>

                    <visualize>false</visualize>

                    <topic>
                        {PREVIEW_TOPIC}
                    </topic>

                    <camera>

                        <horizontal_fov>
                            {math.pi / 2}
                        </horizontal_fov>

                        <image>

                            <width>
                                {PREVIEW_WIDTH}
                            </width>

                            <height>
                                {PREVIEW_HEIGHT}
                            </height>

                            <format>R8G8B8</format>

                        </image>

                        <clip>

                            <near>0.1</near>

                            <far>300</far>

                        </clip>

                    </camera>

                </sensor>

            </link>

        </model>

    """)

    world.append(preview_camera)


    # =================================================
    # SECONDARY VIEW PANEL LAYOUT
    # =================================================

    dock = """

        <gz-gui>

            <property
                type="string"
                key="state"
            >
                docked
            </property>

            <property
                type="double"
                key="width"
            >
                360
            </property>

            <property
                type="double"
                key="height"
            >
                310
            </property>

            <property
                type="bool"
                key="resizable"
            >
                true
            </property>

            <property
                type="bool"
                key="showTitleBar"
            >
                true
            </property>

        </gz-gui>

    """


    # =================================================
    # CUSTOM ORBIT CAMERA CONTROLLER
    # =================================================

    if installed:


        # Disable default camera controllers.
        # Avoid conflicts with the new orbit camera.

        conflicting_plugins = {

            "CameraTracking",

            "InteractiveViewControl",

            "CameraTrackingConfig"

        }

        for plugin in list(gui.findall("plugin")):

            if (
                plugin.get("filename")
                in conflicting_plugins
            ):

                gui.remove(plugin)


        # Load custom native camera controller.

        panel = ET.fromstring(f"""

            <plugin
                filename="DeliveryDualView"
                name="Camera phu"
            >

                {dock}

                <world>
                    {WORLD}
                </world>

                <robot>
                    delivery_robot
                </robot>

                <topic>
                    {PREVIEW_TOPIC}
                </topic>

                <preview_model>
                    {PREVIEW_MODEL}
                </preview_model>

                <center_x>
                    {CAMPUS_CX}
                </center_x>

                <center_y>
                    {CAMPUS_CY}
                </center_y>

                <altitude>
                    {altitude}
                </altitude>

            </plugin>

        """)

        print(

            "[CAMERA] Dual view enabled",

            flush=True

        )

        print(

            "[CAMERA] Free orbit follow enabled",

            flush=True

        )

        print(

            "[CAMERA] Touchpad and mouse input enabled",

            flush=True

        )


    # =================================================
    # FALLBACK IF NATIVE PLUGIN IS NOT INSTALLED
    # =================================================

    else:

        panel = ET.fromstring(f"""

            <plugin
                filename="ImageDisplay"
                name="Ban do tong the"
            >

                {dock}

                <topic>
                    {PREVIEW_TOPIC}
                </topic>

                <topic_picker>
                    false
                </topic_picker>

            </plugin>

        """)

        print(

            "[CAMERA] Native plugin missing",

            flush=True

        )

        print(

            "[CAMERA] Using built-in ImageDisplay",

            flush=True

        )

        print(

            "[CAMERA] Build DeliveryDualView to enable "
            "360-degree robot orbit",

            flush=True

        )


    # =================================================
    # ADD SECONDARY VIEW NEXT TO MAIN VIEW
    # =================================================

    main_index = list(gui).index(main)

    gui.insert(

        main_index + 1,

        panel

    )


    # =================================================
    # SAVE GENERATED WORLD
    # =================================================

    tree.write(

        world_file,

        encoding="utf-8",

        xml_declaration=True

    )

    print(

        f"[CAMERA] Preview resolution: "
        f"{PREVIEW_WIDTH}x{PREVIEW_HEIGHT}",

        flush=True

    )

    print(

        f"[CAMERA] Preview FPS: {PREVIEW_FPS}",

        flush=True

    )

    return str(world_file), installed


# =====================================================
# MAIN LAUNCH DESCRIPTION
# =====================================================

def generate_launch_description():


    # =================================================
    # PACKAGE PATH
    # =================================================

    package_dir = get_package_share_directory(

        "delivery_robot"

    )

    robot_file = os.path.join(

        package_dir,

        "models",

        "delivery_robot",

        "delivery_robot.sdf"

    )


    # =================================================
    # GENERATE CAMPUS WORLD
    # =================================================

    directory = tempfile.mkdtemp(

        prefix="delivery_campus_"

    )

    atexit.register(

        shutil.rmtree,

        directory,

        ignore_errors=True

    )

    generated_world = create_world(directory)

    world_file, native_panel = configure_dual_view(

        generated_world

    )


    # =================================================
    # START GAZEBO SIM
    # =================================================

    gz = ExecuteProcess(

        cmd=[

            "gz",

            "sim",

            "-r",

            world_file

        ],

        output="screen"

    )


    # =================================================
    # SPAWN DELIVERY ROBOT
    # =================================================

    spawn = Node(

        package="ros_gz_sim",

        executable="create",

        arguments=[

            "-world",

            WORLD,

            "-name",

            "delivery_robot",

            "-file",

            robot_file,

            "-x",

            str(START[0]),

            "-y",

            str(START[1]),

            "-z",

            "0.2",

            "-Y",

            "0.0"

        ],

        output="screen"

    )


    # =================================================
    # SIMULATION CLOCK BRIDGE
    # =================================================

    clock = Node(

        package="ros_gz_bridge",

        executable="parameter_bridge",

        arguments=[

            f"/world/{WORLD}/clock"

            "@rosgraph_msgs/msg/Clock"

            "[gz.msgs.Clock"

        ],

        remappings=[

            (

                f"/world/{WORLD}/clock",

                "/clock"

            )

        ],

        output="screen"

    )


    # =================================================
    # ROS 2 - GAZEBO SENSOR BRIDGES
    # =================================================

    topics = [


        # Robot velocity command

        "/cmd_vel"
        "@geometry_msgs/msg/Twist"
        "]gz.msgs.Twist",


        # LiDAR

        "/scan"
        "@sensor_msgs/msg/LaserScan"
        "[gz.msgs.LaserScan",


        # IMU

        "/imu"
        "@sensor_msgs/msg/Imu"
        "[gz.msgs.IMU",


        # Robot camera

        "/camera/image_raw"
        "@sensor_msgs/msg/Image"
        "[gz.msgs.Image",


        # GPS

        "/gps"
        "@sensor_msgs/msg/NavSatFix"
        "[gz.msgs.NavSatFix",


        # Odometry

        "/model/delivery_robot/odometry"
        "@nav_msgs/msg/Odometry"
        "[gz.msgs.Odometry"

    ]


    bridges = [

        Node(

            package="ros_gz_bridge",

            executable="parameter_bridge",

            arguments=[topic],

            output="screen"

        )

        for topic in topics

    ]


    # =================================================
    # GLOBAL PATH PLANNER - A STAR
    # =================================================

    a_star = Node(

        package="delivery_robot",

        executable="a_star_node",

        parameters=[

            {

                "use_sim_time": True

            }

        ],

        output="screen"

    )


    # =================================================
    # LOCAL PATH PLANNER - DWA
    # =================================================

    dwa = Node(

        package="delivery_robot",

        executable="dwa_node",

        parameters=[

            {

                "use_sim_time": True

            }

        ],

        output="screen"

    )


    # =================================================
    # DELIVERY MISSION CONTROLLER
    # =================================================

    mission = ExecuteProcess(

        cmd=[

            sys.executable,

            "-m",

            "delivery_robot.mission_node",

            "--ros-args",

            "-p",

            "use_sim_time:=true"

        ],


        # Mission Node must not automatically move
        # the Gazebo camera during delivery animation.
        #
        # The native camera plugin controls the view.

        additional_env={

            "DELIVERY_VIEW": "top"

        },

        output="screen"

    )


    # =================================================
    # START NAVIGATION AFTER ROBOT SPAWNS
    # =================================================

    def after_spawn(event, context):


        # Stop launch if robot creation fails.

        if event.returncode != 0:

            return [

                LogInfo(

                    msg="Spawn robot that bai"

                ),

                EmitEvent(

                    event=Shutdown(

                        reason="Spawn failed"

                    )

                )

            ]


        # Wait for sensors and odometry to initialize.

        return [

            TimerAction(

                period=3.0,

                actions=[

                    a_star,

                    dwa,

                    mission

                ]

            )

        ]


    # =================================================
    # COMPLETE LAUNCH DESCRIPTION
    # =================================================

    return LaunchDescription([

        gz,

        clock,

        *bridges,

        RegisterEventHandler(

            OnProcessExit(

                target_action=spawn,

                on_exit=after_spawn

            )

        ),

        spawn

    ])