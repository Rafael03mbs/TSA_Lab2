_NOVA School of Science and Technology_ Departamento de Engenharia Eletrotécnica e Computadores Secção de Robótica e Manufatura Integrada 



<!-- Start of picture text -->
NOVA SCHOOL OF<br>SCIENCE & TECHNOLOGY<br><!-- End of picture text -->



# **TRSA** 

2026 / 2027 

## **Lab Assignment 2** 

### **SLAM, Sensor Fusion and Autonomous Navigation** 

Duration: 5 Classes (Deadline: 26/11/2026) 

Prof. Ricardo Silva Peres `<ra.peres@fct.unl.pt>` 





<!-- Start of picture text -->
ae Ee| us<br><!-- End of picture text -->

#### **General Description** 

In this assignment we will cover some of the core elements of autonomous navigation, namely mapping, localization, sensor fusion and path planning. For this purpose, we will use the Gazebo Harmonic, Rviz, Slam-Toolbox and Nav2 (among other packages already available in the ROS2 repositories) to ease us into this major topic. 

You are free to use any technique and strategy you want throughout this assignment to achieve its goals. However, we encourage the reutilization of code already available on the ROS2 repositories. Additionally, you must disclose all modules/packages used and also be able to explain why and how you use them. 

#### **Required Materials** 

The list of material/software to be used during this assignment is as follows: 

- **WSL2 or a VM (using for instance VirtualBox or VMWare)** 

- **ROS 2 Jazzy** 

- **Ubuntu 24.04** 

- **Gazebo Harmonic** 

- **Simulation environment (** **_trsa_warehouse_ package available in CLIP)** 

©Secção de Robótica e Manufatura Integrada 

1 

_NOVA School of Science and Technology_ Departamento de Engenharia Eletrotécnica e Computadores Secção de Robótica e Manufatura Integrada 



<!-- Start of picture text -->
NOVA SCHOOL OF<br>SCIENCE & TECHNOLOGY<br><!-- End of picture text -->

#### **Learning outcomes and task milestones** 

By completing the assignment you will be able to use a ROS 2 workspace and installed packages, reason about coordinate frames and odometry, generate and save a map with SLAM Toolbox, localise with AMCL, configure Nav2, fuse wheel/IMU data in an EKF, issue asynchronous _NavigateToPose_ goals, and evaluate controlled changes to the navigation stack. 

|**Task**|**Work**|**Demonstrated outcome**|
|---|---|---|
|**1**|ROS 2 workspace, topics, TF and robot<br>teleoperation|Gazebo launches; robot moves and sensors<br>stream|
|**2**|Online SLAM Toolbox mapping|A saved warehouse map (.yaml and image)|
|**3**|AMCL localisation and Nav2 navigation|First goal and four-goal route, in the map<br>frame|
|**4**|robot_localization EKF: wheel odometry<br>+ IMU|Wheel-only, observer EKF and active EKF<br>roles explained|
|**5**|Planner, inflation, fusion and intervention<br>experiments|Reproducible recordings, comparisons and<br>failure handling|



#### **Overview and Reference Material** 

When we talk about implementing autonomous navigation in mobile robots, ROS1/ROS2 and their corresponding navigation frameworks are some of the most commonly adopted approaches. In the particular case of ROS2, Nav2 is an open-source robot navigation framework designed for autonomous robots as an evolution of the previous ROS Navigation Stack (which was primarily tailored for ROS1). It provides all the necessary tools and algorithms needed for robot navigation, including mapping, localization and path planning. 

To implement this project, the following material is provided: 

- **_trsa_warehouse_ package** : Configures the simulation scenario, warehouse and robot descriptions, interfaces and sensors. 

- **_trsa_lab2_** package structure: This will be your main output, containing the launch files and configurations for SLAM, AMCL, Nav2 and Sensor Fusion, along with the action client and experiment code. 

The files are summarized below: 

|**Student file**|**Required implementation**|
|---|---|
|config/slam.yaml|Full SLAM Toolbox parameters using official docs|
|config/amcl.yaml|Full AMCL parameters for/scanand savedmap|
|config/ekf.yaml|Two-dimensional wheel/IMU filter configuration|
|config/nav2.yaml|Complete parameters for the Nav2 servers started by your<br>chosen launch|
|launch/mapping.launch.py|Online mapping|



©Secção de Robótica e Manufatura Integrada 

2 

_NOVA School of Science and Technology_ Departamento de Engenharia Eletrotécnica e Computadores Secção de Robótica e Manufatura Integrada 



<!-- Start of picture text -->
N*VA<br>NOVASCIENCESCHOOL OF<br>& TECHNOLOGY<br><!-- End of picture text -->

|**Student file**|**Required implementation**|
|---|---|
|launch/localization.launch.py|Map server + AMCL|
|launch/navigation.launch.py|Nav2 navigation stack and correct velocity chain|
|launch/fusion.launch.py|EKF observer/active publisher modes|
|launch/bringup.launch.py|Composed system; one simulator, exactly one map-to-odom<br>owner|
|trsa_lab2/route_client.py|Complete four TODO methods and action-result logging|



<mark>For all these points, the Nav2 documentation provides a comprehensive tutorial named “</mark> _<mark>First-Time Robot Setup Guide</mark>_ <mark>” which will be your main reference point for your work</mark> during this part. It can be found in the link below: 

<u>https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/</u> 

<mark>This consists in a collection of guides aimed at assisting a user in setting up Nav2 for a new robot. As a starting point, the main ones of interest are:</mark> 

- **<mark>Setting Up Sensors:</mark>** <mark>Briefly explains the concept behind the Costmap2D package, which makes use of the sensor information to provide a representation of the robot’s environment in the form of an occupancy grid.</mark> 

- **<mark>Setting Up the Robot’s Footprint</mark>** <mark>: Discusses how to configure the footprint of your robot for the navigation algorithms used by Nav2, mainly to avoid collisions during planning.</mark> 

- **<mark>Setting Up Navigation Plugins</mark>** <mark>: Talks about how the robot can utilize different</mark> planner and controller algorithms to complete navigation tasks. 

<mark>Lastly, for configuring the different parameters for the components that make up the Nav2 stack, the starting point should be the default configurations from the Nav2 repository as indicated in the reference documentation. However, if you need to further adjust some of the parameters or wish to know more about a specific one, the</mark> configuration guide for each component can be found in the link below: 

- <u><mark>https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide /</mark></u> 

- <u><mark>https://github.com/ros-navigation/navigation2/tree/main/nav2_bringup</mark></u> 

#### **Setup** 

Use Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic, natively or in WSL2. You should work in the Linux filesystem (e.g. ~/trsa_lab2), not /mnt/c or /mnt/d, since working with ROS workspaces mounted in the Windows filesystem tends to be slower (adapt the archive location when necessary). Extract your TRSA_Lab2 archive to your $HOME: 



<!-- Start of picture text -->
Wi data 22/10/2026 14:49 File folder<br>BM docs 22/10/2026 14:49 File folder<br>@ r0s2_ws 22/10/2026 14:49 File folder<br>BB tools 22/10/2026 15:02 File folder<br>BB READMEmd 22/10/2026 14:49 Markdown 8KB<br><!-- End of picture text -->

©Secção de Robótica e Manufatura Integrada 

3 

_NOVA School of Science and Technology_ Departamento de Engenharia Eletrotécnica e Computadores Secção de Robótica e Manufatura Integrada 



<!-- Start of picture text -->
NovaSSeNCEEscHoot oFFESiRCLOC<br><!-- End of picture text -->

We’ll start by running a series of commands to ensure all necessary dependencies are installed and the simulation assets are downloaded and ready to be used. 

export TRSA_ROOT="$HOME/TRSA_Lab2" export TRSA_WS="$TRSA_ROOT/ros2_ws" source /opt/ros/jazzy/setup.bash sudo apt update sudo apt install -y build-essential cmake unzip git \ python3-colcon-common-extensions python3-rosdep \ ros-jazzy-ros-gz ros-jazzy-nav2-bringup ros-jazzy-navigation2 \ ros-jazzy-slam-toolbox ros-jazzy-robot-localization \ ros-jazzy-teleop-twist-keyboard ros-jazzy-ros2bag **if** [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ] **; then** sudo rosdep init **fi** rosdep update --rosdistro jazzy rosdep install --from-paths "$TRSA_WS/src" --ignore-src --rosdistro jazzy -y python3 "$TRSA_ROOT/tools/fetch_assets.py" --world all --robot holonomic \ --output "$TRSA_WS/src/trsa_warehouse/assets" find "$TRSA_WS/src" -path '*/scripts/*' -type f -exec chmod +x {} + cd "$TRSA_WS" 

<mark>Please note that the asset downloader requires internet access for missing models. It is not a preloaded/offline model bundle.</mark> 

In every new Ubuntu terminal initialise the environment by running: 

export TRSA_ROOT="$HOME/trsa_lab2_26/TRSA_Lab2_Student" export TRSA_WS="$TRSA_ROOT/ros2_ws" export ROS_DOMAIN_ID=42 export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST source /opt/ros/jazzy/setup.bash source "$TRSA_WS/install/local_setup.bash" 

These instructions can also be added to your `~/.bashrc` script to avoid having to repeat them every time a new terminal is opened. 

Keep the ROS domain, Gazebo partition and workspace identical in every terminal; do not run two Gazebo simulators together. 

#### **Task 1 – Understanding the provided robot/environment** 

Your objectives for this task are: 

   - Configuring the development environment. 

   - Analysing the provided files and code. 

   - Successfully running the simulation. 

- ©Secção de Robótica e Manufatura Integrada 

4 

_NOVA School of Science and Technology_ Departamento de Engenharia Eletrotécnica e Computadores Secção de Robótica e Manufatura Integrada 



- Analysing and understanding the TF tree. 

- Teleoperating the robot. 

You can start the simulator in terminal A by running: 

<mark>ros2 launch trsa_warehouse simulation.launch.py \ world:=1 publish_wheel_tf:=true \ rviz_config:="$(ros2 pkg prefix --share trsa_warehouse)/config/warehouse.rviz"</mark> 

At this stage the Gazebo simulation scenario and Rviz should both open: 



_Figure 1 - Gazebo and RViz_ 

At this stage, you can inspect the available topics and services in a second terminal. 

To visualize the TF tree, run: 

<mark>ros2 run tf2_tools view_frames</mark> 

Note that before mapping (running SLAM or localization with AMCL), there is no `map → odom` TF. Lastly, to teleoperate the robot, run: 

<mark>ros2 run teleop_twist_keyboard teleop_twist_keyboard \ --ros-args -p speed:=0.20 -p turn:=0.5 -p stamped:=false</mark> 

**Task 2 – Online SLAM and Saving the Map** 

Complete `slam.yaml` and `mapping.launch.py` using the SLAM Toolbox documentation. Restart the simulator after the Task 1 but this time use the `navigation.rviz` configuration instead. Start mapping, then drive through the aisles while avoiding obstacles. 

Once you’ve gone through the different steps, you should be able to map the provided simulated environment using your robot and SLAM. 

Your objectives for this task are: 

- Configuring SLAM. 

- Preparing the mapping launch file. 

- Mapping the environment while teleoperating the robot. 

- Saving the map. 

©Secção de Robótica e Manufatura Integrada 

5 

_NOVA School of Science and Technology_ Departamento de Engenharia Eletrotécnica e Computadores Secção de Robótica e Manufatura Integrada 



<!-- Start of picture text -->
NOVA SCHOOL OF<br>SCIENCE & TECHNOLOGY<br><!-- End of picture text -->

#### **Task 3 - AMCL, Nav2 and Route Goals** 

Configure `amcl.yaml` , `nav2.yaml` , `localization.launch.py` and `navigation.launch.py` . Once you launch AMCL, set the 2D pose estimate in RViz (after activating it, press the mouse button on the map to set the position, drag to set the orientation, then release), ensuring the laser scan aligns with the map. 

Once localization is working, you can launch the autonomous navigation with Nav2. The Gazebo chain of command for velocity commands is as follows: 

controller_server → cmd_vel_nav → velocity_smoother → cmd_vel_smoothed → collision_monitor → /cmd_vel (unstamped Twist) → ROS–Gazebo bridge 

You can use RViz to set navigation goals and test your Nav2 parameters. 

Lastly, use RViz Publish Point and `ros2 topic echo /clicked_point` to select four safe coordinates. Your client route template uses frame_id: map, and each waypoint needs numeric x, y, yaw (metres and radians). Complete `make_goal` , `navigate` , `execute_route` and `cancel_and_stop` in `route_client.py` . 

#### **Task 4 – Wheel / IMU Fusion** 

Use the official <u>robot_localization documentation</u> to configure a two-dimensional EKF that consumes /wheel/odom and /imu/data. The provided conditioned IMU does not supply usable absolute orientation. Fuse selected twist/gyro measurements; do not fuse /ground_truth/odom into the filter. 

- **Wheel-only** : simulator `publish_wheel_tf:=true` , no EKF. 

- **Observer EKF** : wheel retains `/odom` and TF; EKF publishes `/odometry/filtered` , `publish_tf:=false` . 

- **Active EKF** : simulator `publish_wheel_tf:=false` ; EKF publishes `/odom` and `odom → base_footprint` , `publish_tf:=true` . 

Implement `fusion.launch.py` and `bringup.launch.py` . Only one local TF publisher may be active; only SLAM or AMCL may publish `map → odom` . Do not change TF ownership during an active goal. 



<!-- Start of picture text -->
Wheel baseline Observer EKF Active EKF<br>source > PARALLE: > source<br>wheel_odom_interface wheel /odom + EKF /odometry/fitered EKF publishes Jodom and odom TF<br><!-- End of picture text -->

_Figure 2 - Local odometry ownership_ 

#### **Task 5 – Required Experiments** 

For the last task, four experiments need to be executed, each varying different parts of the system, as documented in Table 1. 

©Secção de Robótica e Manufatura Integrada 

6 

_NOVA School of Science and Technology_ Departamento de Engenharia Eletrotécnica e Computadores Secção de Robótica e Manufatura Integrada 



<!-- Start of picture text -->
NOVA SCHOOL OF<br>SCIENCE & TECHNOLOGY<br><!-- End of picture text -->

_Table 1 - Experiment Description for Task 5_ 

|**ID**|**Variable**|**Required interpretation**|
|---|---|---|
|**E1**|NavFnGridBased.use_astar: trueversus<br>false|Path, execution time, success/failure|
|**E2**|Two different local/global inflation radii|Clearance, tight-aisle feasibility, recovery|
|**E3**|Wheel-only vs observer/active wheel+IMU<br>EKF|Drift, yaw error, navigation behavior|
|**E4**|Deliberate goal failure or timeout; request<br>cancellation|Action status, zero command, motion<br>actually stopped|



Use the same map, four-waypoint route and initial-pose procedure in matched runs. Every experiment needs a record of parameter changes, a navigation action result and a discussion of failures. 

For each trial create a new results directory and archive the exact `nav2.yaml` , `ekf.yaml` when applicable, route, action-result JSON and <u>ROS bag. Start the bag before executing</u> the route, then stop it with Ctrl+C after the route ends. 

During E3 run `ros2 run trsa_warehouse fusion_record` in a separate terminal with `-ekf-topic /odometry/filtered` for an observer, or `/odom` for active EKF. Keep ground truth evaluation-only. 

For E4 cancel the active Nav2 action, then publish an explicit zero command after cancellation if needed. 

Students are encouraged to explore the analysis of these experiments and present the results in a suitable manner (e.g., additional visualizations, etc). 

#### **Submission (via Moodle)** 

Submit your implemented `trsa_lab2` package, saved SLAM map, `data/route.yaml` , run results and experiment evidence, a reproducibility `RUNME.md` and a concise technical report (recommended 3–5 pages). Include plots or numerical comparisons (no invented performance results), your choices of frames, footprint, controller and filter mask, and failures encountered. The provided `trsa_warehouse` should remain unchanged. 

|**Evaluation Criterion**|**Points**|
|---|---|
|ROS workspace, interfaces and TF|2|
|Mapping and saved map|3|
|AMCL and Nav2 configuration|4|
|EKF fusion and odometry ownership|4|
|Four controlled experiments|4|
|Route action client, cancellation and stopping|2|
|Reproducibility, Analysis and Implementation Quality|1|
|**Total**|**20**|



©Secção de Robótica e Manufatura Integrada 

7 

_NOVA School of Science and Technology_ Departamento de Engenharia Eletrotécnica e Computadores Secção de Robótica e Manufatura Integrada 



<!-- Start of picture text -->
N*VA<br>NovaSINEscH001 oFRovoo<br><!-- End of picture text -->

#### **Teaching Staff** 

Ricardo Peres <u>ra.peres@fct.unl.pt</u> **Lab/ Theoretical Classes** André Rocha <u>ad.rocha@fct.unl.pt</u> **Theoretical Classes** 

©Secção de Robótica e Manufatura Integrada 

8 

