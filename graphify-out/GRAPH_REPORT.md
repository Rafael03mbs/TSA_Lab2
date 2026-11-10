# Graph Report - lab2  (2026-11-10)

## Corpus Check
- Corpus is ~17,636 words - fits in a single context window. You may not need a graph.

## Summary
- 316 nodes · 522 edges · 24 communities (13 shown, 11 thin omitted)
- Extraction: 96% EXTRACTED · 4% INFERRED · 0% AMBIGUOUS · INFERRED: 22 edges (avg confidence: 0.88)
- Token cost: 4,200 input · 1,800 output

## Community Hubs (Navigation)
- External ROS 2 Interfaces
- SLAM Toolbox Configuration
- Robot Kinematics and SDF Model
- Route Validation and Math
- System Utilities and File IO
- Launch Orchestration and Modes
- ROS 2 Launch Framework
- Sensor Simulation and Adapter
- Robot Hardware and Diagnostics
- Autonomous Route Client
- Waypoint Route Templates
- Navigation Readiness Verification
- Environment Variables Configuration
- Fusion Evaluation and Recording
- Spatial TF Tree and Interfaces
- Lab Assignment Guidelines
- Package Architecture Responsibilities
- Velocity Routing and Safety
- Task 1 Setup and Validation
- Task 2 SLAM Mapping
- Task 3 AMCL Localization
- Quick Setup Instructions

## God Nodes (most connected - your core abstractions)
1. `ros__parameters` - 38 edges
2. `ros__parameters` - 15 edges
3. `prepare_files()` - 15 edges
4. `main()` - 12 edges
5. `Check` - 11 edges
6. `populate()` - 11 edges
7. `main()` - 9 edges
8. `StudentRoute` - 8 edges
9. `sub()` - 8 edges
10. `adapt_robot()` - 8 edges

## Surprising Connections (you probably didn't know these)
- `Route Assignment Specification` --references--> `StudentRoute`  [INFERRED]
  README.md → ros2_ws/src/trsa_lab2/trsa_lab2/route_client.py
- `Documento Oficial PDF Enunciado Lab 2` --semantically_similar_to--> `Enunciado do Trabalho Laboratorial 2`  [EXTRACTED] [semantically similar]
  TRSA_26_27_Lab2.pdf → TRSA_26_27_Lab2.md
- `setup()` --calls--> `prepare_files()`  [EXTRACTED]
  ros2_ws/src/trsa_warehouse/launch/simulation.launch.py → ros2_ws/src/trsa_warehouse/trsa_warehouse/model.py
- `setup()` --calls--> `resource_environment()`  [EXTRACTED]
  ros2_ws/src/trsa_warehouse/launch/simulation.launch.py → ros2_ws/src/trsa_warehouse/trsa_warehouse/model.py
- `main()` --calls--> `compare()`  [EXTRACTED]
  ros2_ws/src/trsa_warehouse/trsa_warehouse/fusion_record.py → ros2_ws/src/trsa_warehouse/trsa_warehouse/fusion_evaluation.py

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Lab 2 Navigation Pipeline Workflow** — planeamento_lab2_tarefa2_slam, planeamento_lab2_tarefa3_amcl, planeamento_lab2_tarefa4_ekf, planeamento_lab2_tarefa5_nav2 [EXTRACTED 0.95]
- **Coordinate Frames and TF Spatial Hierarchy** — planeamento_lab2_tf_tree, descricao_prof_arvore_tf_sensores, planeamento_lab2_geometria_cinematica [EXTRACTED 0.95]
- **Autonomous Velocity Command Chain with Collision Monitor** — planeamento_lab2_cadeia_comando_velocidade, readme_direct_command_routing, planeamento_lab2_tarefa5_nav2 [EXTRACTED 0.95]

## Communities (24 total, 11 thin omitted)

### Community 0 - "External ROS 2 Interfaces"
Cohesion: 0.08
Nodes (8): Tarefa 4: Fusão Sensorial com EKF, Tarefa 5: Navegação Autónoma Nav2 e Experiências, CMake Build Rules trsa_lab2, main(), main(), WheelOdomInterface, Enunciado Tarefa 4: Fusão com EKF, Enunciado Tarefa 5: Navegação e Avaliação

### Community 1 - "SLAM Toolbox Configuration"
Cohesion: 0.05
Nodes (40): Configuration YAML Requirements, angle_variance_penalty, base_frame, coarse_angle_resolution, coarse_search_angle_offset, correlation_search_space_dimension, correlation_search_space_resolution, correlation_search_space_smear_deviation (+32 more)

### Community 2 - "Robot Kinematics and SDF Model"
Cohesion: 0.11
Nodes (12): Geometria e Cinemática do Robô Móvel, CMake Build Rules trsa_warehouse, adapt_robot(), adapt_world(), add_sensor_link(), exclude_robot_visuals_from_lidar(), plugin(), prepare_files() (+4 more)

### Community 3 - "Route Validation and Math"
Cohesion: 0.10
Nodes (14): read_route(), compare(), interpolate(), interpolate_indexed(), diagonal_covariance(), NoiseConfig, relative_pose(), SensorErrors (+6 more)

### Community 4 - "System Utilities and File IO"
Cohesion: 0.17
Nodes (11): blob_sha(), included_models(), main(), populate(), copy(), repair_dae_textures(), request_bytes(), safe_path() (+3 more)

### Community 5 - "Launch Orchestration and Modes"
Cohesion: 0.11
Nodes (8): generate_launch_description(), setup(), generate_launch_description(), setup(), generate_launch_description(), setup(), generate_launch_description(), setup()

### Community 6 - "ROS 2 Launch Framework"
Cohesion: 0.14
Nodes (4): generate_launch_description(), setup(), generate_launch_description(), setup()

### Community 7 - "Sensor Simulation and Adapter"
Cohesion: 0.12
Nodes (16): accel_variance, gyro_bias, gyro_stddev, gyro_variance, profile, seed, use_sim_time, wheel_scale (+8 more)

### Community 8 - "Robot Hardware and Diagnostics"
Cohesion: 0.20
Nodes (4): angle_delta(), Check, main(), yaw()

### Community 10 - "Waypoint Route Templates"
Cohesion: 0.29
Nodes (6): Data Directory Storage Guidelines, frame_id, waypoints, x, y, yaw

### Community 12 - "Environment Variables Configuration"
Cohesion: 0.33
Nodes (5): ROS_AUTOMATIC_DISCOVERY_RANGE, ROS_DOMAIN_ID, env.sh script, TRSA_ROOT, TRSA_WS

### Community 14 - "Spatial TF Tree and Interfaces"
Cohesion: 0.67
Nodes (3): Árvore TF e Sensores do Robô, Hierarquia da Árvore de Transformadas TF, Fixed ROS Interfaces and Topics

### Community 15 - "Lab Assignment Guidelines"
Cohesion: 0.67
Nodes (3): Fluxo de Trabalho das Tarefas do Laboratório, Enunciado do Trabalho Laboratorial 2, Documento Oficial PDF Enunciado Lab 2

## Knowledge Gaps
- **27 isolated node(s):** `TRSA_ROOT`, `TRSA_WS`, `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE`, `Arquitetura Global e Divisão de Responsabilidades` (+22 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 160 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **11 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `StudentRoute` connect `Autonomous Route Client` to `External ROS 2 Interfaces`?**
  _High betweenness centrality (0.048) - this node is a cross-community bridge._
- **Are the 4 inferred relationships involving `main()` (e.g. with `.lift_test()` and `.motion_test()`) actually correct?**
  _`main()` has 4 INFERRED edges - model-reasoned connections that need verification._
- **What connects `TRSA_ROOT`, `TRSA_WS`, `ROS_DOMAIN_ID` to the rest of the system?**
  _27 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `External ROS 2 Interfaces` be split into smaller, more focused modules?**
  _Cohesion score 0.07585568917668825 - nodes in this community are weakly interconnected._
- **Why does `main()` connect `Robot Hardware and Diagnostics` to `External ROS 2 Interfaces`, `Robot Kinematics and SDF Model`, `Route Validation and Math`, `System Utilities and File IO`?**
  _High betweenness centrality (0.039) - this node is a cross-community bridge._
- **Should `SLAM Toolbox Configuration` be split into smaller, more focused modules?**
  _Cohesion score 0.04878048780487805 - nodes in this community are weakly interconnected._
- **Why does `Recorder` connect `Fusion Evaluation and Recording` to `External ROS 2 Interfaces`?**
  _High betweenness centrality (0.022) - this node is a cross-community bridge._