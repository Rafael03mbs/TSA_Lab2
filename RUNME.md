# RUNME — Reproducibility Guide (TRSA Lab 2)

Este guia descreve os comandos exatos para compilar o *workspace*, validar o ambiente e reproduzir todas as tarefas (Tasks 1 a 5) e experiências controladas (**E1** a **E4**) do Laboratório 2 de **Tecnologias para Robótica e Sistemas Autónomos (TRSA)**.

---

## 1. Preparação do Ambiente e Compilação

Em **todos** os terminais utilizados, carregar o ficheiro de ambiente na raiz do repositório:

```bash
cd ~/TRSA_Lab2
source env.sh
```

Para compilar o *workspace* ROS 2 (`trsa_warehouse` + `trsa_lab2`):

```bash
cd ~/TRSA_Lab2/ros2_ws
colcon build --symlink-install
source install/local_setup.bash
```

Validação estática do modelo URDF/SDF e das dependências instaladas:

```bash
ros2 run trsa_warehouse validate_model
ros2 run trsa_warehouse validate_navigation
```

---

## 2. Task 1 — Simulação, Interfaces ROS e Teleoperação

Iniciar o simulador Gazebo + RViz com o robô na pose inicial $(0, 0, 0)$:

```bash
ros2 launch trsa_warehouse simulation.launch.py
```

Num segundo terminal, verificar os tópicos, covariâncias e árvore de transformações (`odom -> base_footprint -> base_link -> ...`):

```bash
ros2 run trsa_warehouse check
```

Para teleoperar manualmente (nunca em simultâneo com o Nav2):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## 3. Task 2 — SLAM Online e Gravação do Mapa

Com a simulação a correr (`ros2 launch trsa_warehouse simulation.launch.py`), iniciar o `slam_toolbox` em modo *online async*:

```bash
ros2 launch trsa_lab2 mapping.launch.py
```

Ou usando diretamente o *bringup* integrado em modo de mapeamento sem Nav2:

```bash
ros2 launch trsa_lab2 bringup.launch.py mode:=mapping navigation:=false
```

Após percorrer o armazém por teleoperação, gravar o mapa em `data/maps/warehouse_map`:

```bash
ros2 run nav2_map_server map_saver_cli -f "$TRSA_ROOT/data/maps/warehouse_map"
```

Ficheiros gerados:
- `data/maps/warehouse_map.yaml`
- `data/maps/warehouse_map.pgm` (`280 x 416` células @ `0.05 m/célula`)

---

## 4. Task 3 — Localização AMCL, Navegação Nav2 e Cliente de Rota

### 4.1 Lançamento Modular (Wheel-only)

Em terminais separados (após `source env.sh`):

```bash
# Terminal 1: Simulador
ros2 launch trsa_warehouse simulation.launch.py rviz_config:="$TRSA_WS/src/trsa_warehouse/config/navigation.rviz"

# Terminal 2: Localização (map_server + AMCL com pose inicial em (0,0,0))
ros2 launch trsa_lab2 localization.launch.py map:="$TRSA_ROOT/data/maps/warehouse_map.yaml"

# Terminal 3: Stack Nav2 (8 servidores + collision_monitor como publicador final em /cmd_vel)
ros2 launch trsa_lab2 navigation.launch.py

# Terminal 4: Verificação de prontidão
ros2 run trsa_warehouse nav_check --without-ekf
```

### 4.2 Execução da Rota de 4 Waypoints (`route_client`)

A rota definida sobre o mapa gravado encontra-se em `data/route.yaml` (`frame_id: map`):
1. `(-3.50, -7.50, yaw: 1.571)` — corredor inferior esquerdo
2. `(-3.50,  6.50, yaw: 0.067)` — subida pelo corredor esquerdo até ao topo
3. `( 0.84,  6.79, yaw: -1.215)` — topo central
4. `( 5.78, -6.51, yaw: 2.382)` — corredor inferior direito

Para executar a rota completa e guardar o resultado JSON:

```bash
ros2 run trsa_lab2 route_client \
  --route "$TRSA_ROOT/data/route.yaml" \
  --timeout 150.0 \
  --output "$TRSA_ROOT/data/results/action_result.json"
```

---

## 5. Task 4 — Fusão Sensorial EKF (`robot_localization`) e `bringup.launch.py`

O ficheiro `ros2_ws/src/trsa_lab2/launch/bringup.launch.py` orquestra o simulador, o EKF (`config/ekf.yaml`), o módulo de mapeamento/localização e o arranque do Nav2 (aguardando que o `nav_check --startup` valide `/clock`, `/scan`, `/odom`, `/map` e a árvore TF antes de lançar os servidores do Nav2).

### Modo 1 — *Wheel-only Baseline* (`wheel_odom_interface` publica `/odom` e TF `odom -> base_footprint`)

```bash
ros2 launch trsa_lab2 bringup.launch.py \
  mode:=localization \
  map:="$TRSA_ROOT/data/maps/warehouse_map.yaml" \
  use_ekf:=false \
  odometry_source:=wheel \
  navigation:=true
```

### Modo 2 — *Observer EKF* (`wheel_odom_interface` controla `/odom` + TF; EKF publica em `/odometry/filtered` com `publish_tf:=false`)

```bash
ros2 launch trsa_lab2 bringup.launch.py \
  mode:=localization \
  map:="$TRSA_ROOT/data/maps/warehouse_map.yaml" \
  use_ekf:=true \
  odometry_source:=wheel \
  navigation:=true
```

Validação e registo comparativo EKF vs Rodas vs Ground Truth:

```bash
ros2 run trsa_warehouse nav_check
ros2 run trsa_warehouse fusion_record --duration 150 --ekf-topic /odometry/filtered \
  --output "$TRSA_ROOT/data/fusion/observer_run"
```

### Modo 3 — *Active EKF* (`wheel_odom_interface` desligado; `ekf_filter_node` publica `/odom` e TF `odom -> base_footprint`)

```bash
ros2 launch trsa_lab2 bringup.launch.py \
  mode:=localization \
  map:="$TRSA_ROOT/data/maps/warehouse_map.yaml" \
  use_ekf:=true \
  odometry_source:=ekf \
  navigation:=true
```

Validação e registo comparativo:

```bash
ros2 run trsa_warehouse nav_check
ros2 run trsa_warehouse fusion_record --duration 150 --ekf-topic /odom \
  --output "$TRSA_ROOT/data/fusion/active_run"
```

---

## 6. Task 5 — Reprodução das Experiências Controladas (E1 a E4)

Todos os artefactos das experiências estão arquivados em `data/results/<ensaio>/` (contendo `nav2.yaml`, `ekf.yaml` quando aplicável, `route.yaml`, `action_result.json`, `nav_check.json`, `experiment_meta.json` e o diretório `rosbag/`) e em `data/fusion/`.

### E1 — Planeador Global `NavFn`: Dijkstra (`use_astar: false`) vs A* (`use_astar: true`)
- **Ensaios**: `data/results/E1a_dijkstra/` e `data/results/E1b_astar/`
- **Reprodução**:
  ```bash
  # Em nav2.yaml definir planner_server.ros__parameters.GridBased.use_astar: false (E1a) ou true (E1b)
  ros2 launch trsa_lab2 bringup.launch.py mode:=localization \
    map:="$TRSA_ROOT/data/maps/warehouse_map.yaml" use_ekf:=false odometry_source:=wheel
  # Noutro terminal, gravar rosbag antes de iniciar a rota:
  ros2 bag record -o "$TRSA_ROOT/data/results/E1a_dijkstra/rosbag" \
    /clock /tf /tf_static /scan /odom /wheel/odom /ground_truth/odom /cmd_vel /plan /local_plan
  # Executar a rota:
  ros2 run trsa_lab2 route_client --route "$TRSA_ROOT/data/route.yaml" \
    --output "$TRSA_ROOT/data/results/E1a_dijkstra/action_result.json"
  ```

### E2 — Raios de Inflação dos Costmaps (`inflation_radius: 0.35 m` vs `0.75 m`)
- **Ensaios**: `data/results/E2a_inflation_035/` e `data/results/E2b_inflation_075/`
- **Reprodução**:
  Alterar `inflation_layer.inflation_radius` em `local_costmap` e `global_costmap` no `nav2.yaml` para `0.35` (**E2a**) e `0.75` (**E2b**), mantendo os restantes parâmetros iguais a **E1a**.

### E3 — Modos de Odometria e Fusão EKF sob Deriva das Rodas (`sensor_profile:=wheel_drift`)
- **Ensaios**:
  - `data/results/E3a_wheel_only/` (`use_ekf:=false odometry_source:=wheel sensor_profile:=wheel_drift`)
  - `data/results/E3b_observer_ekf/` (`use_ekf:=true odometry_source:=wheel sensor_profile:=wheel_drift` + `fusion_record --ekf-topic /odometry/filtered`)
  - `data/results/E3c_active_ekf/` (`use_ekf:=true odometry_source:=ekf sensor_profile:=wheel_drift` + `fusion_record --ekf-topic /odom`)

### E4 — Cancelamento Deliberado e Timeout com Paragem Segura Verificada
- **Ensaios**:
  - `data/results/E4a_cancel_in_motion/`: cancelamento explícito em movimento (`--cancel-after 12.0`):
    ```bash
    ros2 run trsa_lab2 route_client --route "$TRSA_ROOT/data/route.yaml" \
      --cancel-after 12.0 --output "$TRSA_ROOT/data/results/E4a_cancel_in_motion/action_result.json"
    ```
  - `data/results/E4b_timeout_and_stop/`: *timeout* deliberado no primeiro segmento (`--timeout 8.0`) seguido de cancelamento automático e paragem com `Twist` zero verificado em `/odom` e `/cmd_vel`:
    ```bash
    ros2 run trsa_lab2 route_client --route "$TRSA_ROOT/data/route.yaml" \
      --timeout 8.0 --output "$TRSA_ROOT/data/results/E4b_timeout_and_stop/action_result.json"
    ```
