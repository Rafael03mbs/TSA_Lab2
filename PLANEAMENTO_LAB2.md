# Arquitetura e Planeamento Completo — TRSA Lab 2
**SLAM, Fusão Sensorial e Navegação Autónoma (ROS 2 Jazzy & Gazebo Harmonic)**

---

## Parte 1: Arquitetura Global do Sistema

### 1.1 Visão Geral e Divisão de Responsabilidades
O projeto divide-se em dois pacotes ROS 2 dentro de `ros2_ws/src`:

| Pacote | Papel no Sistema | Regra de Modificação |
| :--- | :--- | :--- |
| **`trsa_warehouse`** | Simulador Gazebo Harmonic, modelo URDF/SDF dinâmico (`logistic_robot`), ponte ROS–Gazebo (`warehouse_bridge`), condicionamento de sensores (`sensor_adapter`), odometria de rodas (`wheel_odom_interface`) e ferramentas de validação/avaliação (`validate_model`, `check`, `nav_check`, `fusion_record`). | **Fornecido — NÃO MODIFICAR** |
| **`trsa_lab2`** | Configurações YAML (`slam.yaml`, `amcl.yaml`, `ekf.yaml`, `nav2.yaml`), ficheiros de *launch* (`mapping`, `localization`, `navigation`, `fusion`, `bringup`), cliente de ação `NavigateToPose` (`route_client.py`) e scripts executáveis. | **Pacote do Aluno — A IMPLEMENTAR** |

---

### 1.2 Geometria, Cinemática e Sensores do Robô (`logistic_robot`)
A análise ao ficheiro `trsa_warehouse/trsa_warehouse/model.py` revela as especificações físicas exatas que terão de ser refletidas nos ficheiros de configuração (`nav2.yaml`, `amcl.yaml`, `slam.yaml`, `ekf.yaml`):

* **Referencial Base no Solo**: `base_footprint` (colocado no eixo motriz sobre o plano nominal do solo; a junta fixa `base_to_base_footprint` liga a `base_link` com offset `xyz = [-0.05, 0.0, 0.054]` m).
* **Dimensões Físicas (Footprint)**:
  * Corpo (`base_link`): caixa de `0.532 × 0.532 × 0.188` m.
  * Plataforma superior (`platform_link`): caixa de `0.55 × 0.55 × 0.04` m.
  * **Raio / Footprint para o Nav2**: Um footprint poligonal centrado/ajustado a ~`0.55 × 0.55` m (ou `robot_radius` de ~`0.39–0.40` m / polígono explícito `[ [0.30, 0.30], [0.30, -0.30], [-0.35, -0.30], [-0.35, 0.30] ]` tendo em conta o offset de `-0.05` m do `base_footprint` e a posição do LiDAR em `+0.30` m).
* **Tração Diferencial (`DiffDrive`)**:
  * Separação entre rodas (`wheel_separation`): `0.576` m; raio da roda (`wheel_radius`): `0.10` m.
  * Limites cinemáticos no Gazebo:
    * Velocidade linear: `[-0.6, +0.6]` m/s | Aceleração linear: `[-1.5, +1.5]` m/s².
    * Velocidade angular: `[-1.2, +1.2]` rad/s | Aceleração angular: `[-3.0, +3.0]` rad/s².
* **LiDAR 2D (`laser_frame`)**:
  * Posição relativa a `base_link`: `xyz = [0.30, 0.0, 0.25]` m.
  * Taxa: `10` Hz | Amostras: `360` (`-π` a `+π` rad) | Alcance: `0.10` m a `20.0` m | Ruído gaussiano: `σ = 0.005` m.
  * Tópico ROS: `/scan` (`sensor_msgs/msg/LaserScan`, QoS `SENSOR_DATA`).
* **IMU (`imu_link`)**:
  * Posição relativa a `base_link`: `xyz = [0.0, 0.0, 0.08]` m | Taxa: `50` Hz.
  * Tópico bruto: `/imu` -> condicionado por `sensor_adapter` para `/imu/data` (`sensor_msgs/msg/Imu`).
  * **Nota crítica**: Em `/imu/data`, a orientação absoluta é desativada propositadamente (`orientation_covariance[0] = -1.0`). Apenas a velocidade angular `ω_z` (`angular_velocity.z`, variância nominal `9e-6` rad²/s²) está disponível e deve ser fundida no EKF.

---

### 1.3 Fluxo de Dados, Sensores e Cadeia de Comando de Velocidade

```mermaid
flowchart TD
    subgraph Gazebo["Gazebo Harmonic + warehouse_bridge"]
        GZ_SCAN["GPU LiDAR"] -->|/scan| SCAN_TOPIC["/scan (laser_frame)"]
        GZ_ODOM["DiffDrive Odometry"] -->|/wheel/odom_raw| SA["sensor_adapter"]
        GZ_IMU["IMU Sensor"] -->|/imu| SA
        GZ_GT["OdometryPublisher"] -->|/ground_truth/odom| GT["Avaliação APENAS (fusion_record)"]
        CMD_VEL["/cmd_vel (Twist unstamped)"] -->|ROS_TO_GZ| GZ_DIFF["DiffDrive Controller"]
    end

    subgraph LocalOdom["Odometria Local (Apenas 1 Dono de /odom e TF odom->base_footprint)"]
        SA -->|/wheel/odom| WOI["wheel_odom_interface (Modo Wheel / Observer)"]
        SA -->|/wheel/odom + /imu/data| EKF["ekf_filter_node (Modo Observer / Active)"]
        WOI -->|Modo Wheel| ODOM_OUT["/odom + TF (odom -> base_footprint)"]
        EKF -->|Modo Observer| EKF_OBS["/odometry/filtered (publish_tf=false)"]
        EKF -->|Modo Active| ODOM_OUT
    end

    subgraph GlobalLoc["Mapeamento / Localização Global (Apenas 1 Dono de TF map->odom)"]
        SCAN_TOPIC --> SLAM["slam_toolbox (Task 2: Mapping)"]
        SCAN_TOPIC --> AMCL["amcl + map_server (Task 3-5: Localization)"]
        ODOM_OUT --> SLAM
        ODOM_OUT --> AMCL
        SLAM -->|TF| MAP_ODOM["TF (map -> odom) + /map"]
        AMCL -->|TF| MAP_ODOM
    end

    subgraph Nav2Stack["Stack de Navegação Autónoma (Nav2)"]
        RC["route_client.py (/navigate_to_pose)"] --> BT["bt_navigator"]
        BT --> PLAN["planner_server (NavFn)"]
        BT --> CTRL["controller_server (DWB / MPPI / RPP)"]
        CTRL -->|cmd_vel_nav| SMOOTH["velocity_smoother"]
        SMOOTH -->|cmd_vel_smoothed| CMON["collision_monitor"]
        CMON -->|/cmd_vel| CMD_VEL
    end
```

---

### 1.4 Árvore de Transformadas (TF Tree) e Regras de Propriedade

```mermaid
flowchart TD
    MAP["map"]
    ODOM["odom"]
    BF["base_footprint"]
    BL["base_link"]
    LF["laser_frame"]
    IL["imu_link"]
    PL["platform_link"]
    WL["left/right_wheel_link & casters"]

    MAP -->|"slam_toolbox OU amcl (NUNCA ambos)"| ODOM
    ODOM -->|"wheel_odom_interface OU ekf_filter_node (NUNCA ambos)"| BF
    BF -->|"robot_state_publisher (fixo: -0.05, 0, 0.054)"| BL
    BL -->|"robot_state_publisher (fixo: 0.30, 0, 0.25)"| LF
    BL -->|"robot_state_publisher (fixo: 0, 0, 0.08)"| IL
    BL -->|"robot_state_publisher + /joint_states"| PL
    BL -->|"robot_state_publisher + /joint_states"| WL
```

> [!IMPORTANT]
> **Regras Estritas de Propriedade (Verificadas por `nav_check`)**:
> 1. **Apenas um simulador Gazebo** pode estar em execução de cada vez.
> 2. **Exatamente um nó** pode publicar em `/odom` (`wheel_odom_interface` ou `ekf_filter_node`) e a transformada `odom -> base_footprint`.
> 3. **Exatamente um nó** pode publicar a transformada `map -> odom` (`slam_toolbox` ou `amcl`).
> 4. **Todos os comandos de velocidade** no ROS 2 Jazzy têm de usar `enable_stamped_cmd_vel: false` (`geometry_msgs/msg/Twist` simples), sendo o `collision_monitor` o último publicador autónomo em `/cmd_vel`.

---

## Parte 2: Planeamento Detalhado Task a Task

---

### Task 1 — Compreensão do Ambiente, TF e Teleoperação
**Objetivo**: Garantir que o ambiente ROS 2 Jazzy + Gazebo Harmonic está funcional, que os *assets* 3D foram descarregados e validados, e inspecionar os tópicos, serviços e a árvore TF base antes de existir mapeamento.

#### Passos de Execução Planeados:
1. **Verificação de Dependências e Assets**:
   * Confirmar se a pasta `ros2_ws/src/trsa_warehouse/assets` contém os modelos e mundos descarregados via `tools/fetch_assets.py`.
   * Compilar o workspace com `colcon build --symlink-install --parallel-workers 1`.
   * Executar `ros2 run trsa_warehouse validate_model` para validar a conversão URDF $\rightarrow$ SDF, malhas 3D, máscara de visibilidade do LiDAR e pacotes Nav2 instalados.
2. **Arranque e Diagnóstico da Simulação Base**:
   * Lançar a simulação com `publish_wheel_tf:=true` e `warehouse.rviz`.
   * Executar `ros2 run trsa_warehouse check` (e opcionalmente `--motion` e `--lift`) para comprovar que `/clock`, `/odom`, `/ground_truth/odom`, `/imu`, `/scan` e `/joint_states` estão ativos e com *frames* corretos.
3. **Análise da Árvore TF e Tópicos**:
   * Gerar o diagrama TF com `ros2 run tf2_tools view_frames` e documentar a ausência da ligação `map -> odom` nesta fase.
   * Registar taxas (`ros2 topic hz`) e estruturas de mensagens (`ros2 topic echo --once`) para o relatório.
4. **Teleoperação Manual**:
   * Conduzir o robô com `teleop_twist_keyboard` (`speed:=0.20`, `turn:=0.5`, `stamped:=false`) e observar o alinhamento dos scans LiDAR no RViz no referencial `odom`.

---

### Task 2 — SLAM Online e Criação do Mapa
**Objetivo**: Configurar o `slam_toolbox` em modo *online async*, lançar o mapeamento, conduzir o robô pelos corredores do armazém e guardar o mapa final em `data/maps/`.

#### Ficheiros a Implementar:
1. **`ros2_ws/src/trsa_lab2/config/slam.yaml`**:
   * Estrutura de parâmetros para `slam_toolbox:` $\rightarrow$ `ros__parameters:`.
   * **Referenciais e Tópicos**:
     * `odom_frame: odom`
     * `map_frame: map`
     * `base_frame: base_footprint`
     * `scan_topic: /scan`
     * `use_sim_time: true`
     * `mode: mapping`
   * **Parâmetros de Resolução, Solver e Scan Matching**:
     * `resolution: 0.05` (m/pixel)
     * `max_laser_range: 20.0` (igual ao alcance máximo do GPU LiDAR do robô)
     * `minimum_travel_distance: 0.2` a `0.3` m e `minimum_travel_heading: 0.2` rad (para atualizar scans de forma estável em corredores longos)
     * Solver Ceres (`solver_plugin: solver_plugins::CeresSolver`), *loop closure* (`do_loop_closing: true`) e `transform_publish_period: 0.02` (50 Hz para `map -> odom`).
2. **`ros2_ws/src/trsa_lab2/launch/mapping.launch.py`**:
   * Ler o argumento `use_sim_time` (default `'true'`) e opcionalmente `slam_params_file` (apontando por defeito para `config/slam.yaml` do pacote `trsa_lab2`).
   * Incluir `slam_toolbox/launch/online_async_launch.py` passando `use_sim_time` e `slam_params_file` (nota: em ROS 2 Jazzy, verificar se `autostart` / lifecycle do `slam_toolbox` requer ativação ou se o `online_async_launch.py` já gere a transição de lifecycle automaticamente).

#### Procedimento Operacional:
1. Iniciar a simulação com `navigation.rviz` e lançar `mapping.launch.py`.
2. Teleoperar o robô suavemente (velocidades baixas para evitar *wheel slip* ou distorção angular) percorrendo todos os corredores do `world:=1` e fechando laços (*loop closures*).
3. Guardar o mapa em `data/maps/` usando `nav2_map_server/map_saver_cli`:
   * `ros2 run nav2_map_server map_saver_cli -f "$TRSA_ROOT/data/maps/warehouse_map"`
   * Validar o ficheiro `.yaml` e `.pgm` gerados com a função `validate_map` do `trsa_warehouse`.

---

### Task 3 — Localização AMCL, Navegação Nav2 e Cliente de Rota
**Objetivo**: Configurar a localização estática sobre o mapa gravado (`map_server` + `amcl`), configurar todos os servidores da stack Nav2 incluindo o `collision_monitor`, e implementar o cliente de ação `route_client.py` para executar uma rota de 4 waypoints.

#### Ficheiros a Implementar:

1. **`ros2_ws/src/trsa_lab2/config/amcl.yaml`**:
   * Deve conter a configuração para `amcl` e `map_server` (pois `nav2_bringup/launch/localization_launch.py` passa o mesmo `params_file` a ambos os nós e ao `lifecycle_manager_localization`).
   * **Parâmetros-chave do `amcl`**:
     * `use_sim_time: true`
     * `base_frame_id: "base_footprint"`, `odom_frame_id: "odom"`, `global_frame_id: "map"`
     * `scan_topic: /scan` (ou `scan`)
     * `robot_model_type: "nav2_amcl::DifferentialMotionModel"`
     * Partículas: `min_particles: 500`, `max_particles: 2000`
     * Modelo de feixe laser: `laser_model_type: "likelihood_field"`, `laser_max_range: 20.0`, `laser_min_range: 0.1`, `max_beams: 60`
     * `tf_broadcast: true` (publica `map -> odom`)
     * Opção útil para reprodutibilidade nas experiências (Task 5): configurar `set_initial_pose: true` e `initial_pose: {x: 0.0, y: 0.0, z: 0.0, yaw: 0.0}` (correspondente ao spawn do robô no Gazebo), garantindo que o AMCL publica `map -> odom` logo no arranque, sem prejuízo de poder ser ajustado via RViz *2D Pose Estimate*.

2. **`ros2_ws/src/trsa_lab2/launch/localization.launch.py`**:
   * Validar que o argumento `map` foi fornecido e existe em disco (usando `trsa_warehouse.navigation_config.validate_map` ou validação equivalente, levantando erro claro caso `map:=''`).
   * Incluir `nav2_bringup/launch/localization_launch.py` com `use_sim_time`, `map`, `params_file` (`config/amcl.yaml`), `use_composition: 'False'` e `autostart: 'true'`.

3. **`ros2_ws/src/trsa_lab2/config/nav2.yaml`**:
   * Tem de configurar **todos os 8 nós verificados por `nav_check.py`** (`NAV_NODES`):
     1. `bt_navigator`
     2. `controller_server`
     3. `smoother_server`
     4. `planner_server`
     5. `behavior_server`
     6. `waypoint_follower`
     7. `velocity_smoother`
     8. `collision_monitor`
   * **Atenções críticas na adaptação do `nav2_params.yaml` do ROS 2 Jazzy**:
     * `enable_stamped_cmd_vel: false` em todos os nós que lidam com `Twist` (`controller_server`, `behavior_server`, `velocity_smoother`, `collision_monitor`, `bt_navigator`).
     * Remover placeholders upstream inválidos como `KEEPOUT_ZONE_ENABLED` ou `SPEED_ZONE_ENABLED`.
     * **Referenciais**: `global_frame: map` (no `global_costmap`, `bt_navigator`, `behavior_server` global), `global_frame: odom` (no `local_costmap`), `robot_base_frame: base_footprint` em todos os componentes!
     * **Footprint e Costmaps (`local_costmap` e `global_costmap`)**:
       * Definir `footprint: "[ [0.30, 0.29], [0.30, -0.29], [-0.35, -0.29], [-0.35, 0.29] ]"` (cobrindo a plataforma de `0.55 × 0.55` m mais o LiDAR frontal em `+0.30` m relativamente a `base_footprint`).
       * `obstacle_layer` / `voxel_layer`: fonte de observação `/scan` (`sensor_msgs/msg/LaserScan`, `clearing: true`, `marking: true`, `max_obstacle_height: 2.0`, `obstacle_max_range: 10.0`, `raytrace_max_range: 12.0`).
       * `inflation_layer`: `inflation_radius` (ex.: `0.55` m nominal) e `cost_scaling_factor` (ex.: `3.0`).
     * **Planner Global (`planner_server`)**:
       * Plugin `GridBased`: `nav2_navfn_planner::NavfnPlanner`, com `use_astar: false` (ou `true`, que será variado na Experiência E1), `tolerance: 0.25`.
     * **Controller Local (`controller_server`)**:
       * Configurar `FollowPath` (ex.: `dwb_core::DWBLocalPlanner` ou `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`) respeitando os limites do robô (`max_vel_x: 0.4`, `max_vel_theta: 0.8`, `acc_lim_x: 1.0`, `acc_lim_theta: 2.0`, `min_vel_y: 0.0`, `max_vel_y: 0.0`).
     * **Cadeia de Velocidades (`velocity_smoother` $\rightarrow$ `collision_monitor`)**:
       * `velocity_smoother`: recebe `cmd_vel_nav` e publica em `cmd_vel_smoothed`.
       * `collision_monitor`: `cmd_vel_in_topic: "cmd_vel_smoothed"`, `cmd_vel_out_topic: "/cmd_vel"`, `base_frame_id: "base_footprint"`, `odom_frame_id: "odom"`, com polígono `PolygonStop` / `PolygonSlow` ou `Approach` usando a fonte `/scan`.

4. **`ros2_ws/src/trsa_lab2/launch/navigation.launch.py`**:
   * Incluir `nav2_bringup/launch/navigation_launch.py` com:
     * `use_sim_time: LaunchConfiguration('use_sim_time')`
     * `params_file`: caminho para `config/nav2.yaml`
     * `use_composition: 'False'`
     * `autostart: 'true'`
   * **Verificação Crítica**: Confirmar no `navigation_launch.py` instalado no sistema (`/opt/ros/jazzy/share/nav2_bringup/launch/navigation_launch.py`) se o `collision_monitor` já faz parte dos nós lançados e quais os remappings de `/cmd_vel` aplicados por omissão, garantindo que `velocity_smoother` **não** publica diretamente em `/cmd_vel` e que `collision_monitor` é o único publicador final em `/cmd_vel`.

5. **Seleção dos 4 Waypoints (`data/route.yaml`)**:
   * Com o mapa aberto no RViz, usar a ferramenta *Publish Point* e `ros2 topic echo /clicked_point` para escolher 4 coordenadas seguras e bem distribuídas nos corredores do armazém.
   * Preencher `data/route.yaml` (e `ros2_ws/src/trsa_lab2/maps/route_template.yaml` se desejado) com `frame_id: map` e 4 entradas `{x, y, yaw}` numéricas finitas.

6. **Cliente de Ação (`trsa_lab2/route_client.py` + `scripts/route_client` + `CMakeLists.txt`)**:
   * **Atenção ao Build System**: O ficheiro `CMakeLists.txt` de `trsa_lab2` atualmente só instala `launch config maps`. É necessário criar o executável `ros2_ws/src/trsa_lab2/scripts/route_client` (que invoca `from trsa_lab2.route_client import main; main()`) e adicionar `install(PROGRAMS scripts/route_client DESTINATION lib/${PROJECT_NAME})` ao `CMakeLists.txt`!
   * **Métodos a implementar em `StudentRoute`**:
     * `make_goal(self, waypoint)`:
       * Instanciar `NavigateToPose.Goal()`.
       * Preencher `goal.pose.header.frame_id = 'map'` e `goal.pose.header.stamp = self.get_clock().now().to_msg()`.
       * Posição: `x = float(waypoint['x'])`, `y = float(waypoint['y'])`, `z = 0.0`.
       * Orientação (conversão de `yaw` para quaternião 2D): `qz = math.sin(yaw / 2.0)`, `qw = math.cos(yaw / 2.0)`, `qx = 0.0`, `qy = 0.0`.
     * `navigate(self, waypoint, timeout)`:
       * Esperar pelo servidor `/navigate_to_pose` (`self.action.wait_for_server(...)`).
       * Enviar o goal de forma assíncrona (`send_goal_async`), guardando a *future* em `self.pending`.
       * Aguardar aceitação (lidando com aceitação tardia ou cancelamento durante o envio). Se rejeitado (`not goal_handle.accepted`), registar em `self.records` e retornar `False`.
       * Guardar `self.active = goal_handle` e obter `result_future = goal_handle.get_result_async()`.
       * Monitorizar até concluir ou atingir `timeout` (em tempo de simulação/wall time) ou pedido de cancelamento:
         * Se ocorrer `timeout`, chamar `self.cancel_and_stop()`, registar o estado de timeout/cancelamento em `self.records` e retornar `False`.
       * Verificar o código de estado final (`GoalStatus.STATUS_SUCCEEDED == 4`). Distinguir claramente aceitação de sucesso! Registar métricas (waypoint, tempos de início/fim/duração, status code, resultado) em `self.records` e retornar `True` **apenas** se `STATUS_SUCCEEDED`.
     * `execute_route(self, waypoints, timeout)`:
       * Iterar sequencialmente pelos waypoints.
       * Chamar `self.navigate(wp, timeout)` para cada um.
       * **Regra de Segurança**: Parar imediatamente no primeiro goal que falhe (rejeitado, abortado, cancelado ou *timed out*). Nunca enviar o goal seguinte após uma falha.
     * `cancel_and_stop(self)`:
       * Marcar `self.cancel_requested = True`.
       * Se existir um goal pendente (`self.pending`), aguardar brevemente pelo `goal_handle` para o poder cancelar.
       * Se existir `self.active`, chamar `self.active.cancel_goal_async()`, aguardar confirmação de cancelamento (`CancelGoal.Response`) e o resultado terminal da ação.
       * Após cancelar o Nav2, publicar repetidamente `Twist()` nulo (zeros) em `/cmd_vel` através de `self.zero_pub` e subscrever/verificar `/odom` (e `/cmd_vel`) até confirmar que a velocidade linear e angular do robô caíram efetivamente para ~`0.0`.
       * Guardar todas as evidências (timestamp do pedido, resposta do cancelamento, estado terminal, velocidades antes/depois da paragem) no dicionário `self.safety`.
     * `main()`:
       * Processar argumentos CLI (ex.: `--route`, `--timeout`, `--output` para ficheiro JSON de resultados, e eventual flag `--cancel-after` para apoiar a Experiência E4).
       * Ler e validar a rota com `read_route()`, executar `execute_route()`, tratar `KeyboardInterrupt` chamando `cancel_and_stop()`, e gravar `records` + `safety` num ficheiro JSON estruturado.

---

### Task 4 — Fusão Sensorial Rodas + IMU com EKF (`robot_localization`)
**Objetivo**: Configurar um Filtro de Kalman Estendido (EKF) 2D no pacote `robot_localization` que funda a odometria das rodas (`/wheel/odom`) e o giroscópio da IMU (`/imu/data`), suportando os três modos de operação e integrando tudo no `bringup.launch.py`.

#### Os 3 Modos de Operação e Propriedade de Odometria:

| Modo | Argumentos no `bringup.launch.py` | `wheel_odom_interface` (`publish_wheel_tf`) | `ekf_filter_node` | Dono de `/odom` e TF `odom -> base_footprint` |
| :--- | :--- | :--- | :--- | :--- |
| **1. Wheel-only (Baseline)** | `odometry_source:=wheel`, `use_ekf:=false` | **Ativo** (`true`) | **Desligado** | `wheel_odom_interface` |
| **2. Observer EKF** | `odometry_source:=wheel`, `use_ekf:=true` | **Ativo** (`true`) | **Ativo** (`publish_tf:=false`, publica em `/odometry/filtered`) | `wheel_odom_interface` (EKF corre em paralelo para comparação) |
| **3. Active EKF** | `odometry_source:=ekf`, `use_ekf:=true` | **Desligado** (`false`) | **Ativo** (`publish_tf:=true`, remap para `/odom`) | `ekf_filter_node` |

#### Ficheiros a Implementar:
1. **`ros2_ws/src/trsa_lab2/config/ekf.yaml`**:
   * Nó: `ekf_filter_node:` $\rightarrow$ `ros__parameters:`.
   * **Configuração Geral e Referenciais**:
     * `use_sim_time: true`
     * `frequency: 50.0` (Hz, alinhado com a taxa de publicação de `/wheel/odom` e `/imu/data`)
     * `two_d_mode: true` (força estimação plana 2D: $z = 0$, $\text{roll} = 0$, $\text{pitch} = 0$ e respetivas velocidades/acelerações a zero)
     * `publish_tf: false` (valor base; sobreposto dinamicamente pelo `fusion.launch.py`)
     * `map_frame: map`, `odom_frame: odom`, `base_link_frame: base_footprint`, `world_frame: odom`
   * **Entrada 0 — Odometria das Rodas (`odom0: /wheel/odom`)**:
     * Como explicado em `sensor_adapter.py`, a pose integrada em `/wheel/odom` acumula correlações temporais; num EKF cinemático 2D fundimos as **velocidades (twist)** da odometria de rodas ($v_x, v_y, \omega_z$):
     * Matriz booleana `odom0_config` (15 estados: $[x, y, z, \text{roll}, \text{pitch}, \text{yaw}, v_x, v_y, v_z, \omega_x, \omega_y, \omega_z, a_x, a_y, a_z]$):
       * `[false, false, false,  false, false, false,  true, true, false,  false, false, true,  false, false, false]`
       * *(Fundimos $v_x$, a restrição não-holonómica $v_y = 0$, e $\omega_z$; em alternativa, pode testar-se se $\omega_z$ vem só da IMU ou de ambos ponderados pelas respetivas variâncias: nas rodas $\sigma_{\omega}^2 = 4\times 10^{-4}$ e na IMU $\sigma_{gz}^2 = 9\times 10^{-6}$, pelo que o EKF dará naturalmente ~44× mais peso ao giroscópio da IMU do que às rodas!)*.
     * `odom0_differential: false`, `odom0_relative: false`.
   * **Entrada 1 — IMU (`imu0: /imu/data`)**:
     * A IMU condicionada **não tem orientação absoluta válida** (`orientation_covariance[0] = -1.0`). Fundimos apenas a velocidade angular de guinada ($\omega_z$ / `vyaw`):
     * Matriz booleana `imu0_config`:
       * `[false, false, false,  false, false, false,  false, false, false,  false, false, true,  false, false, false]`
     * `imu0_differential: false`, `imu0_remove_gravitational_acceleration: true`.
   * **Nota de Regra**: **Nunca** incluir `/ground_truth/odom` no `ekf.yaml`.

2. **`ros2_ws/src/trsa_lab2/launch/fusion.launch.py`**:
   * Receber argumentos `use_sim_time` (default `'true'`), `publish_tf` (default `'false'`), `output_odom_topic` (default `'/odometry/filtered'`).
   * Iniciar o nó `robot_localization` / `ekf_node` com `name='ekf_filter_node'`, carregando `config/ekf.yaml`, sobrepondo `{'use_sim_time': ..., 'publish_tf': ...}` e aplicando o remapping `[('odometry/filtered', output_odom_topic)]`.

3. **`ros2_ws/src/trsa_lab2/launch/bringup.launch.py`**:
   * Argumentos suportados: `mode` (`mapping` | `localization` | `off`), `map`, `use_ekf` (`true` | `false`), `odometry_source` (`wheel` | `ekf`), `navigation` (`true` | `false`), `gui`, `rviz`, `sensor_profile` (`nominal` | `wheel_drift` | `imu_bias` | `custom`), `world` (`1` | `2`).
   * **Validação de Combinações**:
     * Se `odometry_source == 'ekf'` e `use_ekf == 'false'`, levantar `ValueError` (impossível usar EKF como fonte ativa se o EKF estiver desligado).
   * **Orquestração de Componentes**:
     1. **Simulador (`trsa_warehouse/simulation.launch.py`)**:
        * `publish_wheel_tf`: `'true'` se `odometry_source == 'wheel'`, caso contrário `'false'`.
        * `rviz_config`: usar `navigation.rviz` quando `navigation == 'true'` ou `mode in ('mapping', 'localization')`.
     2. **Fusão (`trsa_lab2/fusion.launch.py`)** (incluído se `use_ekf == 'true'`):
        * Se `odometry_source == 'ekf'`: `publish_tf:='true'`, `output_odom_topic:='/odom'`.
        * Se `odometry_source == 'wheel'` (Observer): `publish_tf:='false'`, `output_odom_topic:='/odometry/filtered'`.
     3. **Mapeamento ou Localização**:
        * Se `mode == 'mapping'`: incluir `mapping.launch.py`.
        * Se `mode == 'localization'`: incluir `localization.launch.py` com `map`.
     4. **Gate de Prontidão (`nav_check --startup`) e Arranque do Nav2 (`navigation.launch.py`)**:
        * Se `navigation == 'true'`, executar o processo `ros2 run trsa_warehouse nav_check --startup` (adicionando `--without-ekf` apenas quando `use_ekf == 'false'`) e usar `RegisterEventHandler(OnProcessExit(...))` para iniciar `navigation.launch.py` **apenas depois** de `/clock`, `/scan`, `/odom`, `/map` e a árvore TF `map -> odom -> base_footprint` estarem prontos (sem usar `sleep` fixo!).

---

### Task 5 — Experiências Controladas (E1 a E4)
**Objetivo**: Realizar 4 experiências reprodutíveis, mantendo constantes o mapa, a rota de 4 waypoints e o procedimento de pose inicial, variando apenas um fator de cada vez e arquivando todas as configurações, resultados JSON e ROS bags.

#### Estrutura de Arquivo para Cada Ensaio (`data/results/<exp_id>_<variante>/`):
Cada subpasta de ensaio conterá obrigatoriamente:
* Cópia exata do `nav2.yaml` usado no ensaio.
* Cópia exata do `ekf.yaml` (quando aplicável).
* Cópia exata do `route.yaml` executado.
* Ficheiro `action_result.json` gerado pelo `route_client`.
* Pasta do `ros2 bag` gravado durante a execução (tópicos essenciais: `/clock`, `/tf`, `/tf_static`, `/scan`, `/odom`, `/wheel/odom`, `/odometry/filtered`, `/ground_truth/odom`, `/cmd_vel`, `/plan`, `/local_plan`).
* Em E3: ficheiros `*_samples.csv`, `*_errors.csv` e `*_summary.json` gerados por `fusion_record`.

#### Plano Detalhado das 4 Experiências:

| ID | Variável Experimental | Ensaios a Realizar (Pares Comparativos) | Métricas e Interpretação Obrigatória |
| :--- | :--- | :--- | :--- |
| **E1** | Planeador Global `NavFn` (`use_astar`) | • **E1a**: `use_astar: false` (Dijkstra)<br>• **E1b**: `use_astar: true` (A*) | Comparar comprimento/forma da trajetória global (`/plan`), suavidade nos cantos, tempo total de execução de cada waypoint e sucesso/falha da rota. |
| **E2** | Raios de Inflação (`local_costmap` e `global_costmap`) | • **E2a**: Inflação nominal/conservadora (ex.: `inflation_radius: 0.45 m`)<br>• **E2b**: Inflação elevada ou demasiado estreita (ex.: `0.75 m` vs `0.25 m`) | Analisar a folga aos obstáculos (*clearance*), exequibilidade em corredores estreitos (bloqueio de planeamento se a inflação fechar o corredor vs risco de colisão se for demasiado baixa) e ativação de comportamentos de recuperação (*recovery behaviors*). |
| **E3** | Modos de Odometria e Fusão EKF | • **E3a**: *Wheel-only* (`odometry_source:=wheel`, `use_ekf:=false`)<br>• **E3b**: *Observer EKF* (`odometry_source:=wheel`, `use_ekf:=true`, `fusion_record --ekf-topic /odometry/filtered`)<br>• **E3c**: *Active EKF* (`odometry_source:=ekf`, `use_ekf:=true`, `fusion_record --ekf-topic /odom`)<br>*(Testar com `sensor_profile:=wheel_drift` além de `nominal` para evidenciar o ganho do giroscópio!)* | Executar `ros2 run trsa_warehouse fusion_record` em paralelo. Comparar RMSE de posição (`position_rmse_m`), RMSE de orientação (`yaw_rmse_rad`), erro final SE(2) e impacto no comportamento de navegação do Nav2. |
| **E4** | Falha Deliberada / Timeout e Cancelamento com Paragem Segura | • **E4a**: Cancelamento explícito a meio de um segmento em movimento (`cancel_and_stop`)<br>• **E4b**: Timeout deliberado (timeout curto ou waypoint inacessível/bloqueado) seguido de cancelamento | Comprovar: (1) transição de estado da ação (`STATUS_CANCELED` / `STATUS_ABORTED`), (2) não envio dos waypoints seguintes da rota, (3) publicação explícita de `Twist` zero em `/cmd_vel`, e (4) paragem física real verificada em `/odom` e `/cmd_vel`. |

---

## Parte 3: Ordem Recomendada de Execução e Entregáveis Finais

### 3.1 Sequência Passo a Passo de Trabalho
Para trabalharmos de forma organizada, segura e incremental (validando cada etapa antes de avançar para a seguinte), propõe-se a seguinte divisão por sessões/etapas:

1. **Etapa 1 (Task 1)**: Validar compilação, correr `validate_model` e `check`, levantar simulação, inspecionar TF/tópicos e testar teleoperação.
2. **Etapa 2 (Task 2)**: Escrever `config/slam.yaml` e `launch/mapping.launch.py`, mapear o armazém por teleoperação e guardar o mapa em `data/maps/`.
3. **Etapa 3 (Task 3 — Parte A: Localização e Nav2)**: Escrever `config/amcl.yaml`, `launch/localization.launch.py`, `config/nav2.yaml` e `launch/navigation.launch.py`. Validar que todos os 8 nós do Nav2 ficam `active` com `ros2 run trsa_warehouse nav_check --without-ekf`. Escolher os 4 waypoints e criar `data/route.yaml`.
4. **Etapa 4 (Task 3 — Parte B: Action Client)**: Implementar `trsa_lab2/route_client.py`, adicionar o script executável `scripts/route_client` ao `CMakeLists.txt` e testar a rota completa dos 4 waypoints e o mecanismo de cancelamento/paragem.
5. **Etapa 5 (Task 4: EKF e Bringup Integrado)**: Escrever `config/ekf.yaml`, `launch/fusion.launch.py` e `launch/bringup.launch.py`. Validar os 3 modos (*Wheel-only*, *Observer EKF*, *Active EKF*) com `ros2 run trsa_warehouse nav_check` e `fusion_record`.
6. **Etapa 6 (Task 5: Execução das Experiências E1–E4)**: Correr os ensaios controlados, gravar os *rosbags*, recolher os JSONs/CSVs e gerar gráficos comparativos.
7. **Etapa 7 (Documentação Final)**: Escrever o `RUNME.md` (com comandos exatos de reprodutibilidade) e estruturar o relatório técnico (3–5 páginas).

---

### 3.2 Checklist face à Grelha de Avaliação (20 Valores)
- [x] **Workspace ROS, interfaces e TF (2 val.)**: Ambiente configurado, árvore TF compreendida e validada por `validate_model` e `check`.
- [x] **Mapeamento e mapa gravado (3 val.)**: `slam.yaml` + `mapping.launch.py` funcionais; mapa limpo e completo em `data/maps/` validado por `validate_map`.
- [x] **Configuração AMCL e Nav2 (4 val.)**: `amcl.yaml`, `nav2.yaml`, `localization.launch.py`, `navigation.launch.py` completos; cadeia `cmd_vel_nav -> cmd_vel_smoothed -> /cmd_vel` via `collision_monitor`; `nav_check` passa com 0 problemas.
- [x] **Fusão EKF e propriedade de odometria (4 val.)**: `ekf.yaml` (2D, twist das rodas + gyro Z da IMU, sem orientação absoluta e sem ground truth), `fusion.launch.py` e `bringup.launch.py` suportando os 3 modos sem conflitos de TF.
- [x] **Quatro experiências controladas E1–E4 (4 val.)**: Diretórios de resultados em `data/results/` e `data/fusion/` com YAMLs arquivados, JSONs de ação, CSVs de erro e ROS bags.
- [x] **Cliente de ação de rota, cancelamento e paragem (2 val.)**: `route_client.py` completo (`make_goal`, `navigate`, `execute_route`, `cancel_and_stop`), interrompendo no primeiro erro e garantindo paragem física em `/cmd_vel`.
- [x] **Reprodutibilidade, Análise e Qualidade (1 val.)**: `RUNME.md` claro, `trsa_warehouse` intacto e relatório técnico conciso com gráficos e análise crítica de falhas.
