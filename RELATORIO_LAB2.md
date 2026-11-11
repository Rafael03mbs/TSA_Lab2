# Relatório Técnico — Laboratório 2: Mapeamento, Localização, Fusão Sensorial EKF e Navegação Autónoma (Nav2)

**Unidade Curricular**: Tecnologias para Robótica e Sistemas Autónomos (TRSA 2026/2027)  
**Ambiente**: ROS 2 Jazzy + Gazebo Sim (Harmonic) — Armazém Logístico (`trsa_warehouse` / `trsa_lab2`)

---

## 1. Arquitetura de Referenciais (TF), Interfaces e Geometria do Robô

### 1.1 Árvore de Transformações (REP-105) e Propriedade de Odometria
A arquitetura de referenciais segue estritamente a norma **REP-105**:
$$\texttt{map} \longrightarrow \texttt{odom} \longrightarrow \texttt{base\_footprint} \longrightarrow \texttt{base\_link} \longrightarrow \{\texttt{laser\_frame},\; \texttt{imu\_link},\; \texttt{wheel\_links},\; \texttt{platform\_link}\}$$

- **Transformação Global ($\texttt{map} \to \texttt{odom}$)**: publicada exclusivamente por **um** único nó de alinhamento global de cada vez — pelo `slam_toolbox` durante a criação do mapa (Task 2) ou pelo `amcl` durante a localização sobre mapa estático (Tasks 3–5).
- **Transformação Local ($\texttt{odom} \to \texttt{base\_footprint}$) e Tópico `/odom`**: publicada exclusivamente por **um** único estimador local de cada vez:
  - Nos modos **Wheel-only** (`odometry_source:=wheel, use_ekf:=false`) e **Observer EKF** (`odometry_source:=wheel, use_ekf:=true`), o nó `wheel_odom_interface` republica `/wheel/odom` em `/odom` e emite a TF $\texttt{odom} \to \texttt{base\_footprint}$. No modo *Observer EKF*, o `ekf_filter_node` corre em paralelo com `publish_tf: false` e publica a estimativa fundida em `/odometry/filtered`.
  - No modo **Active EKF** (`odometry_source:=ekf, use_ekf:=true`), o `wheel_odom_interface` é desativado (`publish_wheel_tf:=false`) e o `ekf_filter_node` assume a propriedade exclusiva de `/odom` e da TF $\texttt{odom} \to \texttt{base\_footprint}$ (`publish_tf: true`).
- **Cadeia Estática e Articulada ($\texttt{base\_footprint} \to \texttt{base\_link} \to \dots$)**: publicada pelo `robot_state_publisher` a partir do URDF expandido e do `/joint_states`.

### 1.2 escolha do Footprint do Robô
Da análise cinemática e geométrica do modelo URDF (`logistic_holonomic_robot.urdf.xacro` adaptado como diferencial em `model.py`):
- O `base_link` tem caixa de colisão $0.532 \times 0.532 \times 0.188\text{ m}$ e o `platform_link` superior mede $0.55 \times 0.55 \times 0.04\text{ m}$ (estendendo-se em $\pm 0.275\text{ m}$ em $x$ e $y$).
- O sensor LiDAR 2D (`laser_frame`) está montado na frente em $x = +0.275\text{ m}$ com caixa envolvente até $+0.30\text{ m}$.

Assim, definiu-se nos *costmaps* local e global o polígono explícito com margem de segurança:
```yaml
footprint: "[ [0.30, 0.29], [0.30, -0.29], [-0.35, -0.29], [-0.35, 0.29] ]"
```
No `collision_monitor`, configurou-se um polígono de paragem (`PolygonStop`, `action_type: "stop"`) ligeiramente mais amplo à frente do robô (`[[0.50, 0.38], [0.50, -0.38], [-0.45, -0.38], [-0.45, 0.38]]`) alimentado diretamente por `/scan`.

---

## 2. Mapeamento Online (SLAM), Localização AMCL e Configuração Nav2

### 2.1 Mapeamento com `slam_toolbox` e Mapa Gravado
Configurou-se o `slam_toolbox` em modo `mapping` assíncrono (`config/slam.yaml`, resolução $0.05\text{ m/célula}$, `max_laser_range: 20.0`, `minimum_travel_distance: 0.2`, `minimum_travel_heading: 0.2`, *loop closure* ativo). O mapa resultante (`data/maps/warehouse_map.{yaml,pgm}`) tem dimensão **$280 \times 416\text{ células}$** ($14.0 \times 20.8\text{ m}$, origem em $[-7.070, -10.386, 0]$), com $93\,569$ células livres, $4\,223$ células ocupadas e $18\,688$ desconhecidas.

![Mapa SLAM e Rota de 4 Waypoints](data/results/plots/map_and_route.png)

### 2.2 Localização AMCL e Servidores Nav2
- **AMCL (`config/amcl.yaml`)**: configurado com modelo de movimento diferencial (`nav2_amcl::DifferentialMotionModel`), modelo de feixe `likelihood_field` (`max_beams: 60`, $[0.1, 20.0]\text{ m}$), $[500, 2000]$ partículas e inicialização determinística na pose de *spawn* (`set_initial_pose: true`, `initial_pose: {x: 0.0, y: 0.0, z: 0.0, yaw: 0.0}`) para garantir reprodutibilidade rigorosa entre ensaios.
- **Controlador Local (`controller_server`)**: selecionou-se o `RegulatedPurePursuitController` (`desired_linear_vel: 0.3 m/s`, `lookahead_dist: 0.6 m`, `use_rotate_to_heading: true`, `rotate_to_heading_angular_vel: 0.6 rad/s`, `use_regulated_linear_velocity_scaling: true`), adequado a corredores industriais retilíneos e curvas de $90^\circ$, respeitando os limites físicos ($v_{\max} = 0.4\text{ m/s}$, $\omega_{\max} = 0.8\text{ rad/s}$).
- **Cadeia de Velocidades**:
  $$\texttt{controller\_server / behavior\_server} \xrightarrow{\texttt{cmd\_vel\_nav}} \texttt{velocity\_smoother} \xrightarrow{\texttt{cmd\_vel\_smoothed}} \texttt{collision\_monitor} \xrightarrow{\texttt{/cmd\_vel}} \texttt{Gazebo Bridge}$$
  Em todos os servidores foi definido `enable_stamped_cmd_vel: false` (compatibilidade `geometry_msgs/msg/Twist` com a *bridge* do Gazebo).

---

## 3. Fusão Sensorial EKF 2D (`robot_localization`) e Máscara de Estados

O filtro EKF (`config/ekf.yaml`, frequência $50\text{ Hz}$, `two_d_mode: true`, `world_frame: odom`) funde duas fontes locais (sem nunca usar `/ground_truth/odom`):

1. **Odometria das Rodas (`odom0: /wheel/odom`)**:
   Como `sensor_adapter.py` integra a pose $(x, y, \theta)$ em `/wheel/odom` a partir das velocidades das rodas, as poses integradas têm erros fortemente correlacionados no tempo. Por isso, **não** se funde a pose $(x, y, \theta)$ de `/wheel/odom`, mas sim as **velocidades lineares no referencial da base** ($v_x$ com $\sigma_{v_x}^2 = 4\times 10^{-4}\text{ (m/s)}^2$ e a restrição não-holonómica diferencial $v_y = 0$ com $\sigma_{v_y}^2 = 10^{-4}\text{ (m/s)}^2$):
   ```yaml
   odom0_config: [false, false, false,   # x, y, z
                  false, false, false,   # roll, pitch, yaw
                  true,  true,  false,   # vx, vy, vz
                  false, false, false,   # vroll, vpitch, vyaw
                  false, false, false]   # ax, ay, az
   ```
2. **Unidade de Medição Inercial (`imu0: /imu/data`)**:
   A IMU condicionada tem orientação absoluta desativada (`orientation_covariance[0] = -1.0`). Funde-se exclusivamente a velocidade angular de guinada do giroscópio ($\omega_z / \dot{\psi}$, com $\sigma_{\omega_z}^2 = 9\times 10^{-6}\text{ (rad/s)}^2$):
   ```yaml
   imu0_config: [false, false, false,   # x, y, z
                 false, false, false,   # roll, pitch, yaw
                 false, false, false,   # vx, vy, vz
                 false, false, true,    # vroll, vpitch, vyaw
                 false, false, false]   # ax, ay, az
   ```
Esta separação ($v_x, v_y$ das rodas + $\omega_z$ do giroscópio da IMU) torna a estimativa de orientação do EKF imune ao escorregamento diferencial e ao viés angular das rodas (`wheel_yaw_bias`).

---

## 4. Resultados e Análise das Quatro Experiências Controladas (Task 5)

Em todos os ensaios utilizou-se o mesmo mapa (`warehouse_map.yaml`), a mesma pose inicial $(0, 0, 0)$ e a mesma rota de 4 waypoints (`WP1: (-3.50, -7.50)`, `WP2: (-3.50, 6.50)`, `WP3: (0.84, 6.79)`, `WP4: (5.78, -6.51)`).

![Comparação de Tempos nas Experiências E1, E2 e E3](data/results/plots/e1_e2_e3_durations.png)

### 4.1 Experiência E1 — Planeador Global `NavFn`: Dijkstra (`use_astar: false`) vs A* (`use_astar: true`)

| Ensaio | `use_astar` | `inflation_radius` | WP1 (s) | WP2 (s) | WP3 (s) | WP4 (s) | Tempo Total (s sim) | Sucesso |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`E1a_dijkstra`** | `false` | `0.55 m` | 50.7 | 48.2 | 17.1 | 58.9 | **174.9 s** | `4/4 SUCCEEDED` |
| **`E1b_astar`** | `true` | `0.55 m` | 43.8 | 48.6 | 17.2 | 60.1 | **169.7 s** | `4/4 SUCCEEDED` |

- **Interpretação**: Ambos os algoritmos completaram a rota de 4 waypoints sem falhas. No primeiro segmento (`(0,0) -> (-3.50, -7.50)`, que exige contornar os obstáculos centrais), a heurística direcional do **A\*** gerou uma trajetória mais direta à saída da zona central, reduzindo o tempo do WP1 de $50.7\text{ s}$ para $43.8\text{ s}$ ($-6.9\text{ s}$). Nos corredores retilíneos (WP2 e WP3), os caminhos gerados por Dijkstra e A* no potencial do `NavFn` são praticamente idênticos ($48.2\text{ s}$ vs $48.6\text{ s}$ e $17.1\text{ s}$ vs $17.2\text{ s}$).

### 4.2 Experiência E2 — Raios de Inflação dos Costmaps (`0.35 m` vs `0.55 m` vs `0.75 m`)

| Ensaio | `inflation_radius` | WP1 (s) | WP2 (s) | WP3 (s) | WP4 (s) | Tempo Total (s sim) | Resultado Final |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`E2a_inflation_035`** | **`0.35 m`** | 58.2 | 51.0 | 17.1 | 122.6 (*aborted*) | 248.9 s | **`3/4` (`WP4 ABORTED`)** |
| **`E1a_dijkstra` (ref.)** | **`0.55 m`** | 50.7 | 48.2 | 17.1 | 58.9 | **174.9 s** | **`4/4 SUCCEEDED`** |
| **`E2b_inflation_075`** | **`0.75 m`** | 38.0 | 47.9 | 17.5 | 59.4 | **162.8 s** | **`4/4 SUCCEEDED`** |

- **Interpretação**:
  - Com **`inflation_radius: 0.35 m` (E2a)** — valor apenas ligeiramente superior ao raio inscrito do robô ($\approx 0.29\text{ m}$) — o decaimento de custo em torno das paredes e estantes é demasiado curto. O planeador global traça caminhos muito rentes às esquinas dos obstáculos (*low clearance*). Durante o trajeto para o WP4, ao contornar as estantes da direita, o robô aproximou-se excessivamente dos obstáculos, ativando a deteção de colisão e múltiplos ciclos de recuperação (`backup`, `spin` e limpeza de *costmaps*) na árvore de comportamento até o `bt_navigator` abortar o *goal* (`STATUS_ABORTED` aos $122.6\text{ s}$). O cliente `route_client` interrompeu imediatamente a execução, cumprindo a regra de segurança.
  - Com **`inflation_radius: 0.75 m` (E2b)**, o potencial de inflação empurra a trajetória global para a linha média dos corredores (que têm largura $>2.2\text{ m}$, logo continuam transitáveis sem bloquear o planeamento). Ao manter maior folga lateral (*clearance*), o `RegulatedPurePursuitController` nunca teve de desacelerar por proximidade de obstáculos nem acionar recuperações, reduzindo o tempo total para **$162.8\text{ s}$** (`4/4 SUCCEEDED`).

### 4.3 Experiência E3 — Odometria das Rodas vs Fusão EKF (Observer e Active) sob `wheel_drift`

Para evidenciar o efeito da fusão sensorial, executaram-se os três modos sob o perfil degradado `sensor_profile:=wheel_drift` ($+3\%$ de erro de escala linear nas rodas, $+0.03\text{ rad/s}$ de viés sistemático de guinada em movimento e ruído branco adicional):

| Ensaio | Modo de Odometria | WP1 (s) | WP2 (s) | WP3 (s) | WP4 (s) | Resultado da Navegação |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **`E3a_wheel_only`** | *Wheel-only* (`/odom` = rodas) | 42.4 | 49.9 | 17.2 | 148.2 (*timeout*) | **`3/4` (`WP4 TIMEOUT`)** |
| **`E3b_observer_ekf`** | *Observer EKF* (`/odom` = rodas, EKF em `/odometry/filtered`) | 45.4 | 50.0 | 17.3 | 68.4 | **`4/4 SUCCEEDED` (181.1 s)** |
| **`E3c_active_ekf`** | *Active EKF* (`/odom` + TF = EKF) | 50.3 | 48.6 | 17.1 | 70.3 | **`4/4 SUCCEEDED` (186.3 s)** |

As métricas quantitativas de deriva local SE(2) medidas pelo `fusion_record` durante $155\text{ s}$ de simulação ($\approx 7\,750$ amostras alinhadas temporalmente com `/ground_truth/odom`) apresentam-se na tabela seguinte:

| Ensaio / Estimador | Amostras | RMSE Posição (m) | RMSE Yaw (rad / graus) | Erro Final Posição (m) | Erro Final Yaw (rad / graus) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **`E3b` — Rodas (`/wheel/odom`)** | 7751 | **17.033 m** | **2.0276 rad** ($116.2^\circ$) | **30.852 m** | $-1.6170\text{ rad}$ ($-92.6^\circ$) |
| **`E3b` — EKF Observador (`/odometry/filtered`)** | 7751 | **0.161 m** | **0.00284 rad** ($0.16^\circ$) | **0.174 m** | $+0.00289\text{ rad}$ ($+0.17^\circ$) |
| **`E3c` — Rodas (`/wheel/odom`)** | 7735 | **17.422 m** | **2.0142 rad** ($115.4^\circ$) | **29.279 m** | $-1.7246\text{ rad}$ ($-98.8^\circ$) |
| **`E3c` — EKF Ativo (`/odom`)** | 7735 | **0.158 m** | **0.00291 rad** ($0.17^\circ$) | **0.095 m** | $-0.00414\text{ rad}$ ($-0.24^\circ$) |

![Trajetória Integrada Local SE(2): Ground Truth vs Rodas vs EKF Ativo](data/results/plots/e3_trajectories.png)

![Evolução Temporal do Erro de Posição e Yaw em E3](data/results/plots/e3_error_time_series.png)

- **Interpretação**:
  - Na odometria pura das rodas, o viés angular de $+0.03\text{ rad/s}$ acumula continuamente erro de orientação ($\text{RMSE} \approx 2.02\text{ rad} \approx 116^\circ$), fazendo a trajetória integrada em $\texttt{odom}$ rodar sobre si própria e divergir até **$\sim 30\text{ m}$** da posição real. Entre atualizações discretas do AMCL, o *costmap* local (que opera no referencial `odom`) e o controlador sofrem distorção severa, levando ao *timeout* no WP4 em `E3a_wheel_only`.
  - Ao fundir $v_x, v_y$ das rodas com $\omega_z$ do giroscópio da IMU no EKF, o **RMSE de orientação cai mais de $700\times$** (de $2.02\text{ rad}$ para **$0.0029\text{ rad} \approx 0.17^\circ$**) e o **RMSE de posição cai mais de $105\times$** (de $17.42\text{ m}$ para **$0.158\text{ m}$**, erro residual devido apenas ao fator de escala linear de $+3\%$ das rodas ao longo do percurso). No modo **Active EKF (`E3c`)**, o erro de posição final após $155\text{ s}$ foi de apenas **$0.095\text{ m}$**, proporcionando um referencial `odom` consistente para o `local_costmap` e para o AMCL.

### 4.4 Experiência E4 — Cancelamento Deliberado e Timeout com Paragem Física Verificada

| Ensaio | Condição Testada | Código / Estado da Ação | `cancel_response` | Velocidade `/odom` Antes $(v_x, \omega_z)$ | Velocidade `/odom` Após | `/cmd_vel` Após | `stop_verified` | Waypoints Seguintes Enviados? |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`E4a_cancel_in_motion`** | `--cancel-after 12.0` (em movimento para WP1) | `5` (`CANCELED`) | `ERROR_NONE` (`0`) | $(0.300\text{ m/s},\; +0.022\text{ rad/s})$ | $(0.0,\; 0.0)$ | $(0.0,\; 0.0)$ | **`true`** | **Não** (`1` registo apenas) |
| **`E4b_timeout_and_stop`** | `--timeout 8.0` (timeout deliberado no WP1) | `5` (`CANCELED`) | `ERROR_NONE` (`0`) | $(0.300\text{ m/s},\; -0.045\text{ rad/s})$ | $(0.0,\; 0.0)$ | $(0.0,\; 0.0)$ | **`true`** | **Não** (`1` registo apenas) |

- **Interpretação**: Em ambos os cenários, o método `cancel_and_stop()` do `StudentRoute` enviou o pedido assíncrono `cancel_goal_async()` ao `bt_navigator`, confirmou a resposta `ERROR_NONE` e o estado terminal `STATUS_CANCELED` (`5`), publicou explicitamente comandos `Twist` nulos em `/cmd_vel` e aguardou 5 amostras consecutivas de `/odom` com $|v| < 0.01\text{ m/s}$ e $|\omega| < 0.01\text{ rad/s}$ (`stop_verified: true` em $\approx 0.47\text{ s}$ de simulação). Nenhum dos waypoints 2, 3 ou 4 foi enviado após a interrupção.

---

## 5. Análise Crítica de Problemas Encontrados e Soluções Adotadas

1. **Colisões Invisíveis ao LiDAR 2D sob a Estante Esquerda (`aws_robomaker_warehouse_ShelfF_01`)**:
   - *Diagnóstico*: Quando os waypoints da esquerda foram inicialmente colocados em $x \approx -5.3\text{ m}$ (entre as duas filas de pilares da estante `ShelfF_01`, situada em $x \in [-6.89, -4.79]$), o robô ficava fisicamente bloqueado em $y = -5.73\text{ m}$ ao tentar subir de sul para norte, enquanto a odometria das rodas continuava a integrar movimento e "arrastava" a pose estimada e os pontos do LiDAR no RViz. A inspeção da malha `aws_robomaker_warehouse_ShelfF_01_collision.dae` revelou que, ao contrário da malha visual (que só tem pilares verticais abaixo de $z = 1.64\text{ m}$ e é a malha vista pelo `gpu_lidar`), a malha de colisão física contém **5 paredes transversais sólidas** em $x \in [-6.89, -4.79],\; z \in [0, 1.64]\text{ m}$ nas ordenadas $y \in \{-9.95, -5.48, -1.11, +3.38, +7.95\}\text{ m}$.
   - *Solução*: Reposicionaram-se os waypoints da esquerda para o corredor principal aberto imediatamente a este da estante ($x = -3.50\text{ m}$), eliminando qualquer colisão invisível e mantendo o erro AMCL vs Ground Truth abaixo de $0.17\text{ m}$ em todo o percurso.
2. **Parâmetros Específicos do `navigation_launch.py` no ROS 2 Jazzy**:
   - O `collision_monitor` no ROS 2 Jazzy exige que `PolygonStop.points` seja passado como *string* (`"[[0.50, 0.38], ...]"`) em vez de vetor numérico. Além disso, o `navigation_launch.py` do `nav2_bringup` gere também o `docking_server` no `lifecycle_manager_navigation`, pelo que foi incluída uma configuração mínima válida (`SimpleChargingDock`) em `config/nav2.yaml` para permitir a transição completa de todos os nós geridos para o estado `active`.
