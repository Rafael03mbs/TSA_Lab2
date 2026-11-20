# Relatório do Laboratório 2 — SLAM, Fusão Sensorial e Navegação com Nav2

**Unidade Curricular**: Tecnologias para Robótica e Sistemas Autónomos (TRSA 2026/2027) — FCT NOVA  
**Ambiente**: ROS 2 Jazzy + Gazebo Harmonic — Armazém Logístico (`trsa_warehouse` e `trsa_lab2`)

---

## 1. Organização dos Referenciais, Odometria e Geometria do Robô

### 1.1 Árvore de Transformações (TF) e Modos de Odometria
A ligação entre referenciais no sistema está organizada na seguinte cadeia:

$$\texttt{map} \xrightarrow{\text{SLAM ou AMCL}} \texttt{odom} \xrightarrow{\text{Rodas ou EKF}} \texttt{base\_footprint} \xrightarrow{\text{RSP}} \texttt{base\_link} \xrightarrow{\text{RSP}} \{\texttt{laser\_frame},\; \texttt{imu\_link},\; \texttt{wheels},\; \texttt{platform}\}$$

Para que nunca existam dois nós a publicar a mesma transformação ao mesmo tempo (verificado automaticamente com `ros2 run trsa_warehouse nav_check`), separámos as responsabilidades no `bringup.launch.py`:

- **Transformação `map -> odom`**: é publicada pelo `slam_toolbox` durante o mapeamento (`mode:=mapping`) ou pelo `amcl` durante a localização no mapa já gravado (`mode:=localization`). Os dois nunca correm em simultâneo.
- **Transformação `odom -> base_footprint` e tópico `/odom`**: configurável por `odometry_source` e `use_ekf` em três modos:
  1. **Wheel-only** (`odometry_source:=wheel`, `use_ekf:=false`): o nó `wheel_odom_interface` republica `/wheel/odom` em `/odom` e envia a TF `odom -> base_footprint`. O EKF fica desligado.
  2. **Observer EKF** (`odometry_source:=wheel`, `use_ekf:=true`): o nó das rodas continua a controlar `/odom` e a TF local, enquanto o EKF corre em paralelo com `publish_tf:=false` a publicar em `/odometry/filtered` para podermos comparar os dois.
  3. **Active EKF** (`odometry_source:=ekf`, `use_ekf:=true`): desligamos o `wheel_odom_interface` (`publish_wheel_tf:=false`) e o `ekf_filter_node` passa a publicar `/odom` e a TF `odom -> base_footprint` (`publish_tf:=true`).

### 1.2 Dimensões do Robô, Footprint e Collision Monitor
Ao analisar o código de criação do modelo em `trsa_warehouse/model.py`, vimos que o `base_footprint` está no solo sob o eixo das rodas, ligado ao `base_link` com um desvio fixo de $(-0.05,\; 0.0,\; 0.054)\text{ m}$. A base mede $0.532 \times 0.532\text{ m}$, a plataforma superior mede $0.55 \times 0.55\text{ m}$ e o LiDAR 2D (`laser_frame`, 360 feixes a $10\text{ Hz}$, alcance de $0.10$ a $20.0\text{ m}$) está montado à frente em $x = +0.30\text{ m}$ face ao `base_link` ($x = +0.25\text{ m}$ face ao `base_footprint`).

Com base nestas medidas, definimos nos costmaps local e global (`config/nav2.yaml`) um footprint retangular no referencial `base_footprint` com uma pequena folga de segurança:

```yaml
footprint: "[ [0.30, 0.29], [0.30, -0.29], [-0.35, -0.29], [-0.35, 0.29] ]"
```

No `collision_monitor`, adicionámos uma zona de paragem (`PolygonStop`, ação `stop`, `min_points: 4`) ligeiramente maior à frente do robô (`[[0.50, 0.38], [0.50, -0.38], [-0.45, -0.38], [-0.45, 0.38]]` m), ligada diretamente ao tópico `/scan`.

---

## 2. Mapeamento, Localização, Nav2 e Cliente de Rota

### 2.1 Mapeamento Online com SLAM Toolbox e Waypoints
Para criar o mapa (`config/slam.yaml`, `launch/mapping.launch.py`), usámos o `slam_toolbox` em modo `mapping` assíncrono com resolução de $0.05\text{ m/célula}$, alcance máximo de $20.0\text{ m}$, atualização a cada $0.2\text{ m}$ ou $0.2\text{ rad}$ e fecho de ciclos ativo (`do_loop_closing: true`). Depois de conduzir o robô pelos corredores do armazém, gravámos o mapa em `data/maps/warehouse_map.{yaml,pgm}`, com $280 \times 416$ células ($14.0 \times 20.8\text{ m}$, origem em $[-7.070, -10.386, 0]\text{ m}$), composto por $93\,569$ células livres, $4\,223$ ocupadas e $18\,688$ desconhecidas.

A partir deste mapa escolhemos 4 waypoints em espaço livre (`data/route.yaml`):
- **WP1**: $(-3.50,\; -7.50,\; 1.571\text{ rad})$
- **WP2**: $(-3.50,\; 6.50,\; 0.067\text{ rad})$
- **WP3**: $(0.84,\; 6.79,\; -1.215\text{ rad})$
- **WP4**: $(5.78,\; -6.51,\; 2.382\text{ rad})$

![Mapa SLAM e Rota de 4 Waypoints](data/results/plots/map_and_route.png)

### 2.2 Localização AMCL, Nav2 e Cadeia de Velocidade
- **AMCL (`config/amcl.yaml`, `launch/localization.launch.py`)**: o ficheiro de launch exige a passagem de `map:=...` e lança apenas `map_server` e `amcl`. Configurámos o modelo diferencial (`DifferentialMotionModel`, $\alpha_{1..4}=0.2$), sensor `likelihood_field` ($60$ feixes, $[0.1, 20.0]\text{ m}$) e entre $500$ e $2000$ partículas, com pose inicial fixa em $(0, 0, 0)$ para repetir todas as experiências exatamente nas mesmas condições.
- **Stack Nav2 (`config/nav2.yaml`, `launch/navigation.launch.py`)**: todos os 8 servidores (`bt_navigator`, `controller_server`, `smoother_server`, `planner_server`, `behavior_server`, `waypoint_follower`, `velocity_smoother` e `collision_monitor`) ficam no estado `active`. Escolhemos o controlador `RegulatedPurePursuitController` ($v_{\text{des}} = 0.30\text{ m/s}$, $L_{\text{lookahead}} = 0.60\text{ m}$, rotação inicial no lugar com $\omega_{\text{rot}} = 0.60\text{ rad/s}$ e redução de velocidade em curva) dentro dos limites de $0.4\text{ m/s}$ e $0.8\text{ rad/s}$.
- **Cadeia de comando**: como a bridge do Gazebo espera mensagens `Twist` não estampilhadas, colocámos `enable_stamped_cmd_vel: false` em todos os nós e garantimos que o `collision_monitor` é o último a publicar em `/cmd_vel`:
  $$\texttt{controller / behavior} \xrightarrow{\texttt{cmd\_vel\_nav}} \texttt{velocity\_smoother} \xrightarrow{\texttt{cmd\_vel\_smoothed}} \texttt{collision\_monitor} \xrightarrow{\texttt{/cmd\_vel}} \texttt{Gazebo}$$
- **Cliente de rota (`trsa_lab2/route_client.py`)**: implementámos na classe `StudentRoute` os métodos `make_goal` (converte yaw para quaternião no referencial `map`), `navigate` (envia o pedido para `/navigate_to_pose`, distingue aceitação do resultado final `STATUS_SUCCEEDED == 4` e controla timeouts), `execute_route` (envia os waypoints um a um e pára logo na primeira falha) e `cancel_and_stop` (cancela a ação ativa no Nav2, envia vários `Twist` a zero em `/cmd_vel` e verifica em `/odom` 5 amostras seguidas abaixo de $0.01\text{ m/s}$ e $0.01\text{ rad/s}$).

---

## 3. Fusão Sensorial com EKF 2D

O nó `ekf_filter_node` (`config/ekf.yaml`, `launch/fusion.launch.py`) corre a $50\text{ Hz}$ com `two_d_mode: true` e `world_frame: odom`. Escolhemos os estados a fundir na máscara booleana tendo em conta as limitações dos sensores:

- **Odometria das rodas (`odom0: /wheel/odom`)**: não fundimos a posição integrada $(x, y, \psi)$ porque o cálculo por *dead-reckoning* acumula erro ao longo do tempo, nem a velocidade angular das rodas ($\sigma_{\omega}^2 = 4\times 10^{-4}\text{ rad}^2/\text{s}^2$), pois em cenários de derrapagem ou desvio (`wheel_drift`) ela tem viés sistemático. Fundimos apenas as velocidades lineares na base: $v_x$ ($\sigma_{v_x}^2 = 4\times 10^{-4}\text{ m}^2/\text{s}^2$) e a restrição lateral $v_y = 0$ ($\sigma_{v_y}^2 = 10^{-4}\text{ m}^2/\text{s}^2$).
- **IMU (`imu0: /imu/data`)**: a orientação absoluta da IMU vem desativada (`orientation_covariance[0] = -1.0`). Por isso fundimos apenas a velocidade angular $\dot{\psi}$ (`vyaw`) medida pelo giroscópio ($\sigma_{\dot{\psi}}^2 = 9\times 10^{-6}\text{ rad}^2/\text{s}^2$).

| Entrada | Tópico | Posição ($x,y,z$) | Ângulos ($\phi,\theta,\psi$) | Vel. Linear ($v_x,v_y,v_z$) | Vel. Angular ($\dot{\phi},\dot{\theta},\dot{\psi}$) | Acel. |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| `odom0` | `/wheel/odom` | `F, F, F` | `F, F, F` | **`T, T`**, `F` | `F, F, F` | `F, F, F` |
| `imu0` | `/imu/data` | `F, F, F` | `F, F, F` | `F, F, F` | `F, F`, **`T`** | `F, F, F` |

O tópico `/ground_truth/odom` nunca entra no EKF, servindo apenas para avaliação com o `fusion_record`. Além disso, no `bringup.launch.py`, o lançamento do Nav2 só arranca depois de o comando `nav_check --startup` terminar com sucesso (`OnProcessExit`), evitando usar pausas fixas (`sleep`).

---

## 4. Resultados das Experiências Controladas (E1 a E4)

Todos os ensaios começaram na pose inicial $(0, 0, 0)$ sobre o mesmo mapa e rota, guardando o `nav2.yaml`, `ekf.yaml`, `route.yaml`, `action_result.json`, `nav_check.json` e o respetivo rosbag em `data/results/<ensaio>/`.

![Comparação de Tempos nas Experiências E1, E2 e E3](data/results/plots/e1_e2_e3_durations.png)

### 4.1 E1 — Planeador Global `NavfnPlanner`: Dijkstra vs A*

| Ensaio | `use_astar` | WP1 (s) | WP2 (s) | WP3 (s) | WP4 (s) | Total (s) | Resultado |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`E1a_dijkstra`** | `false` | 50.7 | 48.2 | 17.1 | 58.9 | **174.9** | `4/4 SUCCEEDED` |
| **`E1b_astar`** | `true` | **43.8** | 48.6 | 17.2 | 60.1 | **169.7** | `4/4 SUCCEEDED` |

Ambas as configurações completaram os 4 waypoints. No primeiro troço (sair da zona central até ao WP1 a sudoeste contornando as paletes), o **A\*** (`use_astar: true`) guiou a procura diretamente na direção do objetivo e fez uma curva mais curta, poupando $6.9\text{ s}$ ($43.8\text{ s}$ contra $50.7\text{ s}$). Nos corredores estreitos e direitos (WP2 e WP3), tanto Dijkstra como A\* seguem praticamente a mesma linha central, dando tempos quase iguais.

### 4.2 E2 — Efeito do Raio de Inflação (`0.35 m` vs `0.55 m` vs `0.75 m`)

| Ensaio | Raio Inflação | WP1 (s) | WP2 (s) | WP3 (s) | WP4 (s) | Total (s) | Resultado |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`E2a_inflation_035`** | **0.35 m** | 58.2 | 51.0 | 17.1 | 122.6 (abort.) | 248.9 | **3/4 (WP4 ABORTED)** |
| **`E1a_dijkstra` (ref.)** | **0.55 m** | 50.7 | 48.2 | 17.1 | 58.9 | 174.9 | `4/4 SUCCEEDED` |
| **`E2b_inflation_075`** | **0.75 m** | **38.0** | **47.9** | 17.5 | **59.4** | **162.8** | `4/4 SUCCEEDED` |

- **Raio reduzido (`0.35 m`, E2a)**: como o robô tem cerca de $0.29\text{ m}$ de meia-largura, $0.35\text{ m}$ deixa apenas $\sim 6\text{ cm}$ de margem de decaimento de custo à volta das paredes. O planeador passa a gerar trajetórias mesmo coladas às esquinas. No troço WP3 $\to$ WP4, ao contornar as prateleiras da direita, o robô aproximou-se demasiado da quina, entrou em vários ciclos de recuperação (`backup`, `spin`, limpeza de costmaps) e acabou por abortar aos $122.6\text{ s}$ (`STATUS_ABORTED`, `error_code: 105`). O `route_client` parou o ensaio de imediato.
- **Raio alargado (`0.75 m`, E2b)**: como os corredores principais têm mais de $2.2\text{ m}$ de largura ($> 2 \times 0.75\text{ m}$), nenhuma passagem ficou bloqueada. Pelo contrário, o custo de inflação empurrou o caminho para o meio dos corredores, dando mais folga lateral e permitindo manter $0.30\text{ m/s}$ sem abrandamentos nem recuperações, atingindo o melhor tempo total ($162.8\text{ s}$).

### 4.3 E3 — Rodas vs EKF (Observer e Active) com Deriva (`wheel_drift`)

Para testar a robustez do EKF, repetimos a rota nos três modos com o perfil `wheel_drift` ($+3\%$ de erro na velocidade linear das rodas, viés angular de $+0.03\text{ rad/s}$ em movimento e ruído extra). Em paralelo, o `fusion_record` gravou $155\text{ s}$ de dados ($\approx 7750$ amostras a $50\text{ Hz}$) comparando as estimativas com o `/ground_truth/odom`. Como a gravação terminou aos $155\text{ s}$ e a rota demorou cerca de $181$–$186\text{ s}$, o gráfico da trajetória termina já durante o troço WP3 $\to$ WP4.

| Ensaio | Modo de Odometria | WP1 / WP2 / WP3 / WP4 (s) | Total (s) | Resultado |
| :--- | :--- | :---: | :---: | :---: |
| **`E3a_wheel_only`** | Apenas rodas (`/odom` = rodas) | 42.4 / 49.9 / 17.2 / 148.2 (timeout) | 257.7 | **3/4 (TIMEOUT)** |
| **`E3b_observer_ekf`** | `/odom` = rodas; EKF observador | 45.4 / 50.0 / 17.3 / 68.4 | 181.1 | `4/4 SUCCEEDED` |
| **`E3c_active_ekf`** | `/odom` + TF = EKF ativo | 50.3 / 48.6 / 17.1 / 70.3 | 186.3 | `4/4 SUCCEEDED` |

| Ensaio | Estimador Avaliado | RMSE Posição | RMSE Yaw | Erro Final Pos. | Erro Final Yaw |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **`E3b`** | Rodas (`/wheel/odom`) | 17.033 m | 2.028 rad ($116.2^\circ$) | 30.852 m | $-1.617$ rad ($-92.6^\circ$) |
| **`E3b`** | EKF Obs. (`/odometry/filtered`) | **0.161 m** | **0.00284 rad** ($0.16^\circ$) | **0.174 m** | $+0.00289$ rad |
| **`E3c`** | Rodas (`/wheel/odom`) | 17.422 m | 2.014 rad ($115.4^\circ$) | 29.279 m | $-1.725$ rad ($-98.8^\circ$) |
| **`E3c`** | EKF Ativo (`/odom`) | **0.158 m** | **0.00291 rad** ($0.17^\circ$) | **0.095 m** | $-0.00414$ rad |

![Trajetória Local em E3c: Ground Truth vs Rodas vs EKF Ativo](data/results/plots/e3_trajectories.png)

![Evolução Temporal do Erro de Posição e Orientação em E3](data/results/plots/e3_error_time_series.png)

Com apenas a odometria das rodas, o viés angular de $+0.03\text{ rad/s}$ faz o ângulo estimado rodar continuamente (RMSE de $\approx 2.02\text{ rad} \approx 116^\circ$), curvando por completo o trajeto integrado até acumular cerca de $30\text{ m}$ de erro. Como o `local_costmap` e o controlador usam o referencial `odom`, essa distorção entre atualizações do AMCL torna o controlo local instável: em `E3a` levou ao timeout no troço mais longo (WP4), enquanto em `E3b` o AMCL probabilístico ainda conseguiu ir corrigindo a tempo.

Quando fundimos a velocidade linear das rodas com o giroscópio da IMU no EKF, o erro de yaw cai mais de $700\times$ (para $\approx 0.0029\text{ rad} \approx 0.17^\circ$) e o erro de posição cai mais de $100\times$ (para $\approx 0.16\text{ m}$). O pequeno erro que sobra deve-se apenas ao erro de $+3\%$ na escala linear das rodas. Em **Active EKF (`E3c`)**, o erro final após $155\text{ s}$ foi de apenas $0.095\text{ m}$, dando uma odometria limpa e estável ao Nav2 e ao AMCL.

### 4.4 E4 — Cancelamento em Movimento e Timeout com Paragem Segura

| Ensaio | Condição | Estado / Resp. | Vel. Antes ($v_x,\omega_z$) | Vel. Após | Paragem | Rota |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **`E4a_cancel_in_motion`** | `--cancel-after 12.0` | `CANCELED (5)` / `ERROR_NONE` | $(0.300,\; +0.022)$ | $(0.0,\; 0.0)$ | `true` ($0.48\text{ s}$) | Parou (0/4) |
| **`E4b_timeout_and_stop`** | `--timeout 8.0` | `CANCELED (5)` / `ERROR_NONE` | $(0.300,\; -0.045)$ | $(0.0,\; 0.0)$ | `true` ($0.46\text{ s}$) | Parou (0/4) |

Em ambos os testes, o robô estava a mover-se a $0.30\text{ m/s}$ rumo ao WP1 quando o pedido foi interrompido. O método `cancel_and_stop()` cancelou primeiro a ação no `bt_navigator` (recebendo `ERROR_NONE` e estado final `CANCELED`), enviou comandos de velocidade nulos para `/cmd_vel` e confirmou em `/odom` que o robô imobilizou em menos de $0.5\text{ s}$ ($0.48\text{ s}$ em E4a e $0.46\text{ s}$ em E4b). Nenhum dos waypoints seguintes (WP2 a WP4) foi enviado.

---

## 5. Problemas Encontrados e Como os Resolvemos

1. **Paredes invisíveis ao LiDAR na estante esquerda (`ShelfF_01`)**: inicialmente colocámos os dois primeiros waypoints em $x \approx -5.3\text{ m}$, entre os pilares da estante esquerda ($x \in [-6.89, -4.79]\text{ m}$), porque essa zona aparecia totalmente livre no mapa SLAM. Ao testar, o robô ficava preso em $y = -5.73\text{ m}$ e as rodas patinavam, arrastando a odometria e desalinhando o scan no RViz. Ao abrir os ficheiros COLLADA da estante, descobrimos que a malha visual vista pelo LiDAR tem apenas os pilares externos, mas a malha de colisão física tem 5 paredes transversais sólidas até $1.64\text{ m}$ de altura. Movemos o WP1 e o WP2 para o corredor principal ao lado ($x = -3.50\text{ m}$), o que resolveu logo o problema.
2. **Detalhes de configuração no ROS 2 Jazzy**: no `collision_monitor`, a lista de pontos do `PolygonStop` teve de ser escrita como uma string (`"[[0.50, 0.38], ...]"`) e não como lista YAML normal. Além disso, como o launch do `nav2_bringup` no Jazzy tenta ativar o `docking_server` automaticamente, incluímos uma configuração mínima para esse nó no `nav2.yaml` para o ciclo de vida arrancar sem erros.
