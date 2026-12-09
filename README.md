# Seminário ROS 2: Pick-and-Place com Cinemática Inversa

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)
![Python 3](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)
![RViz2](https://img.shields.io/badge/Visualiza%C3%A7%C3%A3o-RViz2-orange)
![IK Solver](https://img.shields.io/badge/IK%20Solver-Python%20Puro-2ea44f)

Simulação em ROS 2 e RViz2 (somente visualização, sem robô físico) de um braço articulado de 5 graus de liberdade com garra paralela. O manipulador pega um cilindro na Mesa 1 e posiciona na Mesa 2 usando Cinemática Inversa (Damped Least Squares) em Python puro, sem MoveIt 2, Gazebo ou pacotes extras do `pip`.

[Como rodar](#como-rodar) · [Arquitetura ROS 2](#arquitetura-no-ros-2) · [Cinemática Inversa](#modelagem-e-cinemática-inversa) · [Estrutura](#estrutura-do-projeto) · [Créditos e IA](#créditos-fontes-e-uso-de-ia-generativa)

<p align="center">
  <img src="docs/figuras/demo_pick_place.gif" alt="Ciclo completo de Pick-and-Place em ROS 2 com Cinemática Inversa" width="88%"/>
</p>

<details>
<summary>Ver painel estático das 4 etapas principais (para os slides)</summary>
<p align="center">
  <img src="docs/figuras/simulacao_pick_place.png" alt="4 etapas do Pick-and-Place em 3D" width="100%"/>
</p>
</details>

> [!IMPORTANT]
> **Fontes e uso de IA generativa:** a cena (duas mesas e cilindro) e as etapas de pick-and-place vêm do [MoveIt Pick and Place Tutorial (ROS Kinetic)](https://docs.ros.org/en/kinetic/api/moveit_tutorials/html/doc/pick_place/pick_place_tutorial.html), adaptadas para ROS 2. A matemática segue Buss (2004) e Siciliano et al. (2009). O código ROS 2, o URDF, os scripts, as figuras/GIF e os textos foram feitos com apoio de IA generativa (Claude / Anthropic e Gemini / Google Antigravity) e testados no ROS 2 Humble. Detalhes em [Créditos](#créditos-fontes-e-uso-de-ia-generativa) e [CREDITOS.md](CREDITOS.md).

## Como rodar

Em um PC Windows zerado, instale apenas: **WSL 2 (Ubuntu 22.04)**, **ROS 2 Humble Desktop** e **`colcon`**. Se o computador do laboratório já tiver Ubuntu 22.04 com ROS 2 Humble, pule para o **Passo 3**.

### 1. Instalar WSL 2 e Ubuntu 22.04 (PowerShell como Administrador)

```powershell
wsl --install -d Ubuntu-22.04
```

Reinicie o Windows se solicitado e crie usuário e senha ao abrir o Ubuntu 22.04.

### 2. Instalar ROS 2 Humble e `colcon` (terminal Ubuntu 22.04)

```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && source ~/.bashrc
```

### 3. Clonar e executar a visualização (terminal Ubuntu 22.04)

```bash
git clone https://github.com/kerlisonz/Projeto-PickAndPlace.git
cd Projeto-PickAndPlace
./scripts/rodar_demo.sh
```

- **Câmera no RViz2:** botão esquerdo gira 360°, scroll dá zoom e botão do meio (ou `Shift` + esquerdo) arrasta.
- **Tela preta no RViz2?** Rode `./scripts/rodar_demo.sh --software-gl`.

### Comandos para a demonstração ao vivo

Em um segundo terminal Ubuntu, com a demo rodando:

```bash
ros2 node list                                                 # lista os 6 nós ativos
ros2 topic list                                                # lista os tópicos
ros2 service list                                              # lista os serviços
ros2 service call /ik_solver/test_pose std_srvs/srv/Trigger {} # resolve IK sob demanda
ros2 service call /pick_place/reset std_srvs/srv/Trigger {}    # volta o cilindro para a Mesa 1
ros2 service call /pick_place/start std_srvs/srv/Trigger {}    # reinicia o ciclo
rqt_graph                                                      # abre o grafo de nós
```

Saída real de `/ik_solver/test_pose`:

```text
alvo=(0.500, 0.000, 0.500) m | convergiu=True | erro=0.053 mm | iters=17 | manipulabilidade=0.0816
joint1=0.0deg, joint2=18.3deg, joint3=122.4deg, joint4=-50.7deg, joint5=-0.0deg
```

## Arquitetura no ROS 2

```mermaid
flowchart LR
    PP["pick_place_node\n(Máquina de Estados)"]
    IK["ik_solver_node\n(Solver IK DLS)"]
    RSP["robot_state_publisher\n(URDF para TF)"]
    SC["scene_node\n(Mesas, Cilindro, Trilha)"]
    MON["joint_state_monitor\n(Log no Terminal)"]
    RVIZ["rviz2\n(Visualização 3D)"]

    PP -- "/pick_place/target_pose" --> IK
    PP -- "/joint_states" --> RSP
    PP -- "/joint_states\n/pick_place/phase\n/pick_place/object_attached" --> SC
    PP -- "/joint_states\n/pick_place/phase\n/pick_place/end_effector_pose" --> MON
    RSP -- "/tf e /robot_description" --> RVIZ
    SC -- "/visualization_marker_array" --> RVIZ
```

| Camada ROS 2 | O que existe no projeto |
|---|---|
| Nodes (6) | `pick_place_node`, `ik_solver_node`, `scene_node`, `joint_state_monitor`, `robot_state_publisher`, `rviz2` |
| Topics | `/joint_states`, `/tf`, `/robot_description`, `/visualization_marker_array`, `/pick_place/phase`, `/pick_place/object_attached`, `/pick_place/target_pose`, `/pick_place/end_effector_pose`, `/pick_place/ik_solution`, `/pick_place/ik_metrics` |
| Services | `/pick_place/start`, `/pick_place/reset`, `/pick_place/toggle_loop`, `/ik_solver/test_pose` (`std_srvs/srv/Trigger`) |
| Actions (contexto real) | Em manipuladores físicos com `ros2_control` / MoveIt 2, trajetórias longas usam a Action `FollowJointTrajectory` (feedback e cancelamento); detalhado nos slides. |
| Pacotes | `rclpy`, `robot_state_publisher`, `rviz2`, `sensor_msgs`, `geometry_msgs`, `visualization_msgs`, `std_msgs`, `std_srvs` e `pick_place_demo` |

## Modelagem e Cinemática Inversa

- **Entradas (sensores simulados):** ângulos das juntas (`/joint_states`), pose alvo do objeto na cena e estado da garra.
- **Saídas (atuadores simulados):** comandos para as 5 juntas rotativas (`joint1` a `joint5`) e para os 2 dedos prismáticos da garra (`gripper_left_joint`, `gripper_right_joint`).
- **Algoritmo ([kinematics.py](ros2_ws/src/pick_place_demo/pick_place_demo/kinematics.py)):** Damped Least Squares (Levenberg-Marquardt) com amortecimento $\lambda = 0{,}04$ contra singularidades e limites de junta:

$$\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e$$

- **Resultados:** erro abaixo de 0,09 mm em todos os waypoints, manipulabilidade de Yoshikawa $w = \sqrt{\det(J_v J_v^T)} > 0{,}05$ e interpolação cartesiana (linha reta com IK a cada passo) na pega, elevação, descida e recuo.

<p align="center">
  <img src="docs/figuras/metricas_ik.png" alt="Ângulos das juntas e manipulabilidade de Yoshikawa ao longo do ciclo" width="90%"/>
</p>

## Estrutura do projeto

```text
Projeto-PickAndPlace/
├── README.md                          # guia rápido, arquitetura e créditos
├── CREDITOS.md                        # declaração completa de fontes e IA generativa
├── docs/
│   ├── roteiro_demo.md                # passo a passo da apresentação ao vivo e plano B
│   ├── slides/roteiro_slides.md       # roteiro dos 15 slides do seminário
│   └── figuras/                       # GIF animado, painel 3D e gráfico da IK
├── scripts/
│   ├── rodar_demo.sh                  # compila e sobe a demo no WSL 2 / Ubuntu
│   ├── gerar_figuras.py               # gera o GIF e os gráficos a partir do kinematics.py
│   ├── instalar_deps.sh               # instala pacotes básicos do ROS 2 (Ubuntu)
│   └── rodar_demo.ps1                 # alternativa para ROS 2 nativo no Windows
└── ros2_ws/src/pick_place_demo/       # pacote ROS 2 em Python puro (ament_python)
    ├── urdf/pick_place_arm.urdf       # modelo 3D do braço 5 DOF com garra paralela
    ├── config/pick_place.rviz         # cena e câmera livre pré-configuradas no RViz2
    ├── launch/pick_place.launch.py    # sobe os 6 nós juntos
    ├── pick_place_demo/               # kinematics.py e os 4 nós Python
    └── test/test_kinematics.py        # teste unitário da cinemática
```

## Créditos, fontes e uso de IA generativa

| Fonte | Autoria | Uso no projeto |
|---|---|---|
| [MoveIt Pick and Place Tutorial (ROS Kinetic)](https://docs.ros.org/en/kinetic/api/moveit_tutorials/html/doc/pick_place/pick_place_tutorial.html) | Equipe MoveIt (PickNik e comunidade ROS) | Ideia da cena (duas mesas e cilindro) e etapas de pick-and-place, adaptadas de ROS 1 / MoveIt 1 para ROS 2. |
| [Documentação oficial do ROS 2 Humble](https://docs.ros.org/en/humble/) | Open Robotics | Uso de `rclpy`, `robot_state_publisher`, URDF, `MarkerArray` e `rviz2`. |
| Buss, S. R. (2004), *Introduction to Inverse Kinematics...* | Samuel R. Buss (UCSD) | Formulação do método Damped Least Squares em `kinematics.py`. |
| Siciliano et al. (2009), *Robotics: Modelling, Planning and Control* | Bruno Siciliano et al. | Cinemática direta em $SE(3)$, Jacobiano geométrico e manipulabilidade de Yoshikawa. |
| IA generativa (Claude / Anthropic e Gemini / Google Antigravity) | Ferramentas de IA | Apoio na criação do URDF, solver de IK, nós ROS 2, scripts, figuras/GIF e documentação, com revisão, compilação e testes no ROS 2 Humble. |

Atribuições detalhadas em [CREDITOS.md](CREDITOS.md).
