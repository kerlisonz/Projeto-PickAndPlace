# Seminário ROS 2: Pick-and-Place com Cinemática Inversa

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)
![Python 3](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)
![RViz2](https://img.shields.io/badge/Visualiza%C3%A7%C3%A3o-RViz2-orange)
![IK Solver](https://img.shields.io/badge/IK%20Solver-Python%20Puro-2ea44f)

Aplicação em ROS 2 e RViz2 (somente visualização, sem robô físico) que simula um braço robótico de 5 graus de liberdade com garra paralela. O braço pega um cilindro na Mesa 1 e o coloca na Mesa 2 usando Cinemática Inversa pelo método Damped Least Squares, escrito em Python puro.

<p align="center">
  <img src="docs/figuras/demo_pick_place.gif" alt="Animação do ciclo de Pick-and-Place em ROS 2 com Cinemática Inversa" width="88%"/>
</p>

<details>
<summary>Ver painel estático das 4 etapas principais (para usar nos slides)</summary>
<p align="center">
  <img src="docs/figuras/simulacao_pick_place.png" alt="Visualização 3D das 4 etapas do Pick-and-Place em ROS 2" width="100%"/>
</p>
</details>

> [!IMPORTANT]
> **Fontes, referências e uso de IA generativa**
> - A cena (duas mesas e cilindro) e a sequência de etapas vêm do [MoveIt Pick and Place Tutorial (ROS Kinetic / MoveIt 1)](https://docs.ros.org/en/kinetic/api/moveit_tutorials/html/doc/pick_place/pick_place_tutorial.html), da equipe MoveIt / PickNik e comunidade ROS.
> - A matemática da Cinemática Inversa segue o método Damped Least Squares (Buss, 2004) e o índice de manipulabilidade de Yoshikawa (Siciliano et al., 2009).
> - O modelo URDF didático, a reimplementação em ROS 2 puro (Python + RViz2), o solver de IK, os scripts, as figuras, o GIF e a documentação foram feitos com auxílio de IA generativa (Claude / Anthropic e Gemini / Google Antigravity) e revisados, compilados e testados no ROS 2 Humble. Os créditos completos estão no final desta página e em [CREDITOS.md](CREDITOS.md).

## O que instalar (PC Windows zerado)

Você só precisa instalar três coisas, sem MoveIt 2, Gazebo ou pacotes extras do `pip`:

1. WSL 2 com Ubuntu 22.04
2. ROS 2 Humble Desktop (já traz `rviz2`, `robot_state_publisher` e `rqt_graph`)
3. `colcon`

Se o computador do laboratório já tiver Ubuntu 22.04 e ROS 2 Humble, pule para o Passo 3.

### Passo 1: instalar WSL 2 e Ubuntu 22.04 (Windows)

Abra o PowerShell como Administrador e execute:

```powershell
wsl --install -d Ubuntu-22.04
```

Reinicie o Windows se ele pedir. Ao abrir o Ubuntu 22.04 pela primeira vez, crie um usuário e uma senha.

### Passo 2: instalar ROS 2 Humble e colcon (Ubuntu 22.04)

Cole estes comandos no terminal do Ubuntu 22.04:

```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions

echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### Passo 3: baixar o projeto e rodar a visualização (Ubuntu 22.04)

```bash
git clone https://github.com/kerlisonz/Projeto-PickAndPlace.git
cd Projeto-PickAndPlace
./scripts/rodar_demo.sh
```

O script compila o pacote (leva cerca de 5 segundos) e abre o RViz2 com a cena já configurada. Se a janela do RViz2 abrir preta por falta de aceleração gráfica, rode com renderização por software:

```bash
./scripts/rodar_demo.sh --software-gl
```

## Arquitetura no ROS 2

```mermaid
flowchart LR
    PP["pick_place_node\n(Máquina de Estados)"]
    IK["ik_solver_node\n(Cinemática Inversa DLS)"]
    RSP["robot_state_publisher\n(URDF para TF)"]
    SC["scene_node\n(Mesas, Cilindro, Trilha)"]
    MON["joint_state_monitor\n(Log no Terminal)"]
    RVIZ["rviz2\n(Visualização 3D)"]

    PP -- "/pick_place/target_pose" --> IK
    IK -- "/pick_place/ik_metrics\n/pick_place/ik_solution" --> MON
    PP -- "/joint_states" --> RSP
    PP -- "/joint_states\n/pick_place/phase\n/pick_place/object_attached" --> SC
    PP -- "/joint_states\n/pick_place/phase\n/pick_place/end_effector_pose" --> MON
    RSP -- "/tf e /robot_description" --> RVIZ
    SC -- "/visualization_marker_array" --> RVIZ
```

### Comandos para a demonstração ao vivo

Com a simulação aberta, use um segundo terminal Ubuntu para inspecionar os nós e testar os serviços:

```bash
ros2 node list                                                 # 6 nós ativos
ros2 topic list                                                # tópicos da simulação
ros2 service list                                              # serviços disponíveis
ros2 service call /ik_solver/test_pose std_srvs/srv/Trigger {} # resolve IK sob demanda
ros2 service call /pick_place/reset std_srvs/srv/Trigger {}    # reseta cena para a Mesa 1
ros2 service call /pick_place/start std_srvs/srv/Trigger {}    # inicia novo ciclo
rqt_graph                                                      # grafo visual dos nós
```

Exemplo real de saída do serviço `/ik_solver/test_pose`:

```text
success=True
alvo=(0.500, 0.000, 0.500) m | convergiu=True | erro=0.053 mm | iters=17 | manipulabilidade=0.0816
joint1=0.0deg, joint2=18.3deg, joint3=122.4deg, joint4=-50.7deg, joint5=-0.0deg
```

## Modelagem e Cinemática Inversa

O solver em [kinematics.py](ros2_ws/src/pick_place_demo/pick_place_demo/kinematics.py) resolve a Cinemática Inversa por Mínimos Quadrados Amortecidos (Damped Least Squares):

$$\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e$$

O erro de posição fica abaixo de 0,09 mm em todos os pontos do ciclo. O fator de amortecimento $\lambda = 0{,}04$ evita instabilidade perto de singularidades, enquanto o índice de manipulabilidade de Yoshikawa $w = \sqrt{\det(J_v J_v^T)}$ acompanha a folga cinemática ao longo da trajetória. Nas fases de aproximação, elevação, descida e recuo, o robô faz interpolação cartesiana (linha reta com IK a cada passo); no transporte entre as mesas, usa interpolação no espaço de juntas.

<p align="center">
  <img src="docs/figuras/metricas_ik.png" alt="Ângulos das juntas e índice de manipulabilidade ao longo do ciclo" width="92%"/>
</p>

## Estrutura de pastas

```text
Projeto-PickAndPlace/
├── README.md                           # guia de instalação, uso e arquitetura
├── CREDITOS.md                         # fontes, referências e uso de IA generativa
├── .gitignore                          # ignora build/, install/, log/ e arquivos temporários
├── docs/
│   ├── README.md                       # índice da documentação
│   ├── roteiro_demo.md                 # passo a passo da demonstração no laboratório
│   ├── slides/
│   │   └── roteiro_slides.md           # roteiro dos slides do seminário
│   └── figuras/
│       ├── demo_pick_place.gif         # animação do ciclo completo
│       ├── simulacao_pick_place.png    # painel com 4 etapas do ciclo
│       └── metricas_ik.png             # ângulos das juntas e manipulabilidade
├── scripts/
│   ├── README.md                       # resumo dos scripts
│   ├── rodar_demo.sh                   # compila e executa a demo no WSL 2 / Ubuntu
│   ├── instalar_deps.sh                # instala pacotes básicos do ROS 2 no Ubuntu
│   ├── rodar_demo.ps1                  # alternativa para ROS 2 nativo no Windows
│   └── gerar_figuras.py                # gera o GIF e os gráficos a partir do kinematics.py
└── ros2_ws/
    └── src/pick_place_demo/            # pacote ROS 2 em Python puro (ament_python)
        ├── package.xml                 # dependências padrão do ROS 2
        ├── setup.py / setup.cfg        # pontos de entrada dos nós
        ├── urdf/pick_place_arm.urdf    # modelo 3D do braço 5 DOF com garra paralela
        ├── config/pick_place.rviz      # configuração da cena no RViz2
        ├── launch/pick_place.launch.py # sobe os 6 nós juntos
        ├── pick_place_demo/
        │   ├── kinematics.py           # FK, Jacobiano geométrico, IK (DLS) e poses da cena
        │   ├── ik_solver_node.py       # nó de IK e serviço /ik_solver/test_pose
        │   ├── pick_place_node.py      # máquina de estados e serviços de controle
        │   ├── scene_node.py           # mesas, cilindro, texto da fase e trilha 3D
        │   └── joint_state_monitor.py  # log das juntas e da posição do TCP no terminal
        └── test/test_kinematics.py     # teste unitário da cinemática
```

## Créditos, fontes e uso de IA generativa

| Fonte | Autoria | Uso no projeto |
|---|---|---|
| [MoveIt Pick and Place Tutorial (ROS Kinetic)](https://docs.ros.org/en/kinetic/api/moveit_tutorials/html/doc/pick_place/pick_place_tutorial.html) | Equipe MoveIt (PickNik e comunidade ROS) | Referência da cena (duas mesas e cilindro) e da sequência de etapas do pick-and-place, adaptada de ROS 1 / MoveIt 1 para ROS 2. |
| [Documentação oficial do ROS 2 Humble](https://docs.ros.org/en/humble/) | Open Robotics | Uso de `rclpy`, `robot_state_publisher`, URDF, `MarkerArray` e `rviz2`. |
| Buss, S. R. (2004), *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods* | Samuel R. Buss (UCSD) | Formulação do método Damped Least Squares implementado em `kinematics.py`. |
| Siciliano et al. (2009), *Robotics: Modelling, Planning and Control* | Bruno Siciliano et al. | Cinemática direta por matrizes homogêneas, Jacobiano geométrico e manipulabilidade de Yoshikawa. |
| IA generativa (Claude / Anthropic e Gemini / Google Antigravity) | Ferramentas de IA | Auxílio na criação do URDF, solver de IK em Python puro, nós ROS 2, scripts, figuras, GIF e documentação, com revisão, compilação e testes feitos no ROS 2 Humble. |

Veja o detalhamento completo em [CREDITOS.md](CREDITOS.md).
