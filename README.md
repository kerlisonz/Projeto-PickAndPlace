# Seminário ROS 2 — Pick-and-Place com Cinemática Inversa

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)
![Python 3](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)
![RViz2](https://img.shields.io/badge/Visualiza%C3%A7%C3%A3o-RViz2-orange)
![Zero Deps](https://img.shields.io/badge/IK%20Solver-Python%20Puro-2ea44f)

Aplicação didática em **ROS 2 + RViz2** (somente visualização, sem robô físico) que simula um braço robótico de **5 graus de liberdade + garra paralela** pegando um cilindro na **Mesa 1** e posicionando na **Mesa 2**, usando **Cinemática Inversa** (*Damped Least Squares*) implementada em Python puro.

<p align="center">
  <img src="docs/figuras/demo_pick_place.gif" alt="Animação do ciclo completo de Pick-and-Place em ROS 2 com Cinemática Inversa" width="88%"/>
</p>

<details>
<summary>Ver painel estático das 4 etapas principais (para os slides)</summary>
<p align="center">
  <img src="docs/figuras/simulacao_pick_place.png" alt="Visualização 3D das 4 etapas do Pick-and-Place em ROS 2" width="100%"/>
</p>
</details>

> [!IMPORTANT]
> **Transparência, Fontes e Uso de IA Generativa**
> - **Inspiração conceitual (cena e etapas)**: [MoveIt Pick and Place Tutorial — ROS Kinetic (MoveIt 1)](https://docs.ros.org/en/kinetic/api/moveit_tutorials/html/doc/pick_place/pick_place_tutorial.html), de autoria da equipe **MoveIt / PickNik e comunidade ROS**.
> - **Base matemática da Cinemática Inversa**: *Damped Least Squares* (Buss, 2004) e índice de manipulabilidade de Yoshikawa (Siciliano et al.).
> - **Uso de IA Generativa**: a organização do repositório, o modelo URDF didático, a reimplementação em **ROS 2 puro (Python + RViz2)**, o solver de Cinemática Inversa, os scripts de automação, as figuras/GIF e a documentação foram desenvolvidos com auxílio de **IA generativa** (**Claude / Anthropic** e **Gemini / Google Antigravity**) e validados/executados pelo autor no ROS 2 Humble. Veja o detalhamento completo na seção [Créditos, Fontes e Transparência](#créditos-fontes-e-transparência) e em [CREDITOS.md](CREDITOS.md).

---

## Como baixar e rodar (PC Windows zerado)

Você só precisa instalar **3 coisas** (nada de MoveIt 2, Gazebo ou `pip install`):
1. **WSL 2 + Ubuntu 22.04**
2. **ROS 2 Humble Desktop** (já inclui `rviz2`, `robot_state_publisher` e `rqt_graph`)
3. **colcon**

> Se a máquina do laboratório **já tiver Ubuntu 22.04 + ROS 2 Humble**, pule direto para o **Passo 3**.

### Passo 1 — Instalar WSL 2 + Ubuntu 22.04 (Windows)
Abra o **PowerShell como Administrador** e execute:
```powershell
wsl --install -d Ubuntu-22.04
```
Reinicie o Windows se solicitado. Ao abrir o **Ubuntu 22.04** pela primeira vez, crie um usuário e senha.

### Passo 2 — Instalar ROS 2 Humble + colcon (Ubuntu 22.04)
Copie e cole no terminal do **Ubuntu 22.04**:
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

### Passo 3 — Clonar o projeto e executar a visualização (Ubuntu 22.04)
```bash
git clone https://github.com/kerlisonz/Projeto-PickAndPlace.git
cd Projeto-PickAndPlace
./scripts/rodar_demo.sh
```
O script compila o pacote automaticamente (~5 s) e abre o **RViz2** com a simulação rodando.

> **RViz2 abriu com tela preta?** Rode com renderização por software:
> ```bash
> ./scripts/rodar_demo.sh --software-gl
> ```

---

## Arquitetura no ROS 2

```mermaid
flowchart LR
    PP["pick_place_node\n(Máquina de Estados)"]
    IK["ik_solver_node\n(Cinemática Inversa DLS)"]
    RSP["robot_state_publisher\n(URDF → TF)"]
    SC["scene_node\n(Mesas, Cilindro, Trilha)"]
    MON["joint_state_monitor\n(Log no Terminal)"]
    RVIZ["rviz2\n(Visualização 3D)"]

    PP -- "/pick_place/target_pose" --> IK
    IK -- "/pick_place/ik_metrics\n/pick_place/ik_solution" --> MON
    PP -- "/joint_states" --> RSP
    PP -- "/joint_states\n/pick_place/phase\n/pick_place/object_attached" --> SC
    PP -- "/joint_states\n/pick_place/phase\n/pick_place/end_effector_pose" --> MON
    RSP -- "/tf & /robot_description" --> RVIZ
    SC -- "/visualization_marker_array" --> RVIZ
```

### Comandos ao vivo (para mostrar na apresentação)
Com a demo rodando, abra um **segundo terminal Ubuntu**:
```bash
ros2 node list                                                 # 6 nós ativos
ros2 topic list                                                # tópicos da simulação
ros2 service list                                              # serviços disponíveis
ros2 service call /ik_solver/test_pose std_srvs/srv/Trigger {} # resolve IK sob demanda
ros2 service call /pick_place/reset std_srvs/srv/Trigger {}    # reseta cena para Mesa 1
ros2 service call /pick_place/start std_srvs/srv/Trigger {}    # reinicia ciclo
rqt_graph                                                      # grafo visual dos nós
```

Exemplo de resposta real do serviço `/ik_solver/test_pose`:
```text
success=True
alvo=(0.500, 0.000, 0.500) m | convergiu=True | erro=0.053 mm | iters=17 | manipulabilidade=0.0816
joint1=0.0deg, joint2=18.3deg, joint3=122.4deg, joint4=-50.7deg, joint5=-0.0deg
```

---

## Modelagem e Cinemática Inversa

O solver em [kinematics.py](ros2_ws/src/pick_place_demo/pick_place_demo/kinematics.py) implementa **Mínimos Quadrados Amortecidos (*Damped Least Squares*)**:

$$\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e$$

- **Erro de posição**: < 0,09 mm em todos os pontos do ciclo.
- **Proteção contra singularidades**: fator de amortecimento $\lambda = 0{,}04$ + monitoramento do índice de manipulabilidade de Yoshikawa $w = \sqrt{\det(J_v J_v^T)}$.
- **Trajetórias**: interpolação **cartesiana** (linha reta via IK a cada frame) nas fases de aproximação, elevação, descida e recuo; interpolação no **espaço de juntas** no transporte entre mesas.

<p align="center">
  <img src="docs/figuras/metricas_ik.png" alt="Ângulos das juntas e índice de manipulabilidade ao longo do ciclo" width="92%"/>
</p>

---

## Organização das pastas

```text
Projeto-PickAndPlace/
├── README.md                          # guia rápido de instalação, uso e arquitetura
├── CREDITOS.md                        # autores originais, referências e declaração de IA
├── .gitignore                         # ignora build/, install/, log/ e caches Python
├── docs/                              # material do seminário
│   ├── README.md                      # índice da documentação
│   ├── roteiro_demo.md                # passo a passo da apresentação ao vivo + plano B
│   ├── slides/
│   │   └── roteiro_slides.md          # roteiro dos 15 slides (modelagem + ROS 2)
│   └── figuras/
│       ├── demo_pick_place.gif        # animação do ciclo completo de Pick-and-Place
│       ├── simulacao_pick_place.png   # painel estático das 4 etapas (para slides)
│       └── metricas_ik.png            # curvas das juntas e manipulabilidade
├── scripts/                           # scripts de automação
│   ├── README.md                      # resumo dos scripts
│   ├── rodar_demo.sh                  # compila e executa a demo no WSL 2 / Ubuntu
│   ├── instalar_deps.sh               # instala pacotes básicos do ROS 2 (Ubuntu)
│   ├── rodar_demo.ps1                 # alternativa para ROS 2 nativo no Windows
│   └── gerar_figuras.py               # regera as figuras a partir do kinematics.py
└── ros2_ws/                           # workspace ROS 2
    └── src/pick_place_demo/           # pacote ament_python (zero dependências externas)
        ├── package.xml                # dependências ROS 2 padrão
        ├── setup.py / setup.cfg       # pontos de entrada dos nós Python
        ├── urdf/pick_place_arm.urdf   # modelo 3D do braço 5 DOF + garra paralela
        ├── config/pick_place.rviz     # cena pré-configurada do RViz2
        ├── launch/pick_place.launch.py# launch único que sobe todos os 6 nós
        ├── pick_place_demo/
        │   ├── kinematics.py          # FK, Jacobiano geométrico e IK (DLS)
        │   ├── ik_solver_node.py      # nó de IK + serviço /ik_solver/test_pose
        │   ├── pick_place_node.py     # máquina de estados + serviços de controle
        │   ├── scene_node.py          # mesas, cilindro, texto da fase e trilha 3D
        │   └── joint_state_monitor.py # monitor de /joint_states e TCP no terminal
        └── test/test_kinematics.py    # teste unitário da cinemática
```

---

## Créditos, Fontes e Transparência

Este projeto foi desenvolvido para seminário acadêmico de ROS 2 com transparência total sobre suas origens conceituais, referências técnicas e uso de inteligência artificial generativa:

| Origem / Fonte | Autoria | Como foi utilizado neste projeto |
|---|---|---|
| **[MoveIt Pick and Place Tutorial (ROS Kinetic)](https://docs.ros.org/en/kinetic/api/moveit_tutorials/html/doc/pick_place/pick_place_tutorial.html)** | Equipe MoveIt (PickNik / comunidade ROS) | Ideia central da cena (2 mesas + objeto cilíndrico) e sequência das fases de manipulação (*pré-aproximação → pega → elevação → transporte → soltura → recuo*), adaptadas de ROS 1 / MoveIt 1 para ROS 2. |
| **[Documentação Oficial do ROS 2 (Humble)](https://docs.ros.org/en/humble/)** | Open Robotics | Arquitetura de nós (`rclpy`), `robot_state_publisher`, URDF, `MarkerArray` e configuração do `rviz2`. |
| **Buss, S. R. (2004)** — *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods* | Samuel R. Buss (UCSD) | Formulação matemática do método *Damped Least Squares* ($\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e$) usado em `kinematics.py`. |
| **Siciliano et al. (2009)** — *Robotics: Modelling, Planning and Control* | Bruno Siciliano et al. | Cinemática direta por matrizes homogêneas, Jacobiano geométrico e índice de manipulabilidade de Yoshikawa. |
| **IA Generativa (Claude — Anthropic; Gemini — Google Antigravity)** | Ferramentas de IA assistiva | Geração e refatoração do modelo URDF didático, solver de IK em Python puro, nós ROS 2, scripts de execução/figuras, GIF animado e roteiros — **revisados, compilados e validados no ROS 2 Humble** pelo autor. |

Detalhes completos e atribuições por arquivo em [CREDITOS.md](CREDITOS.md).
