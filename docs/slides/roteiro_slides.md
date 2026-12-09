# Roteiro dos slides (15 a 20 min)

1. Capa: título (Pick-and-Place com Cinemática Inversa em ROS 2), integrantes, disciplina e data.
2. O problema de Pick-and-Place: pegar um objeto na Mesa 1 e posicioná-lo na Mesa 2; exemplos de uso em manufatura, logística e laboratórios.
3. Fases da tarefa: `HOME`, `APPROACH_PICK`, `MOVE_TO_PICK`, `CLOSE_GRIPPER`, `LIFT_OBJECT`, `TRANSPORT`, `LOWER_TO_PLACE`, `OPEN_GRIPPER`, `RETREAT` e `RETURN_HOME`.
4. Modelagem, entradas (sensores): estado das juntas (`/joint_states`, encoders simulados), pose alvo do objeto (conhecida na cena; num robô real viria de câmera RGB-D ou AprilTag) e estado de agarre.
5. Modelagem, saídas (atuadores): ângulos das 5 juntas rotativas do braço (`joint1` a `joint5`) e abertura linear da garra paralela (`gripper_left_joint`, `gripper_right_joint`).
6. Cinemática Direta e Cinemática Inversa: na FK, ângulos $q$ geram a pose $T(q) \in SE(3)$ do TCP por produto de matrizes $4 \times 4$; na IK, a pose desejada $(x, y, z, \text{pitch}, \text{roll})$ determina os ângulos $q$.
7. Desafios matemáticos e algorítmicos:
   - Múltiplas soluções (configuração elbow-up escolhida pela semente inicial para não bater nas mesas).
   - Singularidades cinemáticas (perda de posto do Jacobiano, acompanhada pela manipulabilidade de Yoshikawa $w = \sqrt{\det(J_v J_v^T)}$).
   - Método Damped Least Squares ($\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e$) com limites de junta.
   - Diferença entre interpolação no espaço de juntas (transporte) e interpolação cartesiana (aproximação, elevação, descida e recuo em linha reta).
8. Arquitetura no ROS 2: diagrama ou print do `rqt_graph` com os 6 nós conectados (`pick_place_node`, `ik_solver_node`, `scene_node`, `robot_state_publisher`, `joint_state_monitor` e `rviz2`).
9. Nodes, Topics, Services e Actions:
   - Nodes: papel de cada um dos 6 nós.
   - Topics: `/joint_states`, `/tf`, `/robot_description`, `/visualization_marker_array`, `/pick_place/phase`, `/pick_place/target_pose`, `/pick_place/end_effector_pose` e `/pick_place/ik_metrics`.
   - Services: `/pick_place/start`, `/pick_place/reset`, `/pick_place/toggle_loop` e `/ik_solver/test_pose`.
   - Actions (contexto de robô real / MoveIt 2): onde entra a Action `FollowJointTrajectory` quando existem controladores `ros2_control` (envio de trajetória longa com feedback e cancelamento).
10. Pacotes ROS 2 envolvidos: `rclpy`, `robot_state_publisher`, `rviz2`, `sensor_msgs`, `geometry_msgs`, `visualization_msgs`, `std_srvs` e o pacote `pick_place_demo`.
11. Adaptação do tutorial MoveIt 1 (ROS Kinetic) para ROS 2: o tutorial original usa ROS 1 Kinetic e MoveIt 1 (`catkin`, `pick()`/`place()`). A mesma cena (duas mesas e cilindro) e as mesmas fases foram reimplementadas em ROS 2 puro (Python, URDF e RViz2) para facilitar a execução no laboratório e deixar o cálculo de IK aberto no código.
12. Demonstração ao vivo: RViz2, monitor de juntas, `ros2 service call /ik_solver/test_pose` e `rqt_graph` (detalhes em `docs/roteiro_demo.md`).
13. Resultados numéricos da IK: erro abaixo de 0,09 mm, convergência em 8 a 11 iterações, manipulabilidade acima de 0,05 e cota do cotovelo sempre acima das mesas (gráfico `docs/figuras/metricas_ik.png`).
14. Créditos, repositório e referências: link do repositório (`https://github.com/kerlisonz/Projeto-PickAndPlace`), tutorial original do MoveIt Kinetic, referências de IK (Buss 2004; Siciliano et al. 2009) e declaração de uso de IA generativa.
15. Perguntas.
