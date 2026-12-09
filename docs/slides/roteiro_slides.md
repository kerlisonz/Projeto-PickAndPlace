# Roteiro dos slides (~15–20 min)

1. **Capa** — título (*Pick-and-Place com Cinemática Inversa em ROS 2*), integrantes, disciplina, data.
2. **O problema: Pick-and-Place** — pegar um objeto na Mesa 1 e posicioná-lo na Mesa 2; aplicações reais (manufatura, logística, laboratórios).
3. **Fases da tarefa** — `HOME` → `APPROACH_PICK` → `MOVE_TO_PICK` → `CLOSE_GRIPPER` → `LIFT_OBJECT` → `TRANSPORT` → `LOWER_TO_PLACE` → `OPEN_GRIPPER` → `RETREAT` → `RETURN_HOME`.
4. **Modelagem: Entradas (sensores)** — estado das juntas (`/joint_states`, encoders simulados), pose alvo do objeto (na demo: conhecida na cena; no robô real: câmera RGB-D / AprilTag), estado de agarre.
5. **Modelagem: Saídas (atuadores)** — ângulos desejados das 5 juntas rotativas do braço (`joint1..joint5`) e abertura linear da garra paralela (`gripper_left_joint`, `gripper_right_joint`).
6. **Cinemática Direta × Cinemática Inversa**
   - **FK**: ângulos $q \rightarrow$ pose $T(q) \in SE(3)$ do TCP (produto de matrizes homogêneas $4 \times 4$).
   - **IK**: pose desejada $(x, y, z, \text{pitch}, \text{roll}) \rightarrow$ ângulos $q$.
7. **Desafios matemáticos e algorítmicos**
   - Múltiplas soluções (*elbow-up* vs *elbow-down* — escolha da semente para evitar colisão com as mesas).
   - **Singularidades cinemáticas** (perda de posto do Jacobiano, medida pelo índice de manipulabilidade de Yoshikawa $w = \sqrt{\det(J_v J_v^T)}$).
   - **Solução adotada no código**: *Damped Least Squares* (Levenberg-Marquardt): $\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e$ + respeito aos limites das juntas.
   - Diferença entre interpolação no **espaço de juntas** (transporte) e no **espaço cartesiano** (aproximação/elevação em linha reta via IK em cada passo).
8. **Arquitetura no ROS 2 (visão geral)** — print do `rqt_graph` mostrando os 6 nós conectados (`pick_place_node`, `ik_solver_node`, `scene_node`, `robot_state_publisher`, `joint_state_monitor`, `rviz2`).
9. **Nodes, Topics, Services e Actions**
   - **Nodes**: papel de cada um dos 6 nós.
   - **Topics**: `/joint_states`, `/tf`, `/robot_description`, `/visualization_marker_array`, `/pick_place/phase`, `/pick_place/target_pose`, `/pick_place/end_effector_pose`, `/pick_place/ik_metrics`.
   - **Services**: `/pick_place/start`, `/pick_place/reset`, `/pick_place/toggle_loop`, `/ik_solver/test_pose`.
   - **Actions (contexto industrial / MoveIt 2)**: explicar onde entra a Action `FollowJointTrajectory` quando há controladores `ros2_control` / MoveIt 2 em um robô real (envio de trajetória longa com *feedback* e cancelamento).
10. **Pacotes ROS 2 envolvidos** — `rclpy`, `robot_state_publisher`, `rviz2`, `sensor_msgs`, `geometry_msgs`, `visualization_msgs`, `std_srvs` e o pacote do grupo `pick_place_demo`.
11. **Do tutorial MoveIt 1 (ROS Kinetic) ao nosso ROS 2** — por que adaptamos: o tutorial indicado usa ROS 1 Kinetic / MoveIt 1 (`catkin`, `pick()/place()`). Recriamos a mesma cena (2 mesas + cilindro) e as mesmas etapas em ROS 2 puro (Python + URDF + RViz2) para portabilidade no laboratório e transparência didática da matemática da IK.
12. **Demonstração ao vivo** — mostrar RViz2 + monitor de juntas + `ros2 service call /ik_solver/test_pose` + `rqt_graph` (roteiro em `docs/roteiro_demo.md`).
13. **Resultados numéricos da IK** — erro de posição (< 0,1 mm), convergência em 8–11 iterações, manipulabilidade > 0,05 e cota do cotovelo sempre acima das mesas.
14. **Créditos, repositório e referências** — link do repositório do grupo, tutorial original do MoveIt Kinetic, referências de IK e declaração de uso de IA generativa.
15. **Perguntas**.
