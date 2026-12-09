# Créditos, fontes e uso de IA generativa

## 1. Tutorial de referência (ideia central)

- MoveIt Pick and Place Tutorial (ROS Kinetic / MoveIt 1), da equipe MoveIt (PickNik e comunidade ROS): https://docs.ros.org/en/kinetic/api/moveit_tutorials/html/doc/pick_place/pick_place_tutorial.html
- Dele vieram a cena com duas mesas (origem e destino), o cilindro manipulado e a divisão da tarefa em fases (aproximação, fechamento da garra, elevação, transporte, posicionamento, abertura da garra e recuo).
- O tutorial original usa ROS 1 Kinetic e MoveIt 1 (`catkin`, `roscore` e a antiga API `pick()`/`place()`). Como o seminário pede ROS 2 rodando na máquina do laboratório, a cena e o fluxo foram recriados em ROS 2 puro com Python, URDF e RViz2.

## 2. Referências técnicas e bibliográficas

- Documentação oficial do ROS 2 Humble (Open Robotics): https://docs.ros.org/en/humble/. Usada para `rclpy`, `robot_state_publisher`, URDF, mensagens padrão (`sensor_msgs`, `geometry_msgs`, `visualization_msgs`, `std_srvs`) e `rviz2`.
- Buss, S. R. (2004), *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods* (UCSD). Base do algoritmo Damped Least Squares implementado em `ros2_ws/src/pick_place_demo/pick_place_demo/kinematics.py`.
- Siciliano, B., Sciavicco, L., Villani, L., & Oriolo, G. (2009), *Robotics: Modelling, Planning and Control* (Springer). Base para cinemática direta em $SE(3)$, Jacobiano geométrico $J_{v,i} = z_i \times (p_e - p_i)$ e índice de manipulabilidade de Yoshikawa $w = \sqrt{\det(J_v J_v^T)}$.

## 3. Uso de IA generativa

Ferramentas de IA generativa foram usadas como apoio na implementação e na documentação, conforme permitido pelo enunciado da disciplina:

- Claude (Anthropic): organização inicial das pastas, roteiros preliminares e primeira versão do monitor de `/joint_states`.
- Gemini / Google Antigravity: adaptação para ROS 2 puro (sem MoveIt 2 ou compilação C++), modelo URDF 5 DOF com garra, solver de Cinemática Inversa em Python puro (`kinematics.py`), nós ROS 2 (`ik_solver_node`, `pick_place_node`, `scene_node`, `joint_state_monitor`), configuração do `rviz2`, scripts, figuras, GIF e revisão de texto e código.

Todo o código foi compilado com `colcon build`, executado no ROS 2 Humble (WSL 2 / Ubuntu 22.04) e verificado pelos testes unitários em `test_kinematics.py` e chamadas reais aos serviços ROS 2.

## 4. Repositório e autoria da apresentação

- Repositório GitHub: https://github.com/kerlisonz/Projeto-PickAndPlace
- Integrantes: Kerlison Kennedy *(adicionar os demais integrantes do grupo, se houver)*
