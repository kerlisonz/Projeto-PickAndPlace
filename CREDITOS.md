# Créditos, Fontes e Declaração de Uso de IA Generativa

Este documento registra todas as fontes, ideias originais, referências bibliográficas e o papel de ferramentas de **IA generativa** na construção deste repositório, seguindo as diretrizes de transparência acadêmica da disciplina.

---

## 1. Ideia central e tutorial de referência
- **MoveIt Pick and Place Tutorial (ROS Kinetic / MoveIt 1)** — Equipe MoveIt (PickNik e comunidade ROS)
  - Link: https://docs.ros.org/en/kinetic/api/moveit_tutorials/html/doc/pick_place/pick_place_tutorial.html
  - **O que veio desta fonte**: a concepção visual da cena (**Mesa 1 de origem**, **Mesa 2 de destino** e **objeto cilíndrico**) e a decomposição clássica da tarefa em fases (*aproximação, fechamento da garra, elevação, transporte, posicionamento, abertura da garra e recuo*).
  - **Por que foi adaptado**: o tutorial original foi escrito para **ROS 1 Kinetic / MoveIt 1** (`catkin`, `roscore`, API antiga `pick()/place()`). Como o seminário exige arquitetura **ROS 2** executável nos computadores do laboratório, recriamos conceitualmente a mesma cena e fluxo em **ROS 2 puro (Python + URDF + RViz2)**.

---

## 2. Referências técnicas e bibliográficas
- **Documentação oficial do ROS 2 Humble** — Open Robotics
  - Link: https://docs.ros.org/en/humble/
  - Uso: API `rclpy`, `robot_state_publisher`, formato URDF, mensagens padrão (`sensor_msgs`, `geometry_msgs`, `visualization_msgs`, `std_srvs`) e visualização no `rviz2`.
- **Buss, S. R. (2004)** — *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods* (University of California, San Diego)
  - Uso: formulação do algoritmo iterativo **Damped Least Squares (Levenberg-Marquardt)** implementado em `ros2_ws/src/pick_place_demo/pick_place_demo/kinematics.py`.
- **Siciliano, B., Sciavicco, L., Villani, L., & Oriolo, G. (2009)** — *Robotics: Modelling, Planning and Control* (Springer)
  - Uso: modelagem de cinemática direta por matrizes homogêneas $SE(3)$, Jacobiano geométrico $J_{v,i} = z_i \times (p_e - p_i)$ e índice de manipulabilidade de Yoshikawa $w = \sqrt{\det(J_v J_v^T)}$.

---

## 3. Declaração explícita de uso de IA Generativa
Conforme permitido pelo enunciado da disciplina (mediante citação clara), ferramentas de **IA generativa** foram utilizadas como apoio na implementação e documentação deste projeto:

- **Ferramentas utilizadas**:
  - **Claude (Anthropic)** — estruturação inicial das pastas, roteiros preliminares e primeira versão do monitor de `/joint_states`.
  - **Gemini / Google Antigravity** — adaptação da arquitetura para ROS 2 puro (sem dependência de MoveIt 2/C++), criação do modelo URDF didático 5 DOF + garra, implementação do solver de Cinemática Inversa em Python puro (`kinematics.py`), nós ROS 2 (`ik_solver_node`, `pick_place_node`, `scene_node`, `joint_state_monitor`), configuração do `rviz2`, scripts de execução/figuras, GIF da simulação e organização do `README.md`.
- **Validação humana**:
  - Todo o código foi revisado, compilado com `colcon build`, testado localmente no **ROS 2 Humble (WSL 2 / Ubuntu 22.04)** e verificado numericamente via testes unitários (`test_kinematics.py`) e chamadas reais de serviços ROS 2 antes da apresentação.

---

## 4. Repositório e autoria da apresentação
- **Repositório GitHub**: https://github.com/kerlisonz/Projeto-PickAndPlace
- **Autor / Integrantes**: Kerlison Kennedy *(adicione os demais integrantes do grupo, se houver)*
