# Roteiro da demonstração (no laboratório)

## Preparação (antes da apresentação)
1. Copiar a pasta do projeto para a máquina do laboratório (via `git clone` ou pendrive).
2. Confirmar o ambiente ROS 2 do laboratório:
   - **Windows nativo (PowerShell)**: ativar o ambiente ROS 2 da máquina e rodar `.\scripts\rodar_demo.ps1`.
   - **WSL2 / Ubuntu**: rodar `./scripts/rodar_demo.sh` (ou `--software-gl` se o RViz ficar preto).
3. Verificar que o RViz2 abre mostrando o braço robótico, **Mesa 1 (Pick)**, **Mesa 2 (Place)**, o **cilindro azul**, a **trilha amarela** do efetuador e o rótulo da **Fase** atual.
4. Gravar um **vídeo curto de backup** da tela executando um ciclo completo.
5. Salvar prints em `docs/figuras/`: RViz2 em 3 fases diferentes, `rqt_graph` e saída dos comandos `ros2` abaixo.

---

## Roteiro ao vivo (3 a 5 minutos)

Abrir **2 terminais** lado a lado + a janela do **RViz2**:

### Terminal A — Subir a demonstração
- **Windows (PowerShell)**:
  ```powershell
  .\scripts\rodar_demo.ps1
  ```
- **WSL2 / Linux**:
  ```bash
  ./scripts/rodar_demo.sh
  ```
Mostre no Terminal A o nó `joint_state_monitor` imprimindo em tempo real a **fase atual**, a **posição do TCP** e os **ângulos das 5 juntas** calculados pela Cinemática Inversa.

### Terminal B — Mostrar a arquitetura ROS 2 ao vivo
Com o mesmo ambiente ROS 2 carregado no Terminal B:
```bash
ros2 node list
ros2 topic list
ros2 service list
```
Depois, demonstre o **cálculo de Cinemática Inversa sob demanda** e o **controle por serviços**:
```bash
# 1. Ver uma mensagem real de entrada/estado das juntas
ros2 topic echo /joint_states --once

# 2. Ver as métricas da Cinemática Inversa (erro em mm, iterações e manipulabilidade)
ros2 topic echo /pick_place/ik_metrics --once

# 3. Chamar o serviço de Cinemática Inversa ao vivo para o ponto de pega (0.50, 0.00, 0.50)
ros2 service call /ik_solver/test_pose std_srvs/srv/Trigger {}

# 4. Pausar loop automático / resetar / reiniciar um ciclo sob comando
ros2 service call /pick_place/reset std_srvs/srv/Trigger {}
ros2 service call /pick_place/start std_srvs/srv/Trigger {}

# 5. Abrir o grafo visual da arquitetura ROS 2
rqt_graph
```

---

## Problemas comuns e plano B
| Sintoma | O que fazer |
|---|---|
| `ros2` não reconhecido no PowerShell | Carregar o `local_setup.ps1` da instalação ROS 2 do laboratório antes de rodar o script |
| RViz2 abre com tela preta (WSL2/VM) | Rodar `./scripts/rodar_demo.sh --software-gl` (`export LIBGL_ALWAYS_SOFTWARE=1`) |
| `colcon build` lento ou permissão | Garantir que a pasta do projeto está no diretório do usuário (ex.: `Downloads` ou `Documentos`) |
| Falha inesperada no dia | Abrir o vídeo de backup + rodar `python ros2_ws/src/pick_place_demo/test/test_kinematics.py` para provar o solver |
