# Roteiro da demonstração (no laboratório)

## Preparação (antes da apresentação)

1. Copie o projeto para a máquina do laboratório (`git clone https://github.com/kerlisonz/Projeto-PickAndPlace.git` ou via pendrive).
2. Confirme o ambiente ROS 2 do computador:
   - WSL 2 / Ubuntu: rode `./scripts/rodar_demo.sh` (use `--software-gl` se o RViz2 abrir preto).
   - Windows com ROS 2 nativo (PowerShell): ative o ambiente ROS 2 da máquina e rode `.\scripts\rodar_demo.ps1`.
3. Verifique se o RViz2 mostra o braço robótico, a Mesa 1 (Pick), a Mesa 2 (Place), o cilindro, a trilha amarela do efetuador e o rótulo da fase atual.
4. Grave um vídeo curto da tela executando um ciclo completo como backup.
5. Salve prints em `docs/figuras/` (RViz2, `rqt_graph` e saída dos comandos `ros2`).

## Roteiro ao vivo (3 a 5 minutos)

Deixe dois terminais abertos lado a lado com a janela do RViz2.

### Terminal A: subir a demonstração

No WSL 2 / Ubuntu:

```bash
./scripts/rodar_demo.sh
```

No Windows com ROS 2 nativo (PowerShell):

```powershell
.\scripts\rodar_demo.ps1
```

Mostre no Terminal A o nó `joint_state_monitor` imprimindo a fase atual, a posição do TCP e os ângulos das 5 juntas calculados pela Cinemática Inversa.

### Terminal B: mostrar a arquitetura ROS 2 ao vivo

Com o mesmo ambiente ROS 2 carregado:

```bash
ros2 node list
ros2 topic list
ros2 service list
```

Em seguida, demonstre a leitura de estado, o cálculo de IK sob demanda e o controle por serviços:

```bash
# 1. Mensagem real de estado das juntas
ros2 topic echo /joint_states --once

# 2. Métricas da Cinemática Inversa (erro em mm, iterações e manipulabilidade)
ros2 topic echo /pick_place/ik_metrics --once

# 3. Serviço de Cinemática Inversa ao vivo para o ponto de pega (0.50, 0.00, 0.50)
ros2 service call /ik_solver/test_pose std_srvs/srv/Trigger {}

# 4. Resetar e reiniciar um ciclo sob comando
ros2 service call /pick_place/reset std_srvs/srv/Trigger {}
ros2 service call /pick_place/start std_srvs/srv/Trigger {}

# 5. Grafo visual da arquitetura ROS 2
rqt_graph
```

## Problemas comuns e plano B

| Sintoma | O que fazer |
|---|---|
| `ros2` não reconhecido no PowerShell | Carregar o `local_setup.ps1` da instalação ROS 2 antes de rodar o script |
| RViz2 abre com tela preta (WSL2/VM) | Rodar `./scripts/rodar_demo.sh --software-gl` (`export LIBGL_ALWAYS_SOFTWARE=1`) |
| `colcon build` lento ou sem permissão | Manter a pasta do projeto dentro do diretório do usuário (`Downloads` ou `Documentos`) |
| Falha inesperada no dia | Mostrar o vídeo de backup e rodar `python3 ros2_ws/src/pick_place_demo/test/test_kinematics.py` |
