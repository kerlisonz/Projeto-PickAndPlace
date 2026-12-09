# Scripts Utilitários

| Script | Para que serve | Como usar |
|---|---|---|
| `rodar_demo.sh` | Compila (se necessário) e sobe toda a demo no **WSL 2 / Ubuntu** | `./scripts/rodar_demo.sh` (ou `--software-gl` se tela preta) |
| `instalar_deps.sh` | Instala apenas os pacotes básicos do ROS 2 no Ubuntu/WSL2 (`rviz2`, `robot_state_publisher`, `rqt_graph`) | `./scripts/instalar_deps.sh` |
| `rodar_demo.ps1` | Alternativa para **Windows com ROS 2 nativo** (PowerShell) | `.\scripts\rodar_demo.ps1` |
| `gerar_figuras.py` | Gera `demo_pick_place.gif`, `simulacao_pick_place.png` e `metricas_ik.png` a partir do módulo real `kinematics.py` | `python3 scripts/gerar_figuras.py` |
