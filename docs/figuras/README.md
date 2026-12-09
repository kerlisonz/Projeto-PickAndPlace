# Figuras e Evidências da Simulação

| Arquivo | O que mostra |
|---|---|
| `demo_pick_place.gif` | Animação em loop do ciclo completo de Pick-and-Place em 3D (usado no topo do `README.md`) |
| `simulacao_pick_place.png` | Painel estático com 4 etapas do ciclo em 3D (ideal para os slides) |
| `metricas_ik.png` | Evolução dos ângulos das 5 juntas e índice de manipulabilidade de Yoshikawa ao longo do ciclo |
| `rviz2_demo.png` *(opcional)* | Print da janela do **RViz2** rodando ao vivo (`Win + Shift + S` ao executar `./scripts/rodar_demo.sh`) |
| `rqt_graph.png` *(opcional)* | Print do `rqt_graph` capturado ao vivo para colocar nos slides |

Para regerar os gráficos automáticos a partir do código:
```bash
python3 scripts/gerar_figuras.py
```
