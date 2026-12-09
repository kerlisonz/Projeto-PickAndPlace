#!/usr/bin/env python3
"""Gera figuras didáticas da simulação 3D e das métricas da Cinemática Inversa.

Usa diretamente o módulo real `pick_place_demo.kinematics` (mesmas equações de FK,
Jacobiano e IK executadas nos nós ROS 2) para produzir:
  - docs/figuras/simulacao_pick_place.png : 4 fases do Pick-and-Place em 3D (estilo RViz2)
  - docs/figuras/metricas_ik.png          : evolução das juntas e índice de manipulabilidade

Uso (no WSL2 / Ubuntu com matplotlib):
  python3 scripts/gerar_figuras.py
"""
import io
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from PIL import Image

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'pick_place_demo'))

from pick_place_demo.kinematics import (
    GRIPPER_CLOSED,
    GRIPPER_OPEN,
    HOME_JOINTS,
    forward_kinematics_chain,
    manipulability_index,
    solve_ik,
    tcp_position,
)

OUT_DIR = os.path.join(REPO_ROOT, 'docs', 'figuras')
os.makedirs(OUT_DIR, exist_ok=True)

PICK_POS = [0.50, 0.00, 0.50]
PRE_PICK_POS = [0.38, 0.00, 0.50]
LIFT_PICK_POS = [0.50, 0.00, 0.68]
PLACE_POS = [0.00, 0.50, 0.50]
PRE_PLACE_POS = [0.00, 0.50, 0.68]
RETREAT_POS = [0.00, 0.38, 0.50]


def _smoothstep(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return 0.5 - 0.5 * math.cos(math.pi * u)


def _lerp(a, b, s):
    return [(1.0 - s) * a[i] + s * b[i] for i in range(len(a))]


def simulate_full_cycle(rate_hz=25.0):
    """Simula um ciclo completo idêntico ao pick_place_node.py."""
    res_pre_pick = solve_ik(PRE_PICK_POS, q_init=[0.0, -0.15, 1.85, -0.13, 0.0])
    res_pre_place = solve_ik(PRE_PLACE_POS, q_init=[math.pi / 2.0, -0.15, 1.55, 0.17, 0.0])

    segments = [
        ('HOME', 'wait', 0.6, None, None, None, None, None),
        ('APPROACH_PICK', 'joint', 2.0, res_pre_pick.joints, None, None, None, None),
        ('MOVE_TO_PICK', 'cartesian', 1.4, None, PRE_PICK_POS, PICK_POS, None, None),
        ('CLOSE_GRIPPER', 'gripper', 0.8, None, None, None, GRIPPER_CLOSED, True),
        ('LIFT_OBJECT', 'cartesian', 1.4, None, PICK_POS, LIFT_PICK_POS, None, None),
        ('TRANSPORT', 'joint', 2.4, res_pre_place.joints, None, None, None, None),
        ('LOWER_TO_PLACE', 'cartesian', 1.4, None, PRE_PLACE_POS, PLACE_POS, None, None),
        ('OPEN_GRIPPER', 'gripper', 0.8, None, None, None, GRIPPER_OPEN, False),
        ('RETREAT', 'cartesian', 1.2, None, PLACE_POS, RETREAT_POS, None, None),
        ('RETURN_HOME', 'joint', 2.0, list(HOME_JOINTS), None, None, None, None),
    ]

    q = list(HOME_JOINTS)
    grip = GRIPPER_OPEN
    attached = False
    obj_pos = list(PICK_POS)
    t = 0.0
    dt = 1.0 / rate_hz

    history = []
    for phase, mode, dur, q_tgt, p0, p1, g_tgt, att_end in segments:
        q_start = list(q)
        g_start = grip
        steps = max(1, int(round(dur * rate_hz)))
        for k in range(1, steps + 1):
            s = _smoothstep(k / steps)
            ik_err = 0.0
            if mode == 'joint':
                q = _lerp(q_start, q_tgt, s)
            elif mode == 'cartesian':
                p_des = _lerp(p0, p1, s)
                res = solve_ik(p_des, q_init=q)
                q = res.joints
                ik_err = res.position_error * 1000.0
            elif mode == 'gripper':
                grip = (1.0 - s) * g_start + s * g_tgt

            p_tcp = tcp_position(q)
            if attached:
                obj_pos = list(p_tcp)
            t += dt
            history.append({
                't': t,
                'phase': phase,
                'q': list(q),
                'grip': grip,
                'attached': attached,
                'tcp': list(p_tcp),
                'obj': list(obj_pos),
                'manip': manipulability_index(q),
                'ik_err_mm': ik_err,
            })

        if att_end is not None:
            attached = att_end
            if not attached:
                obj_pos = list(PLACE_POS)

    return history


def draw_box(ax, center, size, color, alpha=0.85):
    cx, cy, cz = center
    sx, sy, sz = size[0] / 2.0, size[1] / 2.0, size[2] / 2.0
    verts = [
        [cx - sx, cy - sy, cz - sz], [cx + sx, cy - sy, cz - sz],
        [cx + sx, cy + sy, cz - sz], [cx - sx, cy + sy, cz - sz],
        [cx - sx, cy - sy, cz + sz], [cx + sx, cy - sy, cz + sz],
        [cx + sx, cy + sy, cz + sz], [cx - sx, cy + sy, cz + sz],
    ]
    faces = [
        [verts[0], verts[1], verts[2], verts[3]],
        [verts[4], verts[5], verts[6], verts[7]],
        [verts[0], verts[1], verts[5], verts[4]],
        [verts[2], verts[3], verts[7], verts[6]],
        [verts[1], verts[2], verts[6], verts[5]],
        [verts[4], verts[7], verts[3], verts[0]],
    ]
    poly = Poly3DCollection(faces, facecolors=color, edgecolors='#1c1f24', linewidths=0.7, alpha=alpha)
    ax.add_collection3d(poly)


def draw_cylinder(ax, center, radius, height, color):
    cx, cy, cz = center
    z = np.linspace(cz - height / 2.0, cz + height / 2.0, 12)
    theta = np.linspace(0, 2 * np.pi, 24)
    theta_grid, z_grid = np.meshgrid(theta, z)
    x_grid = cx + radius * np.cos(theta_grid)
    y_grid = cy + radius * np.sin(theta_grid)
    ax.plot_surface(x_grid, y_grid, z_grid, color=color, alpha=0.95, linewidth=0, shade=True)


def draw_robot(ax, q, grip):
    T_tcp, origins, _ = forward_kinematics_chain(q)
    pts = [[0.0, 0.0, 0.0]] + origins + [[T_tcp[0][3], T_tcp[1][3], T_tcp[2][3]]]
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    zs = [p[2] for p in pts]

    # Pedestal + elos
    ax.plot(xs[:2], ys[:2], zs[:2], color='#586069', linewidth=9, solid_capstyle='round')
    ax.plot(xs[1:5], ys[1:5], zs[1:5], color='#e6edf3', linewidth=6.5, solid_capstyle='round')
    ax.plot(xs[4:], ys[4:], zs[4:], color='#8b949e', linewidth=4.5, solid_capstyle='round')

    # Juntas (laranja destaque)
    ax.scatter(xs[1:5], ys[1:5], zs[1:5], color='#eb6b1f', s=65, edgecolors='#111', zorder=10)

    # Dedos da garra paralela
    y_axis = np.array([T_tcp[0][1], T_tcp[1][1], T_tcp[2][1]])
    z_axis = np.array([T_tcp[0][2], T_tcp[1][2], T_tcp[2][2]])
    p_tcp = np.array([T_tcp[0][3], T_tcp[1][3], T_tcp[2][3]])
    p_palm = p_tcp - 0.06 * z_axis
    for sign in (+1.0, -1.0):
        f0 = p_palm + sign * grip * y_axis
        f1 = p_tcp + 0.025 * z_axis + sign * grip * y_axis
        ax.plot([f0[0], f1[0]], [f0[1], f1[1]], [f0[2], f1[2]], color='#2f81f7', linewidth=3.5)
    # Palma ligando os dedos
    p_l = p_palm + grip * y_axis
    p_r = p_palm - grip * y_axis
    ax.plot([p_l[0], p_r[0]], [p_l[1], p_r[1]], [p_l[2], p_r[2]], color='#3c424d', linewidth=4.5)


def generate_3d_panel(history):
    bg = '#22262e'
    fig = plt.figure(figsize=(14, 8.2), facecolor=bg)
    fig.suptitle(
        'Simulação ROS 2 + RViz2 — Pick-and-Place com Cinemática Inversa (5 DOF)',
        color='#f0f6fc', fontsize=15, fontweight='bold', y=0.97
    )

    # Seleciona 4 instantes representativos do ciclo
    def find_frame(target_phase, frac=0.7):
        idxs = [i for i, h in enumerate(history) if h['phase'] == target_phase]
        return idxs[int((len(idxs) - 1) * frac)]

    snapshots = [
        (find_frame('MOVE_TO_PICK', 0.95), '1. Aproximação e Pega (Mesa 1)'),
        (find_frame('LIFT_OBJECT', 0.95), '2. Garra Fechada e Elevação'),
        (find_frame('TRANSPORT', 0.55), '3. Transporte entre Mesas'),
        (find_frame('RETREAT', 0.70), '4. Soltura e Recuo (Mesa 2)'),
    ]

    for panel_idx, (frame_idx, title) in enumerate(snapshots, start=1):
        ax = fig.add_subplot(2, 2, panel_idx, projection='3d', facecolor='#282c34')
        h = history[frame_idx]

        # Mesas 1 e 2
        draw_box(ax, (0.50, 0.00, 0.20), (0.24, 0.40, 0.40), '#9e7042', alpha=0.88)
        draw_box(ax, (0.00, 0.50, 0.20), (0.40, 0.24, 0.40), '#8c7a57', alpha=0.88)

        # Cilindro (azul livre / verde agarrado)
        cyl_color = '#33d966' if h['attached'] else '#2e9ef9'
        draw_cylinder(ax, h['obj'], 0.025, 0.20, cyl_color)

        # Trilha 3D acumulada do TCP
        trail = [step['tcp'] for step in history[:frame_idx + 1]]
        ax.plot(
            [p[0] for p in trail], [p[1] for p in trail], [p[2] for p in trail],
            color='#ffc826', linewidth=1.8, alpha=0.9
        )

        # Braço robótico
        draw_robot(ax, h['q'], h['grip'])

        # Rótulos visíveis acima das mesas
        ax.text(0.50, -0.26, 0.42, 'MESA 1\n(PICK)', color='#f0f6fc', fontsize=8, ha='center', fontweight='bold')
        ax.text(-0.26, 0.50, 0.42, 'MESA 2\n(PLACE)', color='#f0f6fc', fontsize=8, ha='center', fontweight='bold')

        # Estética estilo RViz2
        tcp = h['tcp']
        ax.set_title(
            f"{title}\nFase: {h['phase']}  |  TCP=({tcp[0]:.2f}, {tcp[1]:.2f}, {tcp[2]:.2f}) m",
            color='#f0f6fc', fontsize=10.5, fontweight='bold', pad=4
        )
        ax.set_xlim(-0.20, 0.72)
        ax.set_ylim(-0.20, 0.72)
        ax.set_zlim(0.0, 0.85)
        ax.view_init(elev=25, azim=42)
        ax.set_xlabel('X (m)', color='#8b949e', fontsize=8, labelpad=4)
        ax.set_ylabel('Y (m)', color='#8b949e', fontsize=8, labelpad=4)
        ax.set_zlabel('Z (m)', color='#8b949e', fontsize=8, labelpad=2)
        ax.tick_params(colors='#8b949e', labelsize=7)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.set_facecolor((0.18, 0.20, 0.24, 1.0))
            axis.pane.set_edgecolor('#3b4048')

    plt.tight_layout(rect=[0, 0, 1, 0.93])
    out_path = os.path.join(OUT_DIR, 'simulacao_pick_place.png')
    fig.savefig(out_path, dpi=160, facecolor=bg)
    plt.close(fig)
    print('Gerado:', out_path)


def generate_metrics_chart(history):
    bg = '#1c2026'
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 6.2), sharex=True, facecolor=bg)
    fig.suptitle(
        'Métricas da Cinemática Inversa (Damped Least Squares) ao Longo do Ciclo',
        color='#f0f6fc', fontsize=13.5, fontweight='bold', y=0.97
    )

    ts = [h['t'] for h in history]
    colors = ['#58a6ff', '#f78166', '#3fb950', '#d2a8ff', '#ffa657']
    labels = ['joint1 (Base)', 'joint2 (Ombro)', 'joint3 (Cotovelo)', 'joint4 (Punho Pitch)', 'joint5 (Punho Roll)']

    ax1.set_facecolor('#242933')
    for j in range(5):
        vals = [math.degrees(h['q'][j]) for h in history]
        ax1.plot(ts, vals, label=labels[j], color=colors[j], linewidth=2.0)
    ax1.set_ylim(-68, 170)
    ax1.set_ylabel('Ângulo das juntas (°)', color='#e6edf3', fontsize=10)
    ax1.grid(True, color='#363d4a', linestyle='--', alpha=0.6)
    ax1.legend(
        loc='lower center', bbox_to_anchor=(0.5, 1.02), ncol=5, fontsize=8.5,
        facecolor='#1c2026', edgecolor='#363d4a', labelcolor='#e6edf3'
    )
    ax1.tick_params(colors='#c9d1d9')

    ax2.set_facecolor('#242933')
    manips = [h['manip'] for h in history]
    ax2.plot(ts, manips, color='#ffd452', linewidth=2.2, label='Manipulabilidade de Yoshikawa  w = √det(Jv·Jvᵀ)')
    ax2.fill_between(ts, 0, manips, color='#ffd452', alpha=0.16)
    ax2.axhline(0.01, color='#f85149', linestyle=':', linewidth=1.3, label='Zona crítica de singularidade (w → 0)')
    ax2.set_ylabel('Manipulabilidade (w)', color='#e6edf3', fontsize=10)
    ax2.set_xlabel('Tempo do ciclo (s)', color='#e6edf3', fontsize=10)
    ax2.grid(True, color='#363d4a', linestyle='--', alpha=0.6)
    ax2.legend(loc='lower right', fontsize=8.5, facecolor='#1c2026', edgecolor='#363d4a', labelcolor='#e6edf3')
    ax2.tick_params(colors='#c9d1d9')

    # Marcações de mudança de fase
    prev_phase = None
    for h in history:
        if h['phase'] != prev_phase and h['phase'] in ('APPROACH_PICK', 'CLOSE_GRIPPER', 'TRANSPORT', 'OPEN_GRIPPER', 'RETURN_HOME'):
            for ax in (ax1, ax2):
                ax.axvline(h['t'], color='#8b949e', linestyle='--', alpha=0.45, linewidth=1.0)
            ax1.text(h['t'] + 0.08, 152, h['phase'], color='#ffd452', fontsize=7.8, fontweight='bold')
            prev_phase = h['phase']

    plt.tight_layout(rect=[0, 0, 1, 0.91])
    out_path = os.path.join(OUT_DIR, 'metricas_ik.png')
    fig.savefig(out_path, dpi=160, facecolor=bg)
    plt.close(fig)
    print('Gerado:', out_path)


def generate_gif(history):
    """Gera GIF animado do ciclo completo (estilo RViz2) para o README do GitHub."""
    bg = '#22262e'
    # Subamostra para ~12 fps (ciclo de ~14 s -> ~140 frames, fluido e leve para GitHub)
    step_stride = 2
    indices = list(range(0, len(history), step_stride))
    if indices[-1] != len(history) - 1:
        indices.append(len(history) - 1)

    frames = []
    fig = plt.figure(figsize=(8.0, 5.2), dpi=100, facecolor=bg)
    ax = fig.add_subplot(111, projection='3d', facecolor='#282c34')

    for frame_idx in indices:
        ax.cla()
        ax.set_facecolor('#282c34')
        h = history[frame_idx]

        # Mesas 1 e 2
        draw_box(ax, (0.50, 0.00, 0.20), (0.24, 0.40, 0.40), '#9e7042', alpha=0.88)
        draw_box(ax, (0.00, 0.50, 0.20), (0.40, 0.24, 0.40), '#8c7a57', alpha=0.88)

        # Cilindro (azul livre / verde agarrado)
        cyl_color = '#33d966' if h['attached'] else '#2e9ef9'
        draw_cylinder(ax, h['obj'], 0.025, 0.20, cyl_color)

        # Trilha 3D acumulada do TCP
        trail = [step['tcp'] for step in history[:frame_idx + 1]]
        ax.plot(
            [p[0] for p in trail], [p[1] for p in trail], [p[2] for p in trail],
            color='#ffc826', linewidth=2.2, alpha=0.92
        )

        # Braço robótico
        draw_robot(ax, h['q'], h['grip'])

        # Rótulos das mesas
        ax.text(0.50, -0.26, 0.42, 'MESA 1\n(PICK)', color='#f0f6fc', fontsize=8.5, ha='center', fontweight='bold')
        ax.text(-0.26, 0.50, 0.42, 'MESA 2\n(PLACE)', color='#f0f6fc', fontsize=8.5, ha='center', fontweight='bold')

        tcp = h['tcp']
        q_deg = [math.degrees(v) for v in h['q']]
        ax.set_title(
            f"ROS 2 Pick-and-Place (Cinemática Inversa)  —  Fase: {h['phase']}\n"
            f"TCP=({tcp[0]:.2f}, {tcp[1]:.2f}, {tcp[2]:.2f}) m  |  "
            f"Juntas=[{q_deg[0]:+.0f}°, {q_deg[1]:+.0f}°, {q_deg[2]:+.0f}°, {q_deg[3]:+.0f}°, {q_deg[4]:+.0f}°]  |  "
            f"w={h['manip']:.3f}",
            color='#f0f6fc', fontsize=9.8, fontweight='bold', pad=8
        )
        ax.set_xlim(-0.22, 0.72)
        ax.set_ylim(-0.22, 0.72)
        ax.set_zlim(0.0, 0.86)
        ax.view_init(elev=25, azim=42)
        ax.set_xlabel('X (m)', color='#8b949e', fontsize=8.5, labelpad=4)
        ax.set_ylabel('Y (m)', color='#8b949e', fontsize=8.5, labelpad=4)
        ax.set_zlabel('Z (m)', color='#8b949e', fontsize=8.5, labelpad=3)
        ax.tick_params(colors='#8b949e', labelsize=7.5)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.set_facecolor((0.18, 0.20, 0.24, 1.0))
            axis.pane.set_edgecolor('#3b4048')

        fig.subplots_adjust(left=0.02, right=0.98, bottom=0.05, top=0.86)
        buf = io.BytesIO()
        fig.savefig(buf, format='png', dpi=100, facecolor=bg)
        buf.seek(0)
        img = Image.open(buf).convert('RGB').quantize(colors=96)
        frames.append(img)
        buf.close()

    plt.close(fig)

    out_path = os.path.join(OUT_DIR, 'demo_pick_place.gif')
    # Duração por frame (~80 ms = 12.5 fps; último frame pausa um pouco mais)
    durations = [80] * len(frames)
    durations[-1] = 600
    frames[0].save(
        out_path,
        save_all=True,
        append_images=frames[1:],
        duration=durations,
        loop=0,
        optimize=True,
    )
    size_kb = os.path.getsize(out_path) / 1024.0
    print(f'Gerado: {out_path} ({len(frames)} frames, {size_kb:.1f} KB)')


if __name__ == '__main__':
    hist = simulate_full_cycle()
    generate_3d_panel(hist)
    generate_metrics_chart(hist)
    generate_gif(hist)
