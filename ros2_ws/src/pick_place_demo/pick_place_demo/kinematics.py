"""Cinemática Direta (FK), Jacobiano Geométrico e Cinemática Inversa (IK).

Implementação didática em Python puro (apenas biblioteca padrão `math`, sem
dependências externas) para o braço articulado de 5 DOF + garra definido em
urdf/pick_place_arm.urdf.

Algoritmo de Cinemática Inversa:
    Mínimos Quadrados Amortecidos (Damped Least Squares / Levenberg-Marquardt):
        dq = J^T (J J^T + lambda^2 I)^(-1) e

    O termo de amortecimento (lambda) evita instabilidade numérica perto de
    singularidades cinemáticas, onde o Jacobiano perde posto.
"""
from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

# Dimensões dos elos (idênticas ao urdf/pick_place_arm.urdf)
L_BASE = 0.10      # base_link -> joint1
L_SHOULDER = 0.30  # joint1 -> joint2 (altura do ombro = 0.40 m)
L_UPPER = 0.35     # joint2 -> joint3 (braço)
L_FOREARM = 0.30   # joint3 -> joint4 (antebraço)
L_WRIST = 0.08     # joint4 -> joint5
L_TCP = 0.12       # joint5 -> tcp_link (meio dos dedos da garra)

ARM_JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
GRIPPER_JOINT_NAMES = ['gripper_left_joint', 'gripper_right_joint']
ALL_JOINT_NAMES = ARM_JOINT_NAMES + GRIPPER_JOINT_NAMES

JOINT_LOWER = [-math.pi, -1.8, -2.65, -2.4, -math.pi]
JOINT_UPPER = [math.pi, 1.8, 2.65, 2.4, math.pi]

GRIPPER_OPEN = 0.046    # abertura dos dedos (m)
GRIPPER_CLOSED = 0.021  # fechamento em torno do cilindro de raio 0.02 m

# Pose inicial (elbow-up) usada como semente para evitar colisão com as mesas
HOME_JOINTS = [0.40, -0.15, 1.55, 0.17, 0.0]


@dataclass
class IKResult:
    """Resultado da resolução de Cinemática Inversa."""
    joints: List[float]
    converged: bool
    position_error: float
    orientation_error: float
    iterations: int
    manipulability: float


# --- Utilitários de álgebra linear (Python puro, zero dependências externas) ---

def _mat_mul(A: List[List[float]], B: List[List[float]]) -> List[List[float]]:
    rows = len(A)
    cols = len(B[0])
    inner = len(B)
    return [
        [sum(A[i][k] * B[k][j] for k in range(inner)) for j in range(cols)]
        for i in range(rows)
    ]


def _mat_transpose(A: List[List[float]]) -> List[List[float]]:
    return [[A[r][c] for r in range(len(A))] for c in range(len(A[0]))]


def _mat_vec(A: List[List[float]], v: Sequence[float]) -> List[float]:
    return [sum(row[k] * v[k] for k in range(len(v))) for row in A]


def _cross3(a: Sequence[float], b: Sequence[float]) -> List[float]:
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def _det3(M: List[List[float]]) -> float:
    return (
        M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1])
        - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0])
        + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0])
    )


def _solve_linear(A: List[List[float]], b: Sequence[float]) -> List[float]:
    """Resolve A x = b por eliminação de Gauss com pivoteamento parcial."""
    n = len(b)
    M = [row[:] + [float(b[i])] for i, row in enumerate(A)]

    for col in range(n):
        pivot_row = max(range(col, n), key=lambda r: abs(M[r][col]))
        M[col], M[pivot_row] = M[pivot_row], M[col]
        pivot = M[col][col]
        if abs(pivot) < 1e-12:
            continue
        for r in range(col + 1, n):
            factor = M[r][col] / pivot
            for c in range(col, n + 1):
                M[r][c] -= factor * M[col][c]

    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        pivot = M[r][r]
        if abs(pivot) < 1e-12:
            x[r] = 0.0
        else:
            x[r] = (M[r][n] - sum(M[r][c] * x[c] for c in range(r + 1, n))) / pivot
    return x


def _clip(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


def _trans_z(d: float) -> List[List[float]]:
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, d],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rot_z(theta: float) -> List[List[float]]:
    c, s = math.cos(theta), math.sin(theta)
    return [
        [c, -s, 0.0, 0.0],
        [s,  c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rot_y(theta: float) -> List[List[float]]:
    c, s = math.cos(theta), math.sin(theta)
    return [
        [ c, 0.0, s, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [-s, 0.0, c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


# --- Cinemática Direta, Jacobiano e Cinemática Inversa ---

def forward_kinematics_chain(
    q: Sequence[float],
) -> Tuple[List[List[float]], List[List[float]], List[List[float]]]:
    """Calcula a matriz homogênea 4x4 do TCP e as origens/eixos de cada junta.

    Retorna:
        T_tcp: matriz 4x4 da pose do efetuador no frame base_link.
        joint_origins: lista de 5 vetores 3D com a posição de cada junta.
        joint_axes: lista de 5 vetores unitários 3D com o eixo de rotação de cada junta.
    """
    q1, q2, q3, q4, q5 = [float(v) for v in q]

    transforms = [
        (_trans_z(L_BASE), 'z', q1),
        (_trans_z(L_SHOULDER), 'y', q2),
        (_trans_z(L_UPPER), 'y', q3),
        (_trans_z(L_FOREARM), 'y', q4),
        (_trans_z(L_WRIST), 'z', q5),
    ]

    T = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    joint_origins: List[List[float]] = []
    joint_axes: List[List[float]] = []

    for T_offset, axis_name, angle in transforms:
        T = _mat_mul(T, T_offset)
        joint_origins.append([T[0][3], T[1][3], T[2][3]])
        col = 2 if axis_name == 'z' else 1
        joint_axes.append([T[0][col], T[1][col], T[2][col]])
        T = _mat_mul(T, _rot_z(angle) if axis_name == 'z' else _rot_y(angle))

    T_tcp = _mat_mul(T, _trans_z(L_TCP))
    return T_tcp, joint_origins, joint_axes


def forward_kinematics(q: Sequence[float]) -> List[List[float]]:
    """Retorna a matriz homogênea 4x4 da pose do TCP para o vetor de juntas q."""
    T_tcp, _, _ = forward_kinematics_chain(q)
    return T_tcp


def tcp_position(q: Sequence[float]) -> List[float]:
    """Retorna apenas a posição [x, y, z] do TCP no frame base_link."""
    T = forward_kinematics(q)
    return [T[0][3], T[1][3], T[2][3]]


def rotation_matrix_to_quaternion(T: List[List[float]]) -> Tuple[float, float, float, float]:
    """Converte a submatriz de rotação 3x3 de T em quatérnio (x, y, z, w)."""
    r00, r01, r02 = T[0][0], T[0][1], T[0][2]
    r10, r11, r12 = T[1][0], T[1][1], T[1][2]
    r20, r21, r22 = T[2][0], T[2][1], T[2][2]

    trace = r00 + r11 + r22
    if trace > 0.0:
        s = 0.5 / math.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (r21 - r12) * s
        y = (r02 - r20) * s
        z = (r10 - r01) * s
    elif r00 > r11 and r00 > r22:
        s = 2.0 * math.sqrt(1.0 + r00 - r11 - r22)
        w = (r21 - r12) / s
        x = 0.25 * s
        y = (r01 + r10) / s
        z = (r02 + r20) / s
    elif r11 > r22:
        s = 2.0 * math.sqrt(1.0 + r11 - r00 - r22)
        w = (r02 - r20) / s
        x = (r01 + r10) / s
        y = 0.25 * s
        z = (r12 + r21) / s
    else:
        s = 2.0 * math.sqrt(1.0 + r22 - r00 - r11)
        w = (r10 - r01) / s
        x = (r02 + r20) / s
        y = (r12 + r21) / s
        z = 0.25 * s
    return (float(x), float(y), float(z), float(w))


def compute_position_jacobian(q: Sequence[float]) -> List[List[float]]:
    """Calcula o Jacobiano geométrico de posição linear J_v (3x5).

    Para cada junta de revolução i:
        J_v[:, i] = z_i x (p_tcp - p_i)
    """
    T_tcp, origins, axes = forward_kinematics_chain(q)
    p_tcp = [T_tcp[0][3], T_tcp[1][3], T_tcp[2][3]]
    J_v = [[0.0] * 5 for _ in range(3)]
    for i in range(5):
        diff = [p_tcp[k] - origins[i][k] for k in range(3)]
        col = _cross3(axes[i], diff)
        J_v[0][i], J_v[1][i], J_v[2][i] = col[0], col[1], col[2]
    return J_v


def manipulability_index(q: Sequence[float]) -> float:
    """Índice de manipulabilidade de Yoshikawa: w = sqrt(det(J_v * J_v^T)).

    Valores próximos de 0 indicam proximidade de singularidade cinemática.
    """
    J_v = compute_position_jacobian(q)
    JJt = _mat_mul(J_v, _mat_transpose(J_v))
    return math.sqrt(max(0.0, _det3(JJt)))


def solve_ik(
    target_pos: Sequence[float],
    target_pitch: float = math.pi / 2.0,
    target_roll: float = 0.0,
    q_init: Optional[Sequence[float]] = None,
    damping: float = 0.04,
    max_iters: int = 150,
    pos_tol: float = 1e-4,
    ori_tol: float = 1e-3,
    step_scale: float = 0.7,
) -> IKResult:
    """Resolve a Cinemática Inversa por Mínimos Quadrados Amortecidos (DLS).

    Parâmetros:
        target_pos: vetor [x, y, z] desejado para o TCP em base_link (metros).
        target_pitch: inclinação desejada da ferramenta (pi/2 = garra horizontal).
        target_roll: rotação desejada do punho em torno do eixo da ferramenta (rad).
        q_init: chute inicial das 5 juntas (se None, calcula semente elbow-up).
        damping: fator lambda de amortecimento contra singularidades.
    """
    tx, ty, tz = float(target_pos[0]), float(target_pos[1]), float(target_pos[2])

    if q_init is None:
        yaw_seed = math.atan2(ty, tx)
        q = [yaw_seed, -0.15, 1.80, target_pitch - 1.65, target_roll]
    else:
        q = [float(v) for v in q_init]

    q = [_clip(q[i], JOINT_LOWER[i], JOINT_UPPER[i]) for i in range(5)]

    w_pitch = 0.35
    w_roll = 0.35
    lam2 = damping * damping

    converged = False
    pos_err = float('inf')
    ori_err = float('inf')
    iterations = 0

    for it in range(1, max_iters + 1):
        iterations = it
        p_curr = tcp_position(q)

        ex, ey, ez = tx - p_curr[0], ty - p_curr[1], tz - p_curr[2]
        e_pitch = target_pitch - (q[1] + q[2] + q[3])
        e_roll = target_roll - q[4]

        pos_err = math.sqrt(ex * ex + ey * ey + ez * ez)
        ori_err = abs(e_pitch) + abs(e_roll)

        if pos_err < pos_tol and ori_err < ori_tol:
            converged = True
            break

        # Vetor de erro da tarefa (5D: x, y, z, pitch, roll)
        e = [ex, ey, ez, w_pitch * e_pitch, w_roll * e_roll]

        # Jacobiano completo da tarefa (5x5)
        J_v = compute_position_jacobian(q)
        J = [
            J_v[0],
            J_v[1],
            J_v[2],
            [0.0, w_pitch, w_pitch, w_pitch, 0.0],
            [0.0, 0.0, 0.0, 0.0, w_roll],
        ]
        Jt = _mat_transpose(J)

        # Atualização Damped Least Squares: dq = J^T (J J^T + lambda^2 I)^(-1) e
        A = _mat_mul(J, Jt)
        for i in range(5):
            A[i][i] += lam2
        y_sol = _solve_linear(A, e)
        dq = _mat_vec(Jt, y_sol)

        # Limita passo máximo por iteração para estabilidade
        max_step = max(abs(v) for v in dq)
        if max_step > 0.25:
            scale = 0.25 / max_step
            dq = [v * scale for v in dq]

        q = [_clip(q[i] + step_scale * dq[i], JOINT_LOWER[i], JOINT_UPPER[i]) for i in range(5)]

    return IKResult(
        joints=q,
        converged=converged,
        position_error=pos_err,
        orientation_error=ori_err,
        iterations=iterations,
        manipulability=manipulability_index(q),
    )
