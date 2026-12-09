"""Testes unitários de Cinemática Direta e Inversa (rodável com pytest ou python)."""
import math

from pick_place_demo.kinematics import forward_kinematics_chain, solve_ik


def test_waypoints_converge():
    waypoints = [
        ([0.38, 0.00, 0.50], [0.0, -0.15, 1.85, -0.13, 0.0]),
        ([0.50, 0.00, 0.50], [0.0, -0.15, 1.85, -0.13, 0.0]),
        ([0.50, 0.00, 0.68], [0.0, -0.15, 1.55, 0.17, 0.0]),
        ([0.00, 0.50, 0.68], [math.pi / 2.0, -0.15, 1.55, 0.17, 0.0]),
        ([0.00, 0.50, 0.50], [math.pi / 2.0, -0.15, 1.85, -0.13, 0.0]),
        ([0.00, 0.38, 0.50], [math.pi / 2.0, -0.15, 1.85, -0.13, 0.0]),
    ]
    for target, seed in waypoints:
        res = solve_ik(target, q_init=seed)
        assert res.converged, f'IK não convergiu para {target}'
        assert res.position_error < 1e-3, f'Erro alto ({res.position_error} m) para {target}'
        assert res.manipulability > 0.01, f'Perto demais de singularidade em {target}'
        _, origins, _ = forward_kinematics_chain(res.joints)
        assert origins[2][2] > 0.42, 'Cotovelo abaixo do plano das mesas'


if __name__ == '__main__':
    test_waypoints_converge()
    print('Todos os testes de cinemática passaram!')
