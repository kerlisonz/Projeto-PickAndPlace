"""Testes unitários de Cinemática Direta e Inversa (rodável com pytest ou python)."""
from pick_place_demo.kinematics import (
    LIFT_PICK_POS,
    PICK_POS,
    PLACE_POS,
    PRE_PICK_POS,
    PRE_PLACE_POS,
    RETREAT_POS,
    SEED_TABLE1,
    SEED_TABLE2,
    forward_kinematics_chain,
    solve_ik,
)


def test_waypoints_converge():
    waypoints = [
        (PRE_PICK_POS, SEED_TABLE1),
        (PICK_POS, SEED_TABLE1),
        (LIFT_PICK_POS, SEED_TABLE1),
        (PRE_PLACE_POS, SEED_TABLE2),
        (PLACE_POS, SEED_TABLE2),
        (RETREAT_POS, SEED_TABLE2),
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
