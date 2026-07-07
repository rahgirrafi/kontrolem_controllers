#!/usr/bin/env python3
"""Generate the checked-in test artifacts from the Kontrol'Em design pipeline.

Runs the REAL parent-repo code (urdf_state_space linearization +
state_space_control synthesis + state_space_setup_assistant exporter) on the
cart–double-inverted-pendulum and writes, into ``test/artifacts/``:

- ``<name>_ros2_control.yaml``  — the runtime artifacts the C++ loaders read
- ``lqr_with_validity_ros2_control.yaml`` — LQR artifact + the optional
  ``validity_region`` field (exercises the loader's optional-field path)
- ``equivalence_<name>.yaml``   — reference input/output cases computed in
  Python, asserted against the C++ cores by ``test_equivalence.cpp``

Regenerate with:

    python3 scripts/generate_test_artifacts.py [--kontrolem-src /path/to/kontrolem/packages]

The C++ tests carry no Python dependency — they read only the YAML written
here. Commit the regenerated files together with any change that affects
them.
"""

import argparse
import pathlib
import sys

import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE.parent / 'test' / 'artifacts'

# Weights: cart position and both pendulum angles matter most.
LQR_Q = [1.0, 10.0, 10.0, 1.0, 1.0, 1.0]
LQR_R = 0.1
LQG_NOISE = {'W': 1e-3, 'V': 1e-4}
# URDF <damping> values (pinocchio does not read them from the URDF).
JOINT_DAMPING = {'cart_joint': 1.0, 'joint1': 0.05, 'joint2': 0.02}
# Underactuated cart-double-inverted-pendulum: only the cart is driven; both
# pendulum joints are passive. The single cart force must balance the whole
# two-link pole (the classic underactuated benchmark).
ACTUATED = ['cart_joint']
# Every joint carries an encoder (all three export position/velocity state
# interfaces in the URDF), so the dynamic compensators (LQG/H-inf) measure all
# joint positions even though only the cart is actuated — the natural, well-
# conditioned choice now that "actuated" no longer equals "measured".
MEASURED = ['cart_joint', 'joint1', 'joint2']
DT = 0.01           # equivalence-trace rate: 100 Hz
N_STEPS = 50
N_LQR_CASES = 8
VALIDITY_REGION = {'cart_joint': 0.5, 'joint1': 0.3, 'joint2': 0.3}
SEED = 20260704


def tustin(A, B, C, D, dt):
    """scipy cont2discrete(method='bilinear'), spelled out to match the
    C++ DynamicCompensatorCore formula for the docs."""
    from scipy.signal import cont2discrete
    Ad, Bd, Cd, Dd, _ = cont2discrete((A, B, C, D), dt, method='bilinear')
    return Ad, Bd, Cd, Dd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--kontrolem-src', type=pathlib.Path,
                    default=HERE.parents[2],
                    help='the kontrolem monorepo packages/ directory')
    args = ap.parse_args()

    pkgs = args.kontrolem_src
    for pkg in ('urdf_state_space', 'state_space_control',
                'state_space_setup_assistant'):
        sys.path.insert(0, str(pkgs / pkg))

    from urdf_state_space import build_state_space
    from state_space_control.base import Plant, make_controller
    from state_space_setup_assistant.ros2_control_export import (
        ros2_control_yaml_dict)

    urdf = pkgs / 'kontrolem_example_robots' / 'urdf' / \
        'cart_double_inverted_pendulum.urdf'
    model = build_state_space(
        str(urdf),
        q_eq=np.zeros(3),
        actuated_joints=ACTUATED,
        output_joints=MEASURED,
        joint_damping=JOINT_DAMPING,
    )
    print(model.summary())
    plant = Plant.from_model(model)

    OUT.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(SEED)
    generated = []

    def export(result):
        assert result.is_stable(), \
            f'{result.name}: closed loop unstable, refusing to export'
        cfg = ros2_control_yaml_dict(model, result)
        path = OUT / f'{result.name}_ros2_control.yaml'
        path.write_text(yaml.safe_dump(cfg, sort_keys=False))
        generated.append(path.name)
        return cfg

    # ---- LQR ------------------------------------------------------------
    lqr = make_controller('lqr', Q=LQR_Q, R=LQR_R).design(plant)
    export(lqr)

    with_validity = ros2_control_yaml_dict(model, lqr)
    with_validity['validity_region'] = VALIDITY_REGION
    (OUT / 'lqr_with_validity_ros2_control.yaml').write_text(
        yaml.safe_dump(with_validity, sort_keys=False))
    generated.append('lqr_with_validity_ros2_control.yaml')

    u_eq = np.asarray(model.u_eq, float)
    K = np.asarray(lqr.K, float)
    cases = []
    for _ in range(N_LQR_CASES):
        x = rng.normal(scale=0.1, size=2 * len(model.joint_names))
        cases.append({'x': x.tolist(), 'u': (u_eq - K @ x).tolist()})
    (OUT / 'equivalence_lqr.yaml').write_text(yaml.safe_dump(
        {'artifact': 'lqr_ros2_control.yaml', 'cases': cases},
        sort_keys=False))
    generated.append('equivalence_lqr.yaml')

    # ---- dynamic compensators (LQG, H-infinity) -------------------------
    def export_dynamic(result):
        cfg = export(result)
        k = result.controller
        Ad, Bd, Cd, Dd = tustin(k.A, k.B, k.C, k.D, DT)
        p = k.B.shape[1]
        y = rng.normal(scale=0.05, size=(N_STEPS, p))
        xi = np.zeros(k.A.shape[0])
        u = np.zeros((N_STEPS, k.C.shape[0]))
        for t in range(N_STEPS):
            u[t] = u_eq + Cd @ xi + Dd @ y[t]
            xi = Ad @ xi + Bd @ y[t]
        (OUT / f'equivalence_{result.name}.yaml').write_text(yaml.safe_dump(
            {'artifact': f'{result.name}_ros2_control.yaml', 'dt': DT,
             'y': y.tolist(), 'u': u.tolist()}, sort_keys=False))
        generated.append(f'equivalence_{result.name}.yaml')
        return cfg

    lqg = make_controller('lqg', Q=LQR_Q, R=LQR_R, **LQG_NOISE).design(plant)
    export_dynamic(lqg)

    # ---- H-infinity ------------------------------------------------------
    # hinf_mixsyn's standard augmentation is singular at w=0 (the cart
    # translation mode puts a plant pole at the origin), so use the parent's
    # general 'hinf' design with a regularized S/KS generalized plant:
    #   w = [d (input disturbance), n (measurement noise)]
    #   z = [W1 * positions, W2 * u],  y_meas = -(C x) + EPS_N * n
    # Velocity outputs are included in y: with position-only measurements the
    # coupled H-inf Riccatis are too ill-conditioned for slycot on this plant.
    # C2 = -C matches the u = K(-y) sign convention the parent's HInf design
    # assumes when it flips the controller sign for storage.
    hinf_model = build_state_space(
        str(urdf),
        q_eq=np.zeros(3),
        actuated_joints=ACTUATED,
        output_joints=MEASURED,
        joint_damping=JOINT_DAMPING,
        velocity_outputs=True,
    )
    hp = Plant.from_model(hinf_model)
    n, m, p = hp.n_states, hp.n_inputs, hp.n_outputs
    W1, W2, EPS_D, EPS_N = 2.0, 0.1, 1.0, 0.05
    nz1 = 3  # penalize the three measured positions
    A_aug = hp.A
    B_aug = np.hstack([EPS_D * hp.B, np.zeros((n, p)), hp.B])
    C_aug = np.vstack([W1 * hp.C[:nz1], np.zeros((m, n)), -hp.C])
    D_aug = np.block([
        [np.zeros((nz1, m + p)), np.zeros((nz1, m))],
        [np.zeros((m, m + p)), W2 * np.eye(m)],
        [np.zeros((p, m)), EPS_N * np.eye(p), np.zeros((p, m))],
    ])
    # gamma backed off from the ~2.3 optimum: the gamma-optimal central
    # controller has ~1e9 rad/s modes no 100 Hz loop can realize; at
    # gamma=10 the controller bandwidth is ~124 rad/s and the discrete
    # (Tustin @ 100 Hz) closed loop is verifiably stable.
    hinf = make_controller(
        'hinf', A=A_aug, B=B_aug, C=C_aug, D=D_aug,
        n_meas=p, n_ctrl=m, gamma=10.0).design(hp)

    def export_dynamic_for(result, mdl):
        assert result.is_stable(), \
            f'{result.name}: closed loop unstable, refusing to export'
        cfg = ros2_control_yaml_dict(mdl, result)
        path = OUT / f'{result.name}_ros2_control.yaml'
        path.write_text(yaml.safe_dump(cfg, sort_keys=False))
        generated.append(path.name)
        k = result.controller
        Ad, Bd, Cd, Dd = tustin(k.A, k.B, k.C, k.D, DT)
        py = k.B.shape[1]
        y = rng.normal(scale=0.05, size=(N_STEPS, py))
        xi = np.zeros(k.A.shape[0])
        u = np.zeros((N_STEPS, k.C.shape[0]))
        for t in range(N_STEPS):
            u[t] = np.asarray(mdl.u_eq, float) + Cd @ xi + Dd @ y[t]
            xi = Ad @ xi + Bd @ y[t]
        (OUT / f'equivalence_{result.name}.yaml').write_text(yaml.safe_dump(
            {'artifact': f'{result.name}_ros2_control.yaml', 'dt': DT,
             'y': y.tolist(), 'u': u.tolist()}, sort_keys=False))
        generated.append(f'equivalence_{result.name}.yaml')

    export_dynamic_for(hinf, hinf_model)

    print('\ngenerated in', OUT)
    for name in generated:
        print(' -', name)


if __name__ == '__main__':
    main()
