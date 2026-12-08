"""Reproduce flight-stack yaw audit algebra; no ROS, firmware or flight simulation.

Source: andrealaffly/ACSL-flightstack-winged,
commit 8fabec381e4d7c99f294abab89f065e5fe0cb8ee.
Run: python3 verify_yaw_initialization.py [--repo PATH]
Requires NumPy and SciPy. --repo checks the source/gain fixtures against a checkout.
Outputs JSON to stdout. Assertions test physical invariants and counterexamples.
"""
import argparse
import json
import subprocess
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

SHA = '8fabec381e4d7c99f294abab89f065e5fe0cb8ee'
KA = np.array([2., 2.4, 3.5])
KP = np.diag([62., 62., 10.])
J = np.array([[.00677586, .00000121, .00000914],
              [.00000121, .00639639, .00000215],
              [.00000914, .00000215, .01061757]])
E3 = np.array([0., 0., 1.])

def rz(angle):
    return Rotation.from_euler('z', angle).as_matrix()

def rpy_matrix(roll, pitch, yaw):
    # Extrinsic xyz equals Rz(yaw) Ry(pitch) Rx(roll).
    return Rotation.from_euler('xyz', [roll, pitch, yaw]).as_matrix()

def source_euler(R):
    # Same DCM-to-Euler branches as read_pix.cpp:116-132.
    pitch = np.arcsin(-np.clip(R[2, 0], -1., 1.))
    if abs(pitch - np.pi/2) < 1.e-3:
        roll, yaw = 0., np.arctan2(R[1, 2], R[0, 2])
    elif abs(pitch + np.pi/2) < 1.e-3:
        roll, yaw = 0., np.arctan2(-R[1, 2], -R[0, 2])
    else:
        roll, yaw = np.arctan2(R[2, 1], R[2, 2]), np.arctan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw])

def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])

def xi(R, Rd=np.eye(3)):
    # MRAC_GEOMETRIC_TD.cpp:550-561 with the checked-in unequal weights.
    basis = np.eye(3)
    return sum(np.cross(KA[i]*basis[:, i], Rd.T @ R @ basis[:, i]) for i in range(3))

def check_checkout(root):
    sha = subprocess.check_output(['git', '-C', str(root), 'rev-parse', 'HEAD'], text=True).strip()
    assert sha == SHA, (sha, SHA)
    source = (root/'src/acsl_flight/src/read_pix/read_pix.cpp').read_text()
    assert source.count('zeroed_quaternion = quaternion_pix*stateMachine.corrections.yaw_quaternion.inverse();') == 2
    source = (root/'src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp').read_text()
    assert 'cim.Xi_e = a1e1.cross(r1) + a2e2.cross(r2) + a3e3.cross(r3);' in source
    assert 'fft = inertia_matrix_q * ( cim.omega.cross(inertia_matrix_q * cim.omega) - cim.alpha_d );' in source
    gains = json.loads((root/'src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json').read_text())['ROTATIONAL']
    for key, fixture in [('Ka_rotational', KA[:, None]), ('KP_rotational', KP)]:
        np.testing.assert_allclose(np.array(gains[key]['matrix'])*gains[key]['scaling_coef'], fixture)

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--repo', type=Path)
    args = parser.parse_args()
    if args.repo:
        check_checkout(args.repo)
    result = {'commit': SHA, 'scope': 'algebraic reproductions, not compiled controller or flight validation'}
    rows = []
    for yaw_deg in [0, 30, 60, 90, 120, 180]:
        psi = np.deg2rad(yaw_deg)
        R = rpy_matrix(np.deg2rad(10), 0., psi)
        Q = rz(-psi)
        wrong, correct = R@Q, Q@R
        # Isolate proportional torque: zero rates, level hover reference,
        # and zero adaptive contribution. Not a full MRAC simulation.
        wrong_tau, correct_tau = -J@KP@xi(wrong), -J@KP@xi(correct)
        rows.append({'initial_heading_deg': yaw_deg,
                     'physical_rpy_deg': [10., 0., float(yaw_deg)],
                     'current_corrected_rpy_deg': np.rad2deg(source_euler(wrong)).tolist(),
                     'remedy_corrected_rpy_deg': np.rad2deg(source_euler(correct)).tolist(),
                     'current_MRAC_proportional_torque_Nm': wrong_tau.tolist(),
                     'remedy_MRAC_proportional_torque_Nm': correct_tau.tolist()})
        np.testing.assert_allclose(source_euler(correct), [np.deg2rad(10), 0, 0], atol=1e-12)
        np.testing.assert_allclose(wrong@E3, R@E3, atol=1e-12)
        if yaw_deg == 180:
            assert wrong_tau[0] > 0 and correct_tau[0] < 0
    result['roll_counterexamples'] = rows

    R = rpy_matrix(*np.deg2rad([20, 10, 70]))
    wrong = R@rz(-np.deg2rad(70))
    wrong_euler = source_euler(wrong)
    result['nonlevel_capture'] = {'physical_rpy_deg': [20, 10, 70],
        'quaternion_implied_rpy_deg': np.rad2deg(wrong_euler).tolist(),
        'published_acquisition_euler_deg': np.rad2deg([wrong_euler[0], wrong_euler[1], 0.]).tolist()}
    assert abs(wrong_euler[2]) > np.deg2rad(.1)

    rng = np.random.default_rng(20261207)
    maxima = dict(body_velocity_error=0., gravity_error=0., kinematics_error=0., quaternion_matrix_error=0.)
    old_max = 0.
    for _ in range(1000):
        R = Rotation.random(random_state=rng).as_matrix()
        Q = rz(rng.uniform(-np.pi, np.pi))
        v, omega = rng.normal(size=3), rng.normal(size=3)
        Rc, vc = Q@R, Q@v
        maxima['body_velocity_error'] = max(maxima['body_velocity_error'], float(np.linalg.norm(Rc.T@vc - R.T@v)))
        maxima['gravity_error'] = max(maxima['gravity_error'], float(np.linalg.norm(Q@E3-E3)))
        maxima['kinematics_error'] = max(maxima['kinematics_error'], float(np.linalg.norm(Q@(R@skew(omega)) - Rc@skew(omega))))
        qr, qq = Rotation.from_matrix(R), Rotation.from_matrix(Q)
        maxima['quaternion_matrix_error'] = max(maxima['quaternion_matrix_error'], float(np.linalg.norm((qq*qr).as_matrix()-Rc)))
        old_max = max(old_max, float(np.linalg.norm((R@skew(omega))@Q - (R@Q)@skew(omega))))
    assert max(maxima.values()) < 1.e-12
    assert old_max > 1.
    result['remedy_random_invariants_1000_cases_max_abs_norms'] = maxima
    result['current_kinematics_max_residual'] = old_max

    Q = rz(-np.pi/2)
    result['heading_frame_position_example'] = {
        'world_displacement_m': [0, 1, 0],
        'correct_local_displacement_m': (Q@np.array([0, 1, 0])).tolist()}

    R0 = rpy_matrix(np.deg2rad(20), 0, 0)
    gravity_full_reset = R0.T@(9.81*E3)
    result['full_attitude_reset_gravity_m_s2'] = gravity_full_reset.tolist()
    assert abs(gravity_full_reset[1]) > 3.

    result['geometric_pure_yaw_error'] = [
        {'yaw_error_deg': a, 'Xi_z': float(xi(rz(np.deg2rad(a)))[2])}
        for a in [5, 30, 90, 150, 179, 180]]
    assert abs(xi(rz(np.pi))[2]) < 1.e-12
    assert xi(rz(np.pi/2))[2] > 4.

    # Perfect-tracking feedforward, zero rate, positive yaw acceleration:
    # the source expression produces the opposite of the required torque.
    omega, alpha = np.zeros(3), np.array([0., 0., 1.])
    current_fft = J@(np.cross(omega, J@omega)-alpha)
    physical_fft = np.cross(omega, J@omega)+J@alpha
    result['positive_yaw_acceleration_feedforward_Nm'] = {
        'current': current_fft.tolist(), 'required_at_perfect_tracking': physical_fft.tolist()}
    np.testing.assert_allclose(current_fft, -physical_fft, atol=1.e-15)

    # Secondary PID counterexample: current attitude already produces mu.
    R = rpy_matrix(0, np.deg2rad(20), 0)
    mu = -R@E3
    f_body = R.T@mu
    pid_pitch_current = np.arctan2(-f_body[0], -f_body[2])
    pid_pitch_remedy = np.arctan2(-mu[0], -mu[2])  # desired yaw zero
    result['PID_force_inversion_deg'] = {'already_correct_physical_pitch': 20.,
        'current_pitch_command': float(np.rad2deg(pid_pitch_current)),
        'remedy_pitch_command': float(np.rad2deg(pid_pitch_remedy))}
    assert abs(pid_pitch_current) < 1.e-12
    np.testing.assert_allclose(pid_pitch_remedy, np.deg2rad(20), atol=1.e-12)
    result['assertions'] = 'PASS'
    print(json.dumps(result, indent=2))

if __name__ == '__main__':
    main()
