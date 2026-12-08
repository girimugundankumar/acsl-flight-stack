#!/usr/bin/env python3
"""Audit immutable profile blobs, independent of the source checkout's working tree."""
import argparse
import json
import math
from pathlib import Path
import re
import subprocess

import numpy as np

REFERENCE = '8fabec381e4d7c99f294abab89f065e5fe0cb8ee'
PORT = 'f9e3fabe5387dbd4899353934097ec25c736a286'
BASE = 'src/acsl_flight'
PROFILES = f'{BASE}/params/control_algorithms'


def blob(root, revision, path):
    return subprocess.check_output(['git', '-C', root, 'show', f'{revision}:{path}'], text=True)


def matrices(entries, key):
    def read(k):
        v = entries[k + '_filter_' + key]
        return v['scaling_coef'] * np.asarray(v['matrix'], dtype=float)
    return read('A'), read('B'), read('C')


def scalar(x):
    return np.asarray(x).item()


def characterize(A, B, C):
    # For H(s) = C (sI-A)^-1 B, H(0)=0 and H'(0) is the steady unit-ramp output.
    assert abs(scalar(C @ np.linalg.solve(A, B))) < 1e-12
    gain = -scalar(C @ np.linalg.solve(A, np.linalg.solve(A, B)))
    data = {}
    for f in (.1, .5, 1., 2., 5.):
        s = 2j*math.pi*f
        response = scalar(C @ np.linalg.solve(s*np.eye(2)-A, B))/s
        data[str(f)] = [round(abs(response), 7), round(float(np.angle(response, deg=True)), 5)]
    return {'steady_ramp_ratio': round(gain, 8), 'continuous_gain_phase_deg': data}


def fixed_headers(root, revision, platform, axes):
    path = f'{BASE}/include/control/platforms/{platform}/{platform}.hpp'
    header = blob(root, revision, path)
    out = {}
    for axis in axes:
        for signal in [axis + '_ref', axis + '_dot_ref']:
            a = re.search(r'A_filter_' + signal + r'\s*=.*?<<\s*([^;)]+)', header, re.S)
            b = re.search(r'B_filter_' + signal + r'\s*=\s*Eigen::Vector2d\(([^)]+)', header)
            c = re.search(r'C_filter_' + signal + r'\s*=\s*Eigen::RowVector2d\(([^)]+)', header)
            d = re.search(r'D_filter_' + signal + r'\s*=\s*([\d.]+)', header)
            def numbers(match):
                return [math.prod(map(float, v.split('*'))) for v in match[1].split(',')]
            A = np.array(numbers(a)).reshape(2, 2)
            B, C = np.array(numbers(b)).reshape(2, 1), np.array(numbers(c)).reshape(1, 2)
            assert d and float(d[1]) == 0.
            out[signal] = characterize(A, B, C)
    return out


def hybrid(entries):
    A, B, C = matrices(entries, 'mu')
    lp = entries['C_filter_mu_lowpass']
    lowpass = lp['scaling_coef']*np.array(lp['matrix'])
    assert np.allclose(lowpass @ A, C) and np.allclose(lowpass @ B, 0.)
    assert np.isclose(-scalar(lowpass @ np.linalg.solve(A, B)), 1.)
    # Step from [0,0,-10] to [2,0,-10] N. Only the lateral channel changes.
    x = np.zeros((2, 1))
    h = .001
    result = {}
    for n in range(201):
        if n in (0, 10, 50, 100, 200):
            xforce = scalar(lowpass @ x)
            angle = np.arctan2(2., 10.)-np.arctan2(xforce, 10.)
            result[str(round(n*h, 3))] = {
                'direction_error_deg': round(float(np.rad2deg(abs(angle))), 7),
                'ideal_vector_error_N': round(float(2.*np.hypot(2., 10.)*np.sin(abs(angle)/2.)), 7)}
        k1 = A @ x + B*2.
        k2 = A @ (x + h*k1/2.) + B*2.
        k3 = A @ (x + h*k2/2.) + B*2.
        k4 = A @ (x + h*k3) + B*2.
        x += h/6.*(k1 + 2.*k2 + 2.*k3 + k4)
    return {'filter_derivative_matches_lowpass': True, 'step_by_seconds': result}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', type=Path)
    parser.add_argument('reference', type=Path)
    args = parser.parse_args()
    name = 'BACKSTEPPING_GEOMETRIC'
    path = f'{PROFILES}/quadm/{name}/gains_{name}.json'
    back = json.loads(blob(args.port, PORT, path))['FILTERS']
    assert back == json.loads(blob(args.reference, REFERENCE, path))['FILTERS']
    result = {'port_revision': PORT, 'reference_revision': REFERENCE,
              'backstepping': {k: characterize(*matrices(back, k)) for k in ('mu', 'omega_d')}}
    result['fixed'] = {p: fixed_headers(args.port, PORT, p, axes)
                       for p, axes in [('quadm', ('roll', 'pitch', 'yaw')),
                                       ('qrbp', ('roll', 'pitch', 'yaw')),
                                       ('rostestdrone', ('roll', 'pitch'))]}
    geo = {}
    for platform, name in [('qrbp', 'MRAC_GEOMETRIC'), ('x8', 'MRAC_GEOMETRIC'),
                           ('quadm', 'MRAC_GEOMETRIC'), ('quadm', 'MRAC_GEOMETRIC_2L'),
                           ('quadm', 'MRAC_GEOMETRIC_NA_EBCI')]:
        p = f'{PROFILES}/{platform}/{name}/gains_{name}.json'
        filters = json.loads(blob(args.reference, REFERENCE, p))['FILTERS']
        geo[f'{platform}/{name}'] = {k: characterize(*matrices(filters, k)) for k in ('mu', 'omega_d')}
    result['geometric_reference'] = geo
    hybrid_path = f'{PROFILES}/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json'
    result['hybrid_reference'] = hybrid(json.loads(blob(args.reference, REFERENCE, hybrid_path))['FILTERS'])
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
