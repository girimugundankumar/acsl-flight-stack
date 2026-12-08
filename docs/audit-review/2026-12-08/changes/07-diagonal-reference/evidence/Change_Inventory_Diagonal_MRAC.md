# Diagonal direct-MRAC change inventory

Base: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. No commits or pushes.
Cumulative edited/new repository files: 75.
Paths changed from the previous direct-MRAC package: 16.
Deletions from that package: 0.

The shared helper now supports diagonal reference damping, correctly ordered
nominal gains and offline uncertainty consistency. Five gain files restore
per-axis reference rates and leave entrywise uncertainty percentages unset.
New standalone preflight tools use actual compiled nominal platform matrices.
Tests, simulations, design documentation and the audit are updated. The torque-
clipping stress failure is retained as an open deployment blocker.

Previous frame, initialization, feedforward, quaternion, gradient and leakage
fixes remain in the cumulative source. Global build selections are unchanged.

## This revision's paths

- `docs/Control-Correction-TODO.md`
- `docs/Diagonal-Reference-Preflight.md`
- `docs/Direct-Geometric-MRAC.md`
- `docs/Rotational-MRAC-Section6-Audit.md`
- `src/acsl_flight/include/utils/flightstack_helpers/direct_geometric_mrac.hpp`
- `src/acsl_flight/params/control_algorithms/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json`
- `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json`
- `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_2L/gains_MRAC_GEOMETRIC_2L.json`
- `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_NA_EBCI/gains_MRAC_GEOMETRIC_NA_EBCI.json`
- `src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json`
- `src/acsl_flight/test/check_direct_mrac_preflight.py`
- `src/acsl_flight/test/preflight_direct_mrac.cpp`
- `src/acsl_flight/test/run_yaw_controller_tests.py`
- `src/acsl_flight/test/simulate_attitude_reference.cpp`
- `src/acsl_flight/test/test_attitude_reference_mrac.cpp`
- `src/acsl_flight/test/test_controller_yaw.cpp`
