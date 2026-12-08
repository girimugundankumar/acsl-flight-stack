# Direct MRAC change inventory

Base: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. No commits or pushes.
The cumulative package contains 72 edited/new repository files.
This revision changes 42 paths relative to the previous physical-
inertia experiment, including 1 deletion.

The changes replace physical-inertia adaptation with independent direct gains
in five geometric controllers, update their configurations and logging, migrate
the remaining shared e-modification callers, add matching/stability/integration
tests and simulations, and update the design and audit documents.

Previous frame, initialization, feedforward, quaternion and weighted-gradient
corrections are retained. Global controller/platform/lockstep selection is unchanged.

## Paths changed in this revision

- `docs/Attitude-Reference-MRAC.md`
- `docs/Control-Correction-TODO.md`
- `docs/Direct-Geometric-MRAC.md`
- `docs/Rotational-MRAC-Section6-Audit.md`
- `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.hpp`
- `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_members.hpp`
- `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp`
- `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_members.hpp`
- `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.hpp`
- `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_members.hpp`
- `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.hpp`
- `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_members.hpp`
- `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.hpp`
- `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_members.hpp`
- `src/acsl_flight/include/utils/adaptive_laws/adaptive_laws.hpp`
- `src/acsl_flight/include/utils/adaptive_laws/signed_adaptive_update.hpp`
- DELETE `src/acsl_flight/include/utils/flightstack_helpers/attitude_reference_mrac.hpp`
- `src/acsl_flight/include/utils/flightstack_helpers/direct_geometric_mrac.hpp`
- `src/acsl_flight/params/control_algorithms/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json`
- `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json`
- `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_2L/gains_MRAC_GEOMETRIC_2L.json`
- `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_NA_EBCI/gains_MRAC_GEOMETRIC_NA_EBCI.json`
- `src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json`
- `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp`
- `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_logger.cpp`
- `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp`
- `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp`
- `src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp`
- `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp`
- `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp`
- `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp`
- `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_logger.cpp`
- `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp`
- `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_logger.cpp`
- `src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp`
- `src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp`
- `src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_logger.cpp`
- `src/acsl_flight/test/run_attitude_reference_simulation.py`
- `src/acsl_flight/test/simulate_attitude_reference.cpp`
- `src/acsl_flight/test/test_attitude_reference_mrac.cpp`
- `src/acsl_flight/test/test_controller_yaw.cpp`
- `src/acsl_flight/test/test_signed_adaptive_update.cpp`

See `legacy_caller_migration.json` for all 37 migrated calls and 13 additional leakage-sign corrections.
