# 08-stage-integration: Recompute RK-stage dynamics and correct PID cascade ordering

**Audit IDs:** FS-006/007  
**Disposition:** Retained numerical correction; additional target controllers require their own audit.

**Destination:** `girimugundankumar/acsl-flight-stack:dev`. This is a reference
change for Giri to review/adapt, not a destination implementation commit.

The [incremental patch](reference.patch) was recovered from
`Flight_Stack_FS006_Integration.zip` and replayed after its exact preceding stage.
Source-history checkpoint reconstructed for verification:
`5b05b17e4736d914bd85da86a5f1ba5480ab87e6`. This hash is provenance, not a commit pushed to dev.
Package SHA-256: `f2ce7b20d4f6985d61b61bd7c4e0a9b8cf62a280021870e5701b7010244e4510`.
Patch SHA-256: `eea1c28211af4b59304ac8d5786ef2e4850083d2fcf0b7f75e8bd1cd6ae66d2c`.

Original reports and logs are preserved in [evidence](evidence/). They describe
the original baseline and may contain superseded decisions. The [current review
requirements](../../README.md) and [decision tracker](../../Decision-Tracker.md)
govern the requested implementation. Tests have not been transferred to dev.

## Changed paths at this stage

| Change | Reference path |
| --- | --- |
| M | `docs/Control-Correction-TODO.md` |
| M | `docs/Diagonal-Reference-Preflight.md` |
| M | `docs/Direct-Geometric-MRAC.md` |
| A | `docs/Numerical-Integration.md` |
| M | `docs/Yaw-05-08-Corrections.md` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/PID/PID_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.hpp` |
| M | `src/acsl_flight/include/utils/flightstack_helpers/helper_functions.hpp` |
| A | `src/acsl_flight/include/utils/flightstack_helpers/integration_stage.hpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp` |
| A | `src/acsl_flight/test/run_integration_tests.py` |
| A | `src/acsl_flight/test/test_controller_integration.cpp` |
| M | `src/acsl_flight/test/test_controller_yaw.cpp` |
