# 09-yaw04-startup: Initialize controller states while preserving preflight settling

**Audit IDs:** YAW-04; FS-007/009/026  
**Disposition:** Latest startup correction; target review must include observer/hybrid reset states.

**Destination:** `girimugundankumar/acsl-flight-stack:dev`. This is a reference
change for Giri to review/adapt, not a destination implementation commit.

The [incremental patch](reference.patch) was recovered from
`Flight_Stack_YAW04_Initialization.zip` and replayed after its exact preceding stage.
Source-history checkpoint reconstructed for verification:
`46f437686d6e6a0946ca98a65d4ba395c58659ef`. This hash is provenance, not a commit pushed to dev.
Package SHA-256: `12f4cb3573eb7ea7427e6a8212594b52d752bead1f28e7d1fd72cfd975c0d6cb`.
Patch SHA-256: `b461c0147350287e269b9423031173ecaa1b1ce1508bb8d8a1ad8861c72b5616`.

Original reports and logs are preserved in [evidence](evidence/). They describe
the original baseline and may contain superseded decisions. The [current review
requirements](../../README.md) and [decision tracker](../../Decision-Tracker.md)
govern the requested implementation. Tests have not been transferred to dev.

## Changed paths at this stage

| Change | Reference path |
| --- | --- |
| M | `docs/Common-Frame-Initialization.md` |
| M | `docs/Control-Correction-TODO.md` |
| A | `docs/Yaw-04-Controller-Initialization.md` |
| A | `docs/audits/YAW-04/Change-Inventory.md` |
| A | `docs/audits/YAW-04/Issue-Register.md` |
| A | `docs/audits/YAW-04/Validation.md` |
| M | `src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/PID/PID_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/PID/PID_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.hpp` |
| M | `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_members.hpp` |
| M | `src/acsl_flight/include/utils/control_algorithm_base/control_algorithm_base.hpp` |
| A | `src/acsl_flight/include/utils/control_algorithm_base/controller_initialization.hpp` |
| M | `src/acsl_flight/src/control/control.cpp` |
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
| M | `src/acsl_flight/src/lockstep/lockstep_node.cpp` |
| M | `src/acsl_flight/test/run_integration_tests.py` |
| A | `src/acsl_flight/test/test_controller_initialization.cpp` |
| M | `src/acsl_flight/test/test_controller_integration.cpp` |
| M | `src/acsl_flight/test/test_node_adapters.cpp` |
