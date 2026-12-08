# 05-inertia-experiment: Archive attitude-aware physical-inertia experiment

**Audit IDs:** YAW-05c (superseded experiment)  
**Disposition:** SUPERSEDED: do not implement this physical-inertia parameterization; stage 06 replaces it.

**Destination:** `girimugundankumar/acsl-flight-stack:dev`. This is a reference
change for Giri to review/adapt, not a destination implementation commit.

The [incremental patch](reference.patch) was recovered from
`Flight_Stack_Attitude_Reference_Experimental.zip` and replayed after its exact preceding stage.
Source-history checkpoint reconstructed for verification:
`783d9ece84b431f472c4aec473f1457dce7c3b50`. This hash is provenance, not a commit pushed to dev.
Package SHA-256: `bd235db0c6961c39e57fcceb8c61e5c0fbdf71e2435a3882f9c7de28e138a401`.
Patch SHA-256: `7eba2fe70381d47776e2eb29f0993984d2f28cc244eef322a5661e13b944231d`.

Original reports and logs are preserved in [evidence](evidence/). They describe
the original baseline and may contain superseded decisions. The [current review
requirements](../../README.md) and [decision tracker](../../Decision-Tracker.md)
govern the requested implementation. Tests have not been transferred to dev.

## Changed paths at this stage

| Change | Reference path |
| --- | --- |
| A | `docs/Attitude-Reference-MRAC.md` |
| M | `docs/Control-Correction-TODO.md` |
| M | `docs/Rotational-MRAC-Section6-Audit.md` |
| M | `src/acsl_flight/CMakeLists.txt` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.hpp` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.hpp` |
| M | `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_members.hpp` |
| A | `src/acsl_flight/include/utils/flightstack_helpers/attitude_reference_mrac.hpp` |
| M | `src/acsl_flight/params/control_algorithms/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json` |
| M | `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json` |
| M | `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_2L/gains_MRAC_GEOMETRIC_2L.json` |
| M | `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_NA_EBCI/gains_MRAC_GEOMETRIC_NA_EBCI.json` |
| M | `src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_logger.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_logger.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_logger.cpp` |
| M | `src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp` |
| M | `src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_logger.cpp` |
| A | `src/acsl_flight/test/run_attitude_reference_simulation.py` |
| M | `src/acsl_flight/test/run_yaw_controller_tests.py` |
| A | `src/acsl_flight/test/simulate_attitude_reference.cpp` |
| A | `src/acsl_flight/test/test_attitude_reference_mrac.cpp` |
| M | `src/acsl_flight/test/test_controller_yaw.cpp` |
