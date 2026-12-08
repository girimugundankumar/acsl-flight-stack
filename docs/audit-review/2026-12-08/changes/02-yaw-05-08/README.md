# 02-yaw-05-08: Correct force-to-attitude, quaternion and nominal rotational conventions

**Audit IDs:** YAW-05/07/08  
**Disposition:** Euler fixes retained; later stages supersede parts of geometric rotation.

**Destination:** `girimugundankumar/acsl-flight-stack:dev`. This is a reference
change for Giri to review/adapt, not a destination implementation commit.

The [incremental patch](reference.patch) was recovered from
`Flight_Stack_Yaw_05_08_Fixes.zip` and replayed after its exact preceding stage.
Source-history checkpoint reconstructed for verification:
`8e49b619686d45717c0afa73dd83deb0ce1ff9e1`. This hash is provenance, not a commit pushed to dev.
Package SHA-256: `0f15bc3e3cf67fe2df50ded0ba9f34d1f79b64c8b1dff2d5ef6e81cc48a7c8c7`.
Patch SHA-256: `bf8478cb44a3525ca5b48f5d63c767d46d4fa31ab714487022c58bbfe3754473`.

Original reports and logs are preserved in [evidence](evidence/). They describe
the original baseline and may contain superseded decisions. The [current review
requirements](../../README.md) and [decision tracker](../../Decision-Tracker.md)
govern the requested implementation. Tests have not been transferred to dev.

## Changed paths at this stage

| Change | Reference path |
| --- | --- |
| M | `docs/Common-Frame-Initialization.md` |
| A | `docs/Yaw-05-08-Corrections.md` |
| M | `src/acsl_flight/CMakeLists.txt` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_members.hpp` |
| A | `src/acsl_flight/include/utils/flightstack_helpers/attitude_commands.hpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp` |
| A | `src/acsl_flight/test/run_yaw_controller_tests.py` |
| A | `src/acsl_flight/test/test_attitude_commands.cpp` |
| A | `src/acsl_flight/test/test_controller_yaw.cpp` |
