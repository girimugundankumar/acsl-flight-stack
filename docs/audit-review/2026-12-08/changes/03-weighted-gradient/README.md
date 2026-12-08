# 03-weighted-gradient: Correct body-coordinate weighted attitude gradient

**Audit IDs:** YAW-13  
**Disposition:** Retained in final geometric reference; corresponding target controllers are absent.

**Destination:** `girimugundankumar/acsl-flight-stack:dev`. This is a reference
change for Giri to review/adapt, not a destination implementation commit.

The [incremental patch](reference.patch) was recovered from
`Flight_Stack_YAW13_Correction.zip` and replayed after its exact preceding stage.
Source-history checkpoint reconstructed for verification:
`d3718693aa4ba69093df3f4e8f2e1bcf11997989`. This hash is provenance, not a commit pushed to dev.
Package SHA-256: `22cb46acd56f15af51f6160dd34125fe2291c43c3e93d16dff509a764942eb61`.
Patch SHA-256: `eed0862d8529a63758f1b15870b771c18abf75df9aaa854a6f59e77da8de7dd2`.

Original reports and logs are preserved in [evidence](evidence/). They describe
the original baseline and may contain superseded decisions. The [current review
requirements](../../README.md) and [decision tracker](../../Decision-Tracker.md)
govern the requested implementation. Tests have not been transferred to dev.

## Changed paths at this stage

| Change | Reference path |
| --- | --- |
| A | `docs/Control-Correction-TODO.md` |
| M | `docs/Yaw-05-08-Corrections.md` |
| A | `docs/Yaw-13-Body-Gradient.md` |
| M | `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_members.hpp` |
| M | `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_members.hpp` |
| M | `src/acsl_flight/include/utils/flightstack_helpers/attitude_commands.hpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp` |
| M | `src/acsl_flight/test/test_attitude_commands.cpp` |
| M | `src/acsl_flight/test/test_controller_yaw.cpp` |
