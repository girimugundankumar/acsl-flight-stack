# 04-section6-leakage: Separate adaptive gradient and leakage signs; audit Section 6 matching

**Audit IDs:** YAW-05a/05b; FS-005  
**Disposition:** Sign correction retained; matching diagnosis remains relevant to legacy laws.

**Destination:** `girimugundankumar/acsl-flight-stack:dev`. This is a reference
change for Giri to review/adapt, not a destination implementation commit.

The [incremental patch](reference.patch) was recovered from
`Flight_Stack_MRAC_Section6_Corrections.zip` and replayed after its exact preceding stage.
Source-history checkpoint reconstructed for verification:
`74e1fb398f217b2ec624f18243028a17c536ed8d`. This hash is provenance, not a commit pushed to dev.
Package SHA-256: `29ce74487ade2e3ac7471cf5d22a31b5c359481a4fe0c062687ae77cb7eaa9e6`.
Patch SHA-256: `f33593248ee65e9d8f872ecb9bfd793e9cee799a3adca682490cb666a417d9ca`.

Original reports and logs are preserved in [evidence](evidence/). They describe
the original baseline and may contain superseded decisions. The [current review
requirements](../../README.md) and [decision tracker](../../Decision-Tracker.md)
govern the requested implementation. Tests have not been transferred to dev.

## Changed paths at this stage

| Change | Reference path |
| --- | --- |
| M | `docs/Control-Correction-TODO.md` |
| A | `docs/Rotational-MRAC-Section6-Audit.md` |
| M | `src/acsl_flight/CMakeLists.txt` |
| A | `src/acsl_flight/include/utils/adaptive_laws/signed_adaptive_update.hpp` |
| M | `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp` |
| M | `src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp` |
| M | `src/acsl_flight/test/run_yaw_controller_tests.py` |
| M | `src/acsl_flight/test/test_controller_yaw.cpp` |
| A | `src/acsl_flight/test/test_signed_adaptive_update.cpp` |
