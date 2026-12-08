# 07-diagonal-reference: Use diagonal reference and declared inertia consistency checks

**Audit IDs:** YAW-05c; FS-024/028  
**Disposition:** Retained final rotational reference; justified uncertainty declarations still required.

**Destination:** `girimugundankumar/acsl-flight-stack:dev`. This is a reference
change for Giri to review/adapt, not a destination implementation commit.

The [incremental patch](reference.patch) was recovered from
`Flight_Stack_Diagonal_Direct_MRAC.zip` and replayed after its exact preceding stage.
Source-history checkpoint reconstructed for verification:
`bfb661dde65074162bee1e2d7f6fe6bc5a7eacee`. This hash is provenance, not a commit pushed to dev.
Package SHA-256: `cdd3b1387b71ff627aadd8aa312efd030437cc3415f3391a06ed980b7423e52a`.
Patch SHA-256: `fc18a9328fefa877c8a68b1595bfb462e4fe8593519be5f2df2a40a1da497e4e`.

Original reports and logs are preserved in [evidence](evidence/). They describe
the original baseline and may contain superseded decisions. The [current review
requirements](../../README.md) and [decision tracker](../../Decision-Tracker.md)
govern the requested implementation. Tests have not been transferred to dev.

## Changed paths at this stage

| Change | Reference path |
| --- | --- |
| M | `docs/Control-Correction-TODO.md` |
| A | `docs/Diagonal-Reference-Preflight.md` |
| M | `docs/Direct-Geometric-MRAC.md` |
| M | `docs/Rotational-MRAC-Section6-Audit.md` |
| M | `src/acsl_flight/include/utils/flightstack_helpers/direct_geometric_mrac.hpp` |
| M | `src/acsl_flight/params/control_algorithms/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json` |
| M | `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json` |
| M | `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_2L/gains_MRAC_GEOMETRIC_2L.json` |
| M | `src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_NA_EBCI/gains_MRAC_GEOMETRIC_NA_EBCI.json` |
| M | `src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json` |
| A | `src/acsl_flight/test/check_direct_mrac_preflight.py` |
| A | `src/acsl_flight/test/preflight_direct_mrac.cpp` |
| M | `src/acsl_flight/test/run_yaw_controller_tests.py` |
| M | `src/acsl_flight/test/simulate_attitude_reference.cpp` |
| M | `src/acsl_flight/test/test_attitude_reference_mrac.cpp` |
| M | `src/acsl_flight/test/test_controller_yaw.cpp` |
