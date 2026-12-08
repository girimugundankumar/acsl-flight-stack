# YAW-04 change inventory

This batch addresses **YAW-04 controller activation state** and records related
FS-007/009/026 boundaries. It does not claim those broader issues are closed.

- Upstream source: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`.
- Prior delivery checkpoint: `bf4f529a7ba2374c07ba2af94564676c099db2e1`.
- Scope: twelve current implementations across QRBP, QUADM and X8, including
  direct and legacy modes for five geometric MRAC implementations.
- No changes to flight gain JSON, timing values, build selections, trajectories,
  actuator constraints, or submodule revisions.
- The extensive member-header diff gives each runtime scalar/Eigen value an
  explicit initial value. It does not add an observer to MRAC_OBSERVER; that
  implementation gap remains FS-038.
- A new mission requires a new controller instance. The intentional early
  acquisition/settling phase and captured frame remain intact.

The accompanying package contains the final commit ID, issue-tagged Git-format
patch, incremental and cumulative patches, and per-file before/after SHA-256
hashes. The delivery checkpoint is local; it is not an upstream GitHub commit.
Use patch checks and the recorded before-hashes to identify the applicable
baseline. Do not apply incremental and cumulative alternatives to the same tree.

## Changed paths

| Repository path | Purpose |
| --- | --- |
| `docs/Common-Frame-Initialization.md` | Version-controlled design, issue status, validation evidence, or change traceability. |
| `docs/Control-Correction-TODO.md` | Version-controlled design, issue status, validation evidence, or change traceability. |
| `docs/Yaw-04-Controller-Initialization.md` | Version-controlled design, issue status, validation evidence, or change traceability. |
| `docs/audits/YAW-04/Change-Inventory.md` | Version-controlled design, issue status, validation evidence, or change traceability. |
| `docs/audits/YAW-04/Issue-Register.md` | Version-controlled design, issue status, validation evidence, or change traceability. |
| `docs/audits/YAW-04/Validation.md` | Version-controlled design, issue status, validation evidence, or change traceability. |
| `src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/PID/PID_TD.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/PID/PID_TD_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.hpp` | Declare inverse packed-state mapping; retire hybrid-only startup routine where applicable. |
| `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_members.hpp` | Explicit runtime initial values; existing parameter design retained. |
| `src/acsl_flight/include/utils/control_algorithm_base/control_algorithm_base.hpp` | Own one startup lifecycle per controller instance. |
| `src/acsl_flight/include/utils/control_algorithm_base/controller_initialization.hpp` | Shared deterministic array defaults, checked filter-equilibrium solve, and startup/fault lifecycle. |
| `src/acsl_flight/src/control/control.cpp` | Catch controller exception and inhibit output through the existing Abort state. |
| `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp` | Latest-sample reference seeding, first-command filter equilibrium, exact startup packing, one-mission guard. |
| `src/acsl_flight/src/lockstep/lockstep_node.cpp` | Return failed step without motor output on controller exception. |
| `src/acsl_flight/test/run_integration_tests.py` | Actual-source startup regression, existing integration regression adjustment, or normal-node timing/fault coverage. |
| `src/acsl_flight/test/test_controller_initialization.cpp` | Actual-source startup regression, existing integration regression adjustment, or normal-node timing/fault coverage. |
| `src/acsl_flight/test/test_controller_integration.cpp` | Actual-source startup regression, existing integration regression adjustment, or normal-node timing/fault coverage. |
| `src/acsl_flight/test/test_node_adapters.cpp` | Actual-source startup regression, existing integration regression adjustment, or normal-node timing/fault coverage. |
