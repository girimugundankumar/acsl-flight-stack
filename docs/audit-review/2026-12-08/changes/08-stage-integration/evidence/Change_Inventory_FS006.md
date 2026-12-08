# FS-006 change inventory

34 added/modified paths in this batch; no deletions. The cumulative payload contains 88 changed/new paths relative to the pinned source base.

| Group | Change |
|---|---|
| 12 controller source files | Stage-state unpacking/recomputation, full packing checks, positive finite step validation; standalone NMPC constant-RHS contract |
| 12 matching headers | Explicit stage-state unpacking overload |
| Shared packing helper | Const stage-array reads and block/index bounds checks |
| New integration-stage helper | Exception-safe temporary member restoration and size/step checks |
| QUADM PID (within source count) | Current-stage rate output precedes acceleration-filter derivative |
| QRBP MRAC_OMEGA/OBSERVER (within source count) | Sine-test diagnostic stays once per tick, outside trial stages |
| Three test files | New integration runner/test and updated yaw packing test to check recomputed derivatives |
| Five documentation files | Numerical integration contract, updated to-do and user-defined unsaturated scope |

No flight gain files, global platform/controller selectors or actuator-allocation routines changed. The same held sample drives the continuous-state subsystem for each tick. No source commit was pushed.

## Exact files

| Path | Bytes | SHA-256 |
|---|---:|---|
| `docs/Control-Correction-TODO.md` | 7041 | `cd444706e37bcfe4aeac8101d70c6829e762a5d6e37223b59a11f6db3ef95108` |
| `docs/Diagonal-Reference-Preflight.md` | 8205 | `09fa61f3c3b0940d46518d0d40734e8889c465e6e64cb4a23e9a3c8356161e40` |
| `docs/Direct-Geometric-MRAC.md` | 13539 | `cab0e34b4776e134383d47df3b635290e2177377e82b4edff58375f3ceb80f5e` |
| `docs/Numerical-Integration.md` | 6203 | `855a9191788fce72c3b2e1e316ae69834df1964a47e6e826e5ba145da4b2cf18` |
| `docs/Yaw-05-08-Corrections.md` | 9974 | `97589d738bebfd1f237243ab60f84c90ab73e74b814b34bffe0ee46cc600a7ca` |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.hpp` | 6758 | `8e64058d81b8e4bd054ba8b16ca6a20b13621d86d89ec43a57ea4c30b35367f3` |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.hpp` | 8103 | `400911a20d6b58815d25a9d851a87deed2dd00cfdd70c08c70fca7d58aec3404` |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp` | 6787 | `d75a663d18cb37dc1f43f476b6fd0e584fd6e997f8228dd269912e68c95e135e` |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.hpp` | 6857 | `29cf9df0a47000f45fc3c9ad36309a10248d1d1d28ac22782edab2efa9170cf2` |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.hpp` | 7369 | `cea0ca444fc41359b23144ce6bbff461e37a66a5116f28f43f4c6d7fa626ea46` |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp` | 7329 | `365e6b8e7116c9e65d65e905e121f089da89e14ce282350625d45513204dccf6` |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.hpp` | 7378 | `63844f39a092fcf3f75a1d7cb658932684ddc90237f0522da041eaa6c191e239` |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.hpp` | 7453 | `d4430f1cea5ab7797519bd7a431c860c361cb0d9e4e5a1b7fd81b6389b2e5743` |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.hpp` | 9404 | `1e15ab1a8b5d2e4fff9f79d01288854b9be20ffe2eeff8d2b3a5a2d33b165075` |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.hpp` | 15338 | `0a320345cc87d817dffab340f5203339891fb6d39f987fb7981736c9d06ead22` |
| `src/acsl_flight/include/control/platforms/quadm/control_algorithms/PID/PID_TD.hpp` | 6491 | `af427b4c979457ec0f38c05bfbc8005a80d1b384c694e256f8c911b3a4a6e0ff` |
| `src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.hpp` | 6769 | `011b06657ad2530664cc793616c66e111968fd7e7d2711d50fa40ab42b809dc0` |
| `src/acsl_flight/include/utils/flightstack_helpers/helper_functions.hpp` | 28181 | `1dfb4725aaaca24612237773c8d743f292df02c2e3789a20083880c1d89643f6` |
| `src/acsl_flight/include/utils/flightstack_helpers/integration_stage.hpp` | 1123 | `8dd87ea06bfe8650780306491758d5b0c24a379c11bbc507e7f7419a103aaddf` |
| `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp` | 40971 | `135253d54fb18541509b1725cd36b7887b6dda7da64a661e3e549fc5c7f6e63c` |
| `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp` | 38573 | `057cb56d4d436d74acee47dd6860fe4846a3e04b9d10373bf69f6d4b9b834d09` |
| `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp` | 37172 | `90f4a62c67b0a3d4de61ed147bec545ab4b09803673a7770f066c4b1e3898947` |
| `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp` | 16663 | `2460f19b655c3d01e84f4c1dc8f00230a989242a6f236a450ec7e0d4b2e86a72` |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp` | 32614 | `60b7cdb0b5aa230a9802676d9cd435c71c0faaf69c02fedfa07482379ad3c7a7` |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp` | 37725 | `89e6f28183cfacb43dbd8e2b173ee4e9b472c33026403e9cacdbec4a7844920a` |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp` | 41593 | `074498b6d195a46aa6c28133071df5451814bb88b823e760991b70a83e44cbae` |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp` | 39565 | `250a264437e2d820db035d75a31a2ca806501641f62ccecc361d5fb9dd914ab3` |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp` | 26272 | `b8377679c329da84c924c437851fd34a7a1088e558bed81a19d318061faf11fd` |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp` | 74719 | `48e7ab7c4467eb8c871986d303829ef266e70855b63686afb39572453765e68f` |
| `src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp` | 14378 | `0764fc11ac56d7bbdfb0e9e9e7dbf745e7007b9a9a9620ddfb7f43d92031db63` |
| `src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp` | 37499 | `8646ca31565aca44ffb29cb03a7ef6826840049f8a94ac72f2ba64507e2843a4` |
| `src/acsl_flight/test/run_integration_tests.py` | 7994 | `28cf2f91623fe23d0fa00f2bfc599c95b857c4190a298cca0045a66fe8711f33` |
| `src/acsl_flight/test/test_controller_integration.cpp` | 7314 | `b670d531f6db2157e70f924c3ad2567df43ece6a1dcd0ded58b85895713a05c3` |
| `src/acsl_flight/test/test_controller_yaw.cpp` | 21443 | `4f166addab61c22238b2a3700929d65424dbc85bdf6a03a71c148b5907f2d790` |
