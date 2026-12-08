# 01-common-frame: Unify acquisition frames, snapshots and activation

**Audit IDs:** YAW-01/02/03/09/10/12  
**Disposition:** Retained foundation; adapt normal-node wiring.

**Destination:** `girimugundankumar/acsl-flight-stack:dev`. This is a reference
change for Giri to review/adapt, not a destination implementation commit.

The [incremental patch](reference.patch) was recovered from
`Flight_Stack_Common_Frame_Fixes.zip` and replayed after its exact preceding stage.
Source-history checkpoint reconstructed for verification:
`7a2569d6483365813e16fb5e1ec20b3152b0d706`. This hash is provenance, not a commit pushed to dev.
Package SHA-256: `8473b9fdd50fb9f73f069eef03d88cb0756f1d1b02e6c0a4a871d123c2fe5555`.
Patch SHA-256: `2443c99ced3d01cf7943ef7335fec4d005eecaa49a2e6499f752514fa54f587c`.

Original reports and logs are preserved in [evidence](evidence/). They describe
the original baseline and may contain superseded decisions. The [current review
requirements](../../README.md) and [decision tracker](../../Decision-Tracker.md)
govern the requested implementation. Tests have not been transferred to dev.

## Changed paths at this stage

| Change | Reference path |
| --- | --- |
| A | `docs/Common-Frame-Initialization.md` |
| M | `src/acsl_flight/CMakeLists.txt` |
| M | `src/acsl_flight/include/control/control.hpp` |
| A | `src/acsl_flight/include/control/flight_activation.hpp` |
| M | `src/acsl_flight/include/flight_params/flight_params.hpp` |
| A | `src/acsl_flight/include/read_pix/control_frame.hpp` |
| M | `src/acsl_flight/include/read_pix/read_pix.hpp` |
| M | `src/acsl_flight/include/vehicle_class/vehicle_class.hpp` |
| M | `src/acsl_flight/params/flight_params/flight_main_params.json` |
| M | `src/acsl_flight/src/control/control.cpp` |
| M | `src/acsl_flight/src/flight_params/flight_params.cpp` |
| M | `src/acsl_flight/src/read_pix/read_pix.cpp` |
| M | `src/acsl_flight/src/vehicle_class/vehicle_class.cpp` |
| A | `src/acsl_flight/test/run_common_frame_tests.py` |
| A | `src/acsl_flight/test/stubs/control_config.hpp` |
| A | `src/acsl_flight/test/stubs/px4_msgs/msg/actuator_motors.hpp` |
| A | `src/acsl_flight/test/stubs/px4_msgs/msg/offboard_control_mode.hpp` |
| A | `src/acsl_flight/test/stubs/px4_msgs/msg/vehicle_command.hpp` |
| A | `src/acsl_flight/test/stubs/px4_msgs/msg/vehicle_control_mode.hpp` |
| A | `src/acsl_flight/test/stubs/px4_msgs/msg/vehicle_odometry.hpp` |
| A | `src/acsl_flight/test/stubs/rclcpp/rclcpp.hpp` |
| A | `src/acsl_flight/test/test_control_frame.cpp` |
| A | `src/acsl_flight/test/test_flight_config.cpp` |
| A | `src/acsl_flight/test/test_node_adapters.cpp` |
