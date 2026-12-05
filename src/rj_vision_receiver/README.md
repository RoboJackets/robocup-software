# Package Documentation

Reusable assessment, refactor, and verification template.

| Package Details | Entry |
| --- | --- |
| **Package name** | rj_vision_receiver |
| **Assigned owner(s)** | Aayush Sharma |
| **Reviewer(s)** | Nate, Cameron |
| **Date started revision** | 11/08/2026 |

## 1. Package Identity and Tier

Define the package's purpose and fixed architectural classification before work starts.

| Field | Details |
| --- | --- |
| **Plain-language purpose** | The stack's eyes: receives the robot and ball positions that SSL-Vision (or the ER-Force simulator) broadcasts over the network and turns them into ROS messages for the rest of the stack |
| **Current responsibilities** | Joining the SSL-Vision multicast group; parsing `SSL_WrapperPacket`s; dropping detections outside the enabled field halves (`use_our_half` / `use_their_half`); converting vision timestamps to our clock; publishing `DetectionFrame`s on `/vision_receiver/detection_frame`; sending field geometry from vision to the config server when it changes |
| **Out of scope** | Filtering, tracking or predicting robots and the ball (rj_vision_filter); storing or serving field dimensions and game settings (rj_config_server); receiving referee packets (rj_referee) |

## 2. Dependency Rules

Map package relationships before adding, deleting, or moving code. Dependency direction should remain downward through the tier stack.

### Dependency Summary

| Field | Details |
| --- | --- |
| **Depends on** | rclcpp, boost, rj_vision_msgs, rj_vision_filter (`FieldDimensions`), rj_protos, rj_config_client, rj_ros_common. The rj_vision_filter dependency points upward: the receiver comes before the filter in the pipeline but depends on it only for the `FieldDimensions` class. Moving `FieldDimensions` to a lower package would remove it (follow-up, not done here) |
| **Depended on by** | No package links against it. At runtime rj_vision_filter subscribes to `/vision_receiver/detection_frame`, and rj_config_server receives field dimensions through `/config/set_field_dimensions`. Launched by `soccer.launch.py` and `test_motion.launch.py` |


## 3. Operational Expectations

| Field | Details |
| --- | --- |
| **Failure behavior** | If the vision port cannot be bound (usually because another process already holds it), the node throws at startup and, through `on_exit=Shutdown()`, stops the whole stack. If vision stops sending, the node keeps running and publishes nothing. Packets that fail to parse are logged and dropped. Geometry without a center circle or line thickness is logged and ignored |
| **Recovery behavior** | No automatic retry. Free the port or fix the `port` parameter and restart the stack. Detections resume on their own when vision packets return |
| **Configuration** | Required `port` parameter: 10006 in `real_params.yaml` (SSL rulebook), 10020 in `sim_params.yaml` (ER-Force simulator). Always joins multicast group 224.5.23.2 on the default network interface. Reads `defend_plus_x`, `use_our_half` and `use_their_half` from the config server's game settings |

## 4. Testing

### Test Coverage and Runtime Quality

| Field | Details |
| --- | --- |
| **Unit testing** | `tests/vision_parsing_test.cpp` (20 gtests, run with `colcon test --packages-select rj_vision_receiver`) covers the packet logic in `vision_parsing.cpp`: timestamp conversion and syncing, the half filter for every combination of settings, detection frame conversion, and field geometry parsing, including the penalty-line fallback for older SSL-Vision versions and a regression test for the old units bug. The node itself (sockets, threads) was verified manually against the ER-Force simulator (`simulator-cli -g 2020B`): detection frames published at 60+ Hz; with both halves enabled each frame carried all 22 robots, and with only our half enabled 11, all at x > 0; field dimensions from vision matched Division B (9 x 6 m field, 1 x 2 m penalty area); a port already in use stopped the node with "Failed to bind to vision port" |
| **Coverage gaps** | The networking code in `vision_receiver.cpp` (bind failure, receive errors, sending field dimensions only on change) has no automated tests. Real-field vision (port 10006) was not tested |
| **Observed outliers** | Config server game settings read from the network thread are not locked (`ConfigClient` getters return references; fix belongs in rj_config_client). The config server starts with both halves disabled, so frames are empty until the UI enables them |
