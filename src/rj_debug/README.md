# Package Documentation

Reusable assessment, refactor, and verification template.

| Package Details | Entry |
| --- | --- |
| **Package name** | rj_debug |
| **Assigned owner(s)** | Sanat Dhanyamraju |
| **Reviewer(s)** | Nate, Cameron |
| **Date started revision** | 11/29/2026 |

## 1. Package Identity and Tier

Define the package's purpose and fixed architectural classification before work starts.

| Field | Details |
| --- | --- |
| **Plain-language purpose** | Debug tooling any node can use to show what it is thinking in the UI |
| **Current responsibilities** | `RosDebugDrawer`, which batches shapes, paths, segments, and text into a `DebugDraw` frame and publishes it on the debug draw topic |
| **Out of scope** | Rendering the debug frames (rj_ui) and logging |

## 2. Dependency Rules

Map package relationships before adding, deleting, or moving code. Dependency direction should remain downward through the tier stack.

### Dependency Summary

| Field | Details |
| --- | --- |
| **Depends on** | rj_drawing_msgs, rj_geometry, rj_ros_common |
| **Depended on by** | rj_control, rj_planning, rj_strategy |


## 3. Operational Expectations

| Field | Details |
| --- | --- |
| **Failure behavior** | N/A |
| **Recovery behavior** | N/A |
| **Configuration** | None |

## 4. Testing

### Test Coverage and Runtime Quality

| Field | Details |
| --- | --- |
| **Unit testing** | N/A (header-only) |
| **Coverage gaps** | `RosDebugDrawer` is not directly unit tested |
| **Observed outliers** | N/A |
