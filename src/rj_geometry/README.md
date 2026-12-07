# Package Documentation

| Package Details |  |
| --- | --- |
| **Package name** | rj_geometry |
| **Assigned owner(s)** | Richard Koulen |
| **Reviewer(s)** | Nate Wert, Cameron Lyon |
| **Date started revision** | 9/29/2026 |

## 1. Package Identity and Tier

### Behavior Summary

| Field | Details |
| --- | --- |
| **Plain-language purpose** | This package contains several geometric primitives used by other portions of the stack. While it's almost guaranteed much of this code is replicated many times throughout the codebase (especially distance functions), the discerning user could use the geometric primitives here. |
| **Current responsibilities** | This package does essentially nothing, it just exposes utility functions. |
| **Out of scope** | There aren't really hard limits. If it's useful geometry, put it here! Maybe someone else will need it at some point. Generally, though, try to keep SSL logic out of this set. Keep it geometry-focused, not anything related to the particular business logic of running a robot brain. |

### Content Summary

There are several objects one should be aware of in rj_geometry.

#### The Only SSL Things

Information about the regulation ball can be found in `ssl_ball_constants.hpp`.

Information about the regulation bot can be found in `ssl_robot_constants.hpp`. No doubt your package will want this for `kRobotRadius`.

`pose.hpp` contains both `Pose` and `Twist`.
- `Pose` is a position and a heading: x, y, h.
- `Twist` is a differential over the position and heading: dx, dy, dh. (can be velocity or acceleration, same format either way)

#### Shape

`Shape` is a virtual interface that generally defines the behaviors of any of its subclasses.

`Shape` contains:
- `contains_point(Point)` [is the point in the Shape]
- `intersects_segment(Segment)` [is any part of the segment in the Shape]
- `near_point(Point, tol)` [like contains_point but with an L2 tolerance]
- `near_segment(Segment, tol)` [like intersects_segment but with an L2 tolerance]

These are useful, generally, since one could model _things_ on the field as `Shape`s, then model a _robot_'s path or target with a `Point` or a `Segment`, then use `near_X` with `tol=kRobotRadius` and this will return whether said _robot_ will collide with said _thing_.

Right now, there are a few shapes:
```bash
Shape
├── Circle              # a circle
├── Rect                # an *axis-aligned* rectangle
├── Polygon             # a connected series of points outlining a polygon
└── CompositeShape      # a Shape made of many Shapes
    └── StadiumShape    # like a running track (2 circles and a polygon (arbitrary rectangle))
```
If you want another, there may be some annoying dependencies to implement, like adding a field into the ShapeSet msg in geometry_msgs. Speaking of which,

#### Geometry Conversions

Many of these objects need to be sent over ros topics. Thus, they need to be turned into message types and turned back at the recipient.

You can see the rj_geometry_msgs for the message types, and you can see `geometry_conversions.hpp` for how these automatically get converted back and forth.

#### curves

Unlike shapes, which have an interface, our repository is so deeply entangled with the `Point` and `Segment` primitives that I could not feasibly refactor them (nor would it really add much tbh).

Right now, there are a few curves:
- `Arc`
- `Line`
- `Ray`
- `Segment`
These really only contain the utilities that were needed. If you need a utility, add it here!

#### Point

I'm really sure there's much to say. It's a point `:D`

#### Ideas for Extension

1. If, in the future, we have a stronger and more principled approach to geometry, there may be a need for a general pairwise intersection-finding mechanism between all `Shape`s and curves. I proposed an `intersections.hpp` that just provides a bunch of inlines for computing intersection points though right now such functionality is not really in demand by dependents.
2. Make a `Curve` virtual interface and regularize all of the nonsense and hardly used utility functions among the curves. Add a `Bezier` implementer! I love Bezier curves.
3. `transform_matrix.hpp` supplies a method by which one can apply 2D homogeneous transforms to many of these objects. I am very suspicious of this piece of code. I think its misuse may be responsible for several instances where we attack/defend the wrong side.

## 2. Dependency Rules

### Dependency Summary

| Field | Details |
| --- | --- |
| **Depends on** | rj_geometry_msgs |
| **Depended on by** | rj_benchmarking, rj_control, rj_debug, rj_joystick, rj_motion_primitives, rj_planning, rj_radio, rj_referee, rj_strategy, rj_ui, rj_vision_filter |

I'm not certain how I'm supposed to know for certain who I'm depended on by if there are unfinished packages above me. I'm also not certain why this section is necessary when one can just do `colcon graph --dot | dot -Tpng -o colcon_graph.png` at any time.


## 3. Operational Expectations

One should have no operational expectations of rj_geometry. It's a collection of utilities aggregated into an alphabet soup, that all differ in the affordances of their various end users. I could not possibly have refactored all of them to be internally consistent. For example, in some places a degenerate construction produces null behavior, in some places it produces poorly conditioned behavior, in other places it raises a runtime assertion.

Look at the code to see what a utility does before using it. If it doesn't do what you want, override, or just do what you need where you need it.

## 4. Testing

### Test Coverage and Runtime Quality

| Field | Details |
| --- | --- |
| **Unit testing** | There are several tests for most utilities, especially intersection the Shape hierarchy. Frankly, it does not make a lot of sense to have unit testing for this package. There are no upstream dependencies that might cause divergent behavior, nor will implementation significantly change, nor does this package promise any operational expectations that might need to be guaranteed. |
| **Coverage gaps** | N/A |
| **Observed outliers** | N/A |
