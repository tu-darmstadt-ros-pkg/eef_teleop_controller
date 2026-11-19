# capsule_collision

capsule_collision computes self-collision distances and their joint Jacobians for Pinocchio
robot models. It bounds the URDF collision geometries (cylinder, capsule, sphere, box) with
capsules, and `FclCollisionProvider` adds exact coal distances for the pairs that matter.

## Features

- Capsule distances in 0.26 µs for `updatePlacements()` plus `computeMinPairDistance()` on
  `test/urdf/athena_arm_simplified.urdf` (8 capsules, 16 pairs, AMD Ryzen 9 9950X). That is
  75x faster than coal on its 39 geometry pairs. `computeMinPairDistance()` does not allocate.
- Analytical distance Jacobians from the witness points
- SRDF `disable_collisions` entries are respected
- Geometries connected by fixed joints merge into one capsule group

A link with a single geometry gets an analytic capsule that contains it. Merged groups are
fitted to surface samples. A flat cylinder (half length below the radius) leaks at its rim by
at most 3.4% of the radius. A group split into several capsules is covered only at its
samples, which lie on box faces every `2 * max_excess` (2 cm if `max_excess` is infinite).
Meshes get no capsule.

## API

```cpp
#include <capsule_collision/capsule_model.hpp>

// Construct from a Pinocchio model and the URDF and SRDF strings
capsule_collision::CapsuleModel capsule_model(model, urdf_string, srdf_string);

// After Pinocchio FK
capsule_model.updatePlacements(model, data);
double d = capsule_model.computeMinPairDistance().distance;

// Distance and Jacobian of every pair below 0.15 m, needs computeJointJacobians
auto pairs = capsule_model.computeDistancesWithJacobians(model, data, 0.15);
// pairs[i].pair_idx, pairs[i].dist.distance, pairs[i].dd_dq (1 x nv)
```

### Exact distances with coal

`FclCollisionProvider` (`fcl_collision_provider.hpp`) implements the `CollisionProvider`
interface. It returns exact coal distances between the URDF collision geometries and their
gradients in the velocity space of a joint chain. Capsules, one per joint and one per
primitive, bound every pair from below, so only pairs that can be inside the threshold get
the exact query. Mesh pairs are always queried exactly.
`computeApproachingCollisionPairs` also reports pairs that can come within a distance during
a horizon at given joint speeds. `setMaxPairs` keeps the closest pairs.

### Constructor options

- `max_excess` (default infinity): how far a capsule may extend beyond a single geometry.
  Smaller values split single cylinders and boxes into more, tighter capsules. In merged
  groups it only sets the sample spacing.
- `max_capsules_per_group` (default 1): capsules per merged group. Values above 1 split wide
  groups, such as a base link with many fixed children.
- `split_links` (default empty): links whose geometries and descendants form their own
  capsule group, although Pinocchio folds them into the parent joint. Use it for sensor
  mounts on large bodies.
- `split_options` (`SplitOptions`): `min_split_extent` 0.04 m is the smallest extent along a
  split axis, `try_all_axes` false tries only the principal PCA axis.

## Build and test

Dependencies are Eigen3, Pinocchio, coal and tinyxml2. `test_fcl_collision_provider` builds
its chains with `halley_ik::PinocchioModel`, so `halley_ik` is a test dependency.

```bash
colcon build --packages-select capsule_collision --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select capsule_collision && colcon test-result --verbose
```
