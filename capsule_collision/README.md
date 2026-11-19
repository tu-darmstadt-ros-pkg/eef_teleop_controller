# capsule_collision

Capsule-based self-collision distances and Jacobians for Pinocchio robot models.

Approximates URDF collision geometries (Cylinder, Capsule, Sphere, Box) with bounding capsules and computes pairwise distances and their joint Jacobians.

## Features

- **Coverage**: a link with a single geometry gets an analytic capsule that contains it. Merged groups are fitted to surface samples. Flat cylinder (halfLength < radius) rims leak by up to R(1-cos(π/N)) with N ≥ 12 rim points, at most 3.4% of R. A group split into several capsules is covered only at its samples, which lie on box faces every `2 * max_excess` (2 cm if `max_excess` is infinite).
- **Meshes are skipped**: mesh geometries get no capsule. `FclCollisionProvider` gives their pairs the exact coal query.
- **Fast**: on `test/urdf/athena_arm_simplified.urdf` (8 capsules, 16 pairs, RelWithDebInfo, AMD Ryzen 9 9950X) `updatePlacements()` plus `computeMinPairDistance()` take 0.26 µs, 75x faster than coal on the 39 geometry pairs. `computeMinPairDistance()` does not allocate.
- **SRDF integration**: respects `disable_collisions` entries for allowed collision pairs
- **Fixed-joint merging**: geometries on the same rigid body (connected by fixed joints) are merged into one capsule group
- **Analytical Jacobian**: distance gradient w.r.t. joint angles via witness-point Jacobians

## API

```cpp
#include <capsule_collision/capsule_model.hpp>

// 1. Construct from pinocchio model + URDF/SRDF strings
capsule_collision::CapsuleModel capsule_model(model, urdf_string, srdf_string);

// 2. After pinocchio FK, update capsule world-frame positions
capsule_model.updatePlacements(model, data);

// 3. Minimum distance over all pairs
double d = capsule_model.computeMinPairDistance().distance;

// 4. Distance and Jacobian for every pair below a threshold (requires computeJointJacobians)
auto pairs = capsule_model.computeDistancesWithJacobians(model, data, 0.15);
// pairs[i].pair_idx, pairs[i].dist.distance, pairs[i].dd_dq (1 x nv)
```

## Exact distances with coal

`collision_provider.hpp` declares the abstract `CollisionProvider`, which returns pair
distances and their gradients in the velocity space of a joint chain.
`FclCollisionProvider` in `fcl_collision_provider.hpp` implements it with exact distances
between the URDF collision geometries from coal. Capsules bound every pair from below, one
per joint and one per primitive, so only pairs that can be inside the threshold get the
exact query. Meshes have no capsule and are always queried exactly.
`computeApproachingCollisionPairs` also reports pairs that can come within a distance during
a horizon at given joint speeds, from a speed bound per capsule. `setMaxPairs` keeps the
closest pairs.

### Constructor options

- `max_excess` (default: infinity): maximum distance a capsule may extend beyond a single geometry. Smaller values split single cylinders and boxes into more, tighter capsules. In merged groups it only sets the box face sample spacing, `max_capsules_per_group` controls their splitting.
- `max_capsules_per_group` (default: 1): maximum capsules per merged geometry group. Values > 1 split wide groups (e.g. a base link with many fixed children) into several tighter capsules.
- `split_links` (default: empty): link names that act as split boundaries. Geometries on a split link and its descendant frames form their own capsule group although Pinocchio folds them into the same parent joint. Useful for large bodies with distinct sub-structures such as sensor mounts.
- `split_options` (`SplitOptions`): `min_split_extent` 0.04 m is the smallest extent along a split axis, `try_all_axes` false tries only the principal PCA axis.

## Dependencies

- Eigen3
- Pinocchio
- coal (for geometry type definitions)
- tinyxml2 (for SRDF parsing)

## Tests

The tests load the robots in `test/urdf/`. `test_fcl_collision_provider` builds its chains
with `halley_ik::PinocchioModel`, so `halley_ik` is a test dependency.

## Build

```bash
colcon build --packages-select capsule_collision --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select capsule_collision && colcon test-result --verbose
```
