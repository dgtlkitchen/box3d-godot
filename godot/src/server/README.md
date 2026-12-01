# Box3D PhysicsServer3D (`src/server/`)

A `PhysicsServer3DExtension` that makes Box3D Godot's 3D physics engine, so the
stock nodes (`StaticBody3D`, `RigidBody3D`, `CharacterBody3D`, `Area3D`,
`RayCast3D`, `ShapeCast3D`, the joint nodes) run on Box3D. It is compiled into
the same library as the `Box3D*` nodes.

## Where it comes from

- **Source:** [godot-box3d](https://github.com/bearlikelion/godot-box3d) by
  Mark Arneman, MIT ([LICENSE](LICENSE), copyright (c) 2026 Mark Arneman),
  commit `f073c2de2523bf12163095e920347881352dc8a9` (2026-10-25). Its
  `src/{servers,spaces,objects,shapes,joints,misc,containers}` are here; its
  `test_project/tests/*_test.gd` are in [`../../server_tests/`](../../server_tests).
  `containers/rid_owner.hpp` is noted upstream as ported from godot-jolt (MIT).
- **Not brought in:** its CMake build, its godot-cpp 4.3 fetch, its `box3d`
  submodule (pin `3fc20f5`), `scripts/`, `docs/`, the demos and assets of
  `test_project/`, and its `precompiled.hpp` (a CMake precompiled header; the
  files include what they use instead).

## What the port changed

Ported to this fork's Box3D (upstream `f36d061`, newer than godot-box3d's
`3fc20f5`), godot-cpp 4.7 (built against `api_version=4.6`) and SCons:

- **Registration.** godot-box3d's `register_types.cpp` and its entry symbol
  `godot_box3d_main` are gone. [`box3d_server_register.cpp`](box3d_server_register.cpp)
  registers the three classes and calls
  `PhysicsServer3DManager::register_server("Box3D Physics", ...)` at
  `MODULE_INITIALIZATION_LEVEL_SERVERS`. The fork's `register_types.cpp` calls it
  from `initialize_box3d_module()`; the `Box3D*` nodes still register at
  `SCENE`, unchanged. The fork's entry symbol `box3d_library_init` now starts
  at `SERVERS`.
- **Length scale.** godot-box3d defined `physics/box3d/length_units_per_meter`
  itself. The fork's `Box3DWorld` already owns that setting, so
  `misc/box3d_globals.cpp` calls `Box3DWorld::apply_length_units_setting()`
  (made public for this). It runs at `SERVERS`, before any world exists, and
  every later call is a no-op. `physics/box3d/worker_count` (0 = detected
  performance cores) is the server's own setting and is kept.
- **godot-cpp 4.3 to 4.7.** Every overridden virtual that took or returned
  `double` now uses `float`, as godot-cpp 4.7 declares them. Ten virtuals that
  godot-cpp 4.7 marks required were added: `PhysicsDirectBodyState3D`'s
  `_set/_get_collision_layer` and `_set/_get_collision_mask` (pass-throughs to
  the body), and six soft-body methods (`_soft_body_set/_get_shrinking_factor`,
  `_soft_body_apply_point_impulse/_force`, `_soft_body_apply_central_impulse/_force`;
  no-ops like the other soft-body stubs). `internal::gdextension_interface_object_get_instance_from_id`
  became `gdextension_interface::object_get_instance_from_id`.
- **Box3D API.** Every Box3D identifier the code uses exists in the fork's
  Box3D. `joints/box3d_joint_impl_3d.hpp` now includes `<box3d/math_functions.h>`
  for `b3Transform` (it came through the precompiled header before).
- **Formatting.** godot-box3d's [`.clang-format`](.clang-format) is kept here,
  and every file was formatted with it (clang-format 23).
- **Unchanged on purpose:** `Box3DPhysicsServer3D::_step()` still passes
  Godot's delta to `b3World_Step` with godot-box3d's sub-step count. The fixed
  step and a world shared with `Box3DWorld` are later work.

## Build

`godot/SConstruct` globs `src/server/*.cpp` and `src/server/*/*.cpp` into the
library, with exactly the flags of every other file (strict floating point:
`-ffp-contract=off` on clang and gcc, `/fp:precise` on MSVC). No CMake build.

## Collision layers

Godot's rule: two objects collide when **either** one's mask contains the
other's layer. Box3D's own rule needs **both**. `misc/type_conversions.hpp`
gets Godot's rule without a filter callback by packing the 32-bit layer and
mask into both halves of Box3D's 64-bit filter:

```
categoryBits = layer | (mask  << 32)
maskBits     = mask  | (layer << 32)
```

Box3D's test `(a.category & b.mask) && (b.category & a.mask)` then reduces to
`(layer_a & mask_b) || (mask_a & layer_b)` in both directions. Queries use
`categoryBits = mask << 32`, `maskBits = mask`, which matches a target whose
layer meets the query mask. All 64 bits are used.

**Clash with the `Box3D*` nodes.** `Box3DBody` uses the two halves differently:
`categoryBits = (collision_layer_high << 32) | collision_layer` and
`maskBits = (collision_mask_high << 32) | collision_mask` (Box3D's both-masks
rule over 64 layers). Today the two never meet, because the server's spaces and
`Box3DWorld` are separate Box3D worlds. Once a `Box3DWorld` joins a server
space, a node body and a server object collide only when the node's mask meets
the server object's layer **and** the server object's mask meets the node's
layer, and a node's `_high` bits are read as the server object's mask or layer.
That has to be settled before the world is shared. The same goes for the
world-level hooks: server shapes leave `groupIndex` at 0, but a world's custom
filter and contact callbacks (`Box3DContactRules`, mbnb's contact filter) apply
to every shape in that world, so once the world is shared they reach server
shapes too. In the other direction, each server space now installs Box3D's
world custom-filter callback (it applies collision exceptions to hidden
height-map bodies, see below), and a Box3D world holds only one such callback,
so the node binding's custom filtering would compete for it in a shared world.

## Height maps: one hidden static body per attachment

Box3D's height field cannot be placed the way Godot places a `HeightMapShape3D`:
it starts at the body origin (its AABB's lower bound is x = z = 0,
`src/height_field.c`) where Godot centres the grid, `b3CreateHeightFieldShape`
takes no transform, compounds cannot hold height fields, and Box3D accepts height
shapes on **static** bodies only (`src/shape.c`). godot-box3d attached the field
straight to the owner body, so every height map was shifted by half its extent and
any `CollisionShape3D` offset, rotation or scale was lost. The port fixes that
without changing Box3D (WP-1024, `objects/box3d_shaped_object_impl_3d.cpp`):

- **Placement.** Every height-map attachment gets its own hidden static Box3D
  body at owner × attachment × centring offset `(-(width - 1) / 2, 0, -(depth - 1) / 2)`
  (scaled), so the field covers exactly Godot's span and the attachment's offset and
  rotation apply.
- **Reporting.** The hidden body and its shape carry the owner as user data, and
  the attachment keeps the hidden shape's id, so rays, shape casts, overlaps, rest
  info, `body_test_motion`, contacts and `get_colliding_bodies()` report the
  **real** body's RID, instance id and shape index.
- **Owners.** Static bodies, kinematic bodies (`AnimatableBody3D`,
  `CharacterBody3D`, a frozen kinematic `RigidBody3D`) and areas. On a **dynamic**
  `RigidBody3D` the map gets no collision and the server prints one error
  ("HeightMapShape3D is only supported on static and kinematic bodies ..."); if the
  body later becomes static or kinematic (for example frozen), the map is created.
- **Moving the owner.** The hidden body is static, so it follows by teleport: at
  once when the owner is teleported (`global_transform` on a `StaticBody3D`, a
  `CharacterBody3D`'s `move_and_slide`), and after every step for a kinematic owner
  (`AnimatableBody3D` and other transform- or velocity-driven kinematic bodies).
  Bodies touching it are woken so they react. It has **no velocity**: a body resting
  on a moving height map is pushed along its normal (lifted when it rises) but not
  carried sideways by friction, and a fast move can tunnel through thin contacts.
  Use a trimesh or convex shape for a moving platform that must carry things.
- **Scale.** A positive scale per axis is honoured (each scaled attachment gets
  its own copy of the field with `b3HeightFieldDef.scale`). A zero, negative
  (mirrored) or sheared scale cannot be expressed: the map gets no collision and
  the server prints one error.
- **Filters and lifetime.** Layer and mask changes reach every live shape, the
  hidden ones included (upstream left live shapes on the old filter until they were
  rebuilt; that is fixed for all shapes). Collision exceptions are filter joints on
  the owner bodies, which do not reach a hidden body, so height-map shapes enable
  Box3D's custom filtering and the space's filter callback applies the exceptions;
  adding or removing an exception rebuilds the hidden bodies so live contacts follow.
  A disabled shape slot, a removed shape, a space change (or no space), a changed
  map and a freed body all destroy the hidden body; nothing is leaked.
- **Quantisation.** Box3D quantises each field to 16 bits over its own minimum and
  maximum height (about 0.0001 m per step for a 6 m range). Neighbouring fields only
  line up exactly when they share one global range, which the server does not yet
  offer.
- **Not covered by a test:** a height map on an `Area3D`, and
  `get_closest_point_to_object_volume` (it now includes the hidden bodies, but it is
  not reachable from GDScript).

The tests are `server_tests/tests/heightmap_*_test.gd`.

## Not supported

These server methods report an error or do nothing:

| Area | Methods | Behaviour |
|---|---|---|
| Cone-twist joint | `_joint_make_cone_twist`, `_cone_twist_joint_set_param` / `_get_param` | make: `ERR_FAIL_MSG` ("ConeTwistJoint3D is not supported"); params: no-op, get returns 0 |
| 6DOF joint | `_joint_make_generic_6dof`, `_generic_6dof_joint_set_param` / `_get_param` / `_set_flag` / `_get_flag` | make: `ERR_FAIL_MSG` ("Generic6DOFJoint3D is not supported"); the rest: no-op, gets return 0 or false |
| Soft bodies | `_soft_body_create` and every `_soft_body_*` | create: `ERR_FAIL_V_MSG(RID())` ("SoftBody3D is not supported"); the rest: no-op, gets return defaults |
| Custom shapes | `_custom_shape_create` | `ERR_FAIL_V_MSG(RID())` ("custom shapes are not supported") |
| Debug contacts | `_space_set_debug_contacts`, `_space_get_contacts`, `_space_get_contact_count` | no-op; empty array and 0 |
| Editor picking | `_body_set_ray_pickable`, `_area_set_ray_pickable` | no-op |
| No Box3D equivalent | `_shape_set_margin` / `_get_margin`, `_shape_set_custom_solver_bias` / `_get_custom_solver_bias`, `_body_set_user_flags` / `_get_user_flags`, `_body_set_contacts_reported_depth_threshold` / `_get` , `_joint_set_solver_priority` / `_get` | no-op; gets return 0 |
| Joint parameters | `HingeJoint3D` `BIAS`, `LIMIT_BIAS`, `LIMIT_SOFTNESS`, `LIMIT_RELAXATION`; `PinJoint3D` `IMPULSE_CLAMP`; most `SliderJoint3D` per-axis parameters | ignored with `WARN_PRINT_ONCE` |

Other documented differences, from godot-box3d's `docs/behavior-differences.md`:
`SeparationRayShape3D` works in queries and `body_test_motion` only; an
`Area3D` does not detect a body whose shape is a trimesh or heightmap; query
shapes must be convex; friction combines as `sqrt(a * b)` and restitution as
`max(a, b)`; non-uniform shape scale is not certified.

## Tests

[`../../server_tests/`](../../server_tests) is a headless Godot project with
`physics/3d/physics_engine = "Box3D Physics"`. It holds godot-box3d's 35 tests
plus `stock_nodes_test.gd` and the `heightmap_*_test.gd` files (see above). In the mbnb repo they run with
`tools/dev/locked.py godot -- python3 native/tests/run_server_tests.py`.
