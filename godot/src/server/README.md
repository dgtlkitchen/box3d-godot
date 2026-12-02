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
- **Changed by WP-1025:** the fixed step, the settings of physics spec §4, a
  fixed iteration order, the `run_on_separate_thread` check and the world shared
  with `Box3DWorld`. See [Stepping](#stepping-wp-1025) and
  [One world with the Box3D* nodes](#one-world-with-the-box3d-nodes-wp-1025).
- **Changed by WP-1029:** the weld, joints anchored to the world, break thresholds,
  the slider motor and spaces freed during their own step. See
  [Joints](#joints-wp-1029).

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

Node shapes in a shared world use the same packing; see
[One world with the Box3D* nodes](#one-world-with-the-box3d-nodes-wp-1025).

## Stepping (WP-1025)

- **One fixed step per tick (TR-10, physics spec §4).** `_step()` ignores the
  delta Godot passes (it carries the tick rate and the time scale) and steps every
  active space once by `BOX3D_FIXED_STEP` = 1/120 s (`misc/box3d_globals.hpp`). At
  30 ticks per second (the TimeDirector's 0.25x) each tick is still one step of
  1/120 s. A script that moves a kinematic body by `speed * delta` therefore moves
  it 4x too far per step in slow motion; simulation code uses the fixed step.
- **Sub-steps and workers (W6).** `physics/box3d/substep_count` (default 2, a
  240 Hz solver) is read once. `physics/box3d/worker_count` (default 0 = physics
  spec §4: `max(1, logical cores - 2)`) is read when a space is created, so two
  `World3D`s can run with different counts. godot-box3d's fixed 4 sub-steps and
  its performance-core count are gone (`misc/box3d_cpu_topology.cpp` is no longer
  called). `SPACE_PARAM_SOLVER_ITERATIONS` reports the sub-step count.
- **Step control per space (W5).** The server singleton has four extra methods,
  callable from GDScript on `PhysicsServer3D` (for example a TimeDirector autoload
  passing `get_viewport().world_3d.space`):

  | Call | What it does |
  |---|---|
  | `space_set_step_held(space, held)` | A held space takes no automatic step. It stays active: its copy-back to nodes runs and its queries work. Releasing the hold takes no catch-up step; the space steps again from the next tick. |
  | `space_is_step_held(space)` | Whether the space is held. |
  | `space_step_ticks(space, n)` | Steps the space n times by the fixed step at once, each step followed by that space's copy-back (body state sync, `_integrate_forces`, `Area3D` events; `Box3DWorld` nodes are updated inside the step). Returns the number of steps taken (n; 0 for n <= 0 or when the server refuses to step). |
  | `space_get_step_count(space)` | Steps the space has taken since it was created, automatic and manual. |

  `space_step_ticks()` is refused with one error, and returns 0, inside the server's
  own step or flush: from a body's `_integrate_forces` or state callback, an
  `Area3D` monitor callback, or a `Box3DWorld` signal. It runs synchronously, so it
  works from `_physics_process` and from idle code; called from `_physics_process`
  on a space that is not held, that tick's automatic step still follows, so a
  script that drives a space by hand holds it first. The manual path calls the same
  space step as the automatic one, so the order of each step and its independence
  of the worker count are the same.

  **A space freed during its own step or copy-back (WP-1029 W5).** A callback of a
  step or copy-back may free a space, its own included: a `Box3DWorld` signal that
  frees a `World3D`, a body's `_integrate_forces`, an `Area3D` monitor. The RID is
  freed at once (the space can no longer be found, and is no longer stepped or
  copied back), but the object is deleted only when the outermost `_step()`,
  `_flush_queries()` or `space_step_ticks()` has returned, because the server's walk
  and the space's own step are still using it. `space_step_ticks()` stops after the
  step whose step or copy-back freed its space and returns the steps taken. Test:
  `server_tests/tests/space_free_in_step_test.gd`.

  **One body callback per step.** A space's body callbacks (force integration and
  state sync, which is where `RigidBody3D` calls `_integrate_forces` and takes its
  new pose) run only in the first copy-back after a step, plus once in the first
  copy-back after the space is created (it prepares the first step). A copy-back
  with no step before it drains `Area3D` events only. So a step is preceded by at
  most one `_integrate_forces`, and a force applied there acts on exactly one step.
  Two kinds of first step have none (WP-1029 W5): a body added to a space after
  that space's first copy-back takes its first step without one (the callbacks of
  the copy-back before it ran before the body existed), and so does every body of a
  space that is activated in the middle of a tick (its first step comes before its
  first copy-back). From then on there is exactly one before every step, in every
  case:
  - automatic steps at any tick rate (120 or 30 ticks per second): the callbacks
    run in each tick's `_flush_queries()`, after the previous tick's step;
  - held, with `space_step_ticks(space, 1)` on every tick or every few ticks: they
    run inside each manual call, right after its step; the next ticks'
    `_flush_queries()` run none until the space steps again;
  - `space_step_ticks(space, n)`: they run after each of the n steps.

  Forces applied from outside a callback (from `_physics_process`, for example
  `RigidBody3D.apply_central_force()`) build up until the next step uses them and
  are then cleared: during a hold, a force applied on each of k ticks acts on the
  next step k times over. A driver that holds a space applies forces from
  `_integrate_forces` or once per step. `PhysicsServer3D.space_set_active(space, false)`
  is not a hold: an inactive space is also skipped by `_flush_queries()`, so its
  nodes would stop following. The server as a whole stops with `set_active(false)`
  (Godot calls it when the `SceneTree` pauses).
- **`physics/3d/run_on_separate_thread` must be off (W4).** `_init()` checks it;
  when it is on the server prints one error ("Box3D Physics:
  physics/3d/run_on_separate_thread must be off ...") and never steps.
- **Tick order (W3).** One Godot physics tick on the main thread:
  1. `_sync()` (nothing), then `_flush_queries()`, the copy-back of the step that
     ended the previous tick: for each active space in RID order, if it stepped
     since its last copy-back, the bodies' force-integration and state-sync
     callbacks (a `RigidBody3D` node takes the pose of that step) in body RID
     order; then the `Area3D` monitor callbacks in Box3D's event order.
  2. The `SceneTree`'s `physics_frame` signal and every `_physics_process`, by
     `process_physics_priority`, then tree order. Manual `space_step_ticks()` calls
     made here step and copy back at once.
  3. `_end_sync()`, then `_step()`: for each active space that is not held, in RID
     order: the default area's gravity; area overrides and the server bodies'
     `pre_step()` in body RID order; each joined `Box3DWorld`'s `space_pre_step()`
     (its kinematic targets) in join order; `b3World_Step(1/120, sub-steps)`; the
     server reads its move and sensor events and caches contacts (body RID order);
     each joined `Box3DWorld`'s `space_post_step()` writes its node transforms and
     emits its contact, sensor, joint and sleep signals.

  So `RigidBody3D` and `Area3D` results of a tick's step reach their nodes at the
  start of the next tick (step 1), `Box3D*` node results and signals during the
  step itself (after every `_physics_process`), and a script sees a step's results
  in the next tick's `_physics_process`. The events of a step (Box3D's contact,
  sensor, body and joint event arrays) are readable from the end of that step until
  the next step of the same space begins, so a reader in the next tick's
  `_physics_process` (or right after a `space_step_ticks(space, 1)`) sees exactly
  one step's events. With `space_step_ticks(space, n > 1)` only the last step's
  events remain readable afterwards.
- **What decides the order bodies and shapes reach Box3D (W4).** Box3D's results
  depend only on the order of its API calls, never on the worker count. Godot
  creates server bodies, shapes and joints as nodes enter the tree, so scene-tree
  order decides creation order; `Box3D*` nodes create theirs the same way, in tree
  order under their `Box3DWorld`. Every walk the server does over its own objects
  is in RID order (`std::map` keyed by RID id: spaces, bodies, areas, bodies with
  collision exceptions); RID ids are handed out in creation order. godot-box3d
  walked godot-cpp `HashSet`s, which iterate in insertion order but move the last
  element into an erased slot, so their order was reproducible for the same call
  sequence but depended on removals; RID order states it outright. `server_tests/tests/worker_determinism_test.gd` runs one mixed scene
  four times side by side (1, 1, n, n workers) and compares a per-tick checksum of
  every body's transform; its "stream digest" line is the same in every process.

## One world with the Box3D* nodes (WP-1025)

When Box3D is the physics engine, a `Box3DWorld` does not create a `b3World`: it
joins the server space of its viewport (`get_world_3d().space`) when it enters the
tree, and leaves it (without destroying it) when it exits. Every `Box3DWorld` in a
viewport joins the same space; each handles only its own bodies. Under another
engine nothing changes: the node creates its own world as before.

- **The step is the server's.** `Box3DWorld.step()` does nothing and warns once;
  `auto_step` does nothing. The node's world-level solver settings (contact
  tuning, recycle distance, warm starting, continuous, maximum speed, sleep,
  hit-event and restitution settings, isotropic tolerance) are applied to the
  shared world when it joins; with two nodes, the last to join wins. Gravity comes
  from the space's default area, and the worker and sub-step counts from the
  settings above; the node's `gravity`, `worker_count`, `substep_count`,
  `async_step` and capacities do not apply.
- **User data (`../box3d_user_data.h`).** Box3D keeps one `void *userData` per
  body, shape and joint, and both sides read it back from events, contacts and
  queries. The server stores its pointers with bit 0 set, the nodes store theirs
  untagged, and every read goes through `box3d_server_object<T>()` or
  `box3d_node_object<T>()`, which return null for the other side. A space tags its
  `b3World`'s user data too, so `Box3DWorld::is_server_world()` can tell a shared
  world from a node's own.
- **What each side sees of the other.** A node raycast, cast or overlap that hits
  a server body reports no collider (`collider` is absent or null, like "the
  static world"). Godot rays, shape queries, `Area3D` and `body_test_motion` do
  not see node bodies. `RigidBody3D` contact reports list no node bodies, and a
  node body's contact signals name no server body. The two still collide. A `Box3DWorld`'s world-level `contact_began`,
  `contact_ended` and `contact_hit` signals cover only pairs with at least one of
  its own bodies (the other side may be a server body, reported as null); pairs of
  two server bodies, or of another `Box3DWorld`'s bodies, are not reported.
  **Decided (WP-1029 W5):** a `contact_ended` whose two shapes are both already
  destroyed is not reported by a shared world. Box3D's end event then carries only
  dangling shape ids, so the world cannot tell whose pair it was; a world of its own
  reports it with null bodies and shapes, because every pair there is its own. Nothing
  in the game connects to `contact_ended`, and the `Box3D*` nodes are retired (WP-1030,
  WP-1028), so the pairs are not remembered from begin time (as the server does for
  `Area3D` sensor pairs). A handler that needs the end of a contact whose bodies it
  destroys records the pair when it destroys them.
- **Collision layers (W8, TR-11).** The rule between a node shape and a server
  shape is Godot's: either mask holds the other's layer. Between two node shapes
  it stays Box3D's: both masks must hold the other's layer, as in a world of the
  node's own (physics spec §5's one-sided pair, `skater_ragdoll` / `rider_proxy`,
  still does not collide). How:
  - In a shared world a node shape's 32-bit layer and mask are packed exactly
    like a server shape's (`categoryBits = layer | mask << 32`, `maskBits = mask |
    layer << 32`, `Box3DWorld::to_world_filter`), so Box3D's bit test gives the
    either-mask rule for every pair.
  - Every node shape in a shared world enables custom filtering, and the space's
    filter vetoes a node–node pair unless both masks hold the other's layer (the
    low halves of the packed bits are the node's own layer and mask). A shared
    positive `collision_group` still collides, as in `b3ShouldShapesCollide`.
  - `collision_layer_high` / `collision_mask_high` cannot be carried (all 64 bits
    are used) and warn once if a high layer is set.
  - Node queries keep the low 32 bits of their mask and layer, which gives the old
    node-query result on packed node shapes, and "server layer in the query mask
    and server mask in the query layer" on server shapes.
  - `Box3DCharacterBody`'s mover queries keep their own filter: against a server
    shape they need both masks.
- **Box3D's one custom-filter slot (W8).** The space owns it
  (`Box3DSpace3D::shared_filter`) and routes each pair: two server objects get the
  collision exceptions of hidden height-map bodies; a pair with a node shape gets
  the node rule above and then the node binding's filter, which
  `Box3DContactRules` installs through `Box3DWorld::set_world_custom_filter()`
  instead of the world slot. Because every node shape enables custom filtering in
  a shared world, a no-collide rule of `Box3DContactRules` applies to every pair of
  its two materials, whether or not a shape opted in. Pre-solve, friction and
  restitution callbacks stay world-wide: a rules table's mixing reaches server
  contacts too.
- **Not covered by a test:** contact rules in a
  shared world, joints between a node body and a server body (there is no API for
  them), `Box3DCollisionShape.get_filter()`, which reports the packed halves
  in a shared world, and the dropped `contact_ended` above.

The tests are `server_tests/tests/shared_world_test.gd` (resting both ways, the
layer rules, queries, the ignored step, two `Box3DWorld`s and their contact
signals), `fixed_step_test.gd` (one step per tick, hold, step n),
`force_integration_test.gd` (one `_integrate_forces` per step for every driver),
`step_reentry_test.gd` and `worker_determinism_test.gd`. The server tests' project runs at 120 physics ticks
per second; six upstream tests count frames and now count twice as many (same
simulated time), each marked with a WP-1025 comment.

## Joints (WP-1029)

Scenes express joints with Godot's stock nodes plus a few calls on the server's own
API by the joint's RID (TR-16). Supported joints:

| Godot node | Box3D joint | What is supported |
|---|---|---|
| `PinJoint3D` | spherical joint | anchors; `BIAS` and `DAMPING` as its spring (`IMPULSE_CLAMP` warns once). Two bodies only. |
| `HingeJoint3D` | revolute joint | limits, motor (`MOTOR_TARGET_VELOCITY`, `MOTOR_MAX_IMPULSE` as the maximum torque); the bias, softness and relaxation parameters warn once. Two bodies only. |
| `SliderJoint3D` | prismatic joint | the linear limits; a motor by RID (below); every other parameter warns once. One or two bodies. |
| `Generic6DOFJoint3D`, fully locked | weld joint (rigid, 0 Hz) | every axis has its linear and angular limit enabled at lower = upper = 0, and no spring or motor: the node's defaults. One or two bodies. |
| `Generic6DOFJoint3D`, any other set-up | none | one error per make ("... not supported yet ... the other set-ups come with WP-1027"); the joint does nothing. |
| `ConeTwistJoint3D` | none | not supported (WP-1027). |

Every joint also takes Godot's "exclude nodes from collision" (`collideConnected`)
and the break thresholds below. Box3D's constraint tuning stays at its default (60 Hz,
damping ratio 2, as on the `Box3D*` joint nodes), so a weld is slightly soft: under
an 80 kg load dropped 0.25 m onto a scaffold deck it opens by at most 9 mm and
settles below 1 mm (`weld_joint_test.gd`).

- **One body: anchored to the world.** A `Joint3D` with only one body passes an empty
  body B and local frame B in world space. For the slider and the 6DOF weld the server
  then gives the joint its own shapeless static Box3D body at the origin, so the body
  is held to the world where the node is (the scaffold's base welds, the car rail).
  The anchor is destroyed with the joint. Pin and hinge still need two bodies.
- **The weld is checked again on every change.** Godot makes a 6DOF joint first and
  sends its parameters and flags afterwards, so the server starts from the node's
  defaults (locked) and builds or destroys the weld whenever the set-up starts or
  stops being fully locked. Parameters with no meaning for a weld (softness,
  restitution, damping, ERP, the motor and spring values while their flags are off)
  are stored and change nothing.
- **Break thresholds (W2).** By the joint's RID, on `PhysicsServer3D`:

  | Call | What it does |
  |---|---|
  | `joint_set_break_force(joint, newtons)`, `joint_get_break_force(joint)` | The force at which the joint breaks. 0 or less (the default) or infinite means never. |
  | `joint_set_break_torque(joint, newton_metres)`, `joint_get_break_torque(joint)` | The same for the torque. |
  | `joint_is_broken(joint)` | Whether the joint has broken. |
  | `joint_get_break_step(joint)` | The `space_get_step_count()` value of the step that broke it; 0 while intact. |
  | `space_get_broken_joints(space)` | The joints broken by the space's most recent step, in RID order (creation order). |

  The values belong to the RID: they may be set before the node has made its joint,
  and they survive Godot re-making it (a node's paths or bodies changing). Box3D
  measures each awake joint's constraint force and torque in every sub-step of a step
  and reports the joints that reach a threshold; right after that step, before any
  callback or signal runs, the space destroys those joints in RID order (waking their
  bodies) and records them. So a joint breaks on the step whose load reaches its
  threshold (the reaction can lag the load by one step) and never before, on the same
  step with any worker count, and its bodies move apart from the next step. A broken
  joint stays broken for the life of its RID; re-making it does not mend it (a new
  joint node does). Setting a threshold does not wake a sleeping joint: Box3D checks
  awake joints only, so a resting scaffold is checked again when something wakes it.
  Like other events, the list of a step is readable until the space's next step; after
  `space_step_ticks(space, n > 1)` read `joint_get_break_step()` instead. Tests:
  `joint_break_test.gd` (A2), `weld_joint_test.gd` (A1), `weld_unsupported_test.gd`.
- **Slider motor (W3).** By the joint's RID, on `PhysicsServer3D`:

  | Call | What it does |
  |---|---|
  | `slider_joint_set_motor_enabled(joint, enabled)`, `slider_joint_is_motor_enabled(joint)` | Switches the motor. |
  | `slider_joint_set_motor_target_velocity(joint, velocity)`, `..._get_...` | The target speed in m/s of body B relative to body A along the slide axis (the joint's X). |
  | `slider_joint_set_motor_max_force(joint, newtons)`, `..._get_...` | The most force the motor uses (0 by default: a motor with no force does nothing). |

  Like the thresholds, the values belong to the RID and wake the joint's bodies when
  changed on a live joint. **Sign:** Box3D's prismatic motor drives body B relative to
  body A; with one body, body B is the world, so a positive target moves the body
  along the joint's **-X**, exactly as a `Box3DSliderJoint` node with only `body_a`
  does (checked side by side in `slider_motor_test.gd`, which also lifts 50 kg at
  2 m/s within 0.01 m/s).

  **Why an API call on the `SliderJoint3D`'s RID, not a 6DOF linear motor on one free
  axis (W3):** Godot's `SliderJoint3D` has no motor parameter, but the rail it carries
  (a slide axis plus linear limits) is exactly Box3D's prismatic joint, so the motor
  is the only missing piece; the authoring component that sets break thresholds
  (WP-1030) sets it the same way. The 6DOF route would turn W1's rule ("fully locked
  is a weld, anything else is an error") into a second, partial 6DOF mapping (one free
  linear axis with its limits, a motor and its sign, frames turned to put that axis on
  Box3D's X), which is WP-1027's job ("the `Generic6DOFJoint3D` set-ups beyond the
  fully locked weld"). What it costs: a motorised scene needs our server API, so under
  another physics engine its slider has no motor.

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
| 6DOF joint, not fully locked | `_joint_make_generic_6dof` and its parameters and flags | no Box3D joint, one `ERR_PRINT` per make ("this Generic6DOFJoint3D set-up is not supported yet ... WP-1027"); values are stored and read back. The fully locked set-up is a weld ([Joints](#joints-wp-1029)). |
| Soft bodies | `_soft_body_create` and every `_soft_body_*` | create: `ERR_FAIL_V_MSG(RID())` ("SoftBody3D is not supported"); the rest: no-op, gets return defaults |
| Custom shapes | `_custom_shape_create` | `ERR_FAIL_V_MSG(RID())` ("custom shapes are not supported") |
| Debug contacts | `_space_set_debug_contacts`, `_space_get_contacts`, `_space_get_contact_count` | no-op; empty array and 0 |
| Editor picking | `_body_set_ray_pickable`, `_area_set_ray_pickable` | no-op |
| No Box3D equivalent | `_shape_set_margin` / `_get_margin`, `_shape_set_custom_solver_bias` / `_get_custom_solver_bias`, `_body_set_user_flags` / `_get_user_flags`, `_body_set_contacts_reported_depth_threshold` / `_get` , `_joint_set_solver_priority` / `_get` | no-op; gets return 0 |
| Joint parameters | `HingeJoint3D` `BIAS`, `LIMIT_BIAS`, `LIMIT_SOFTNESS`, `LIMIT_RELAXATION`; `PinJoint3D` `IMPULSE_CLAMP`; every `SliderJoint3D` parameter but the two linear limits | ignored with `WARN_PRINT_ONCE` |
| One-body pin and hinge | `_joint_make_pin`, `_joint_make_hinge(_simple)` with an empty body B | pin: no joint until both bodies are set; hinge: `ERR_FAIL_NULL` (slider and 6DOF weld support one body) |

Other documented differences, from godot-box3d's `docs/behavior-differences.md`:
`SeparationRayShape3D` works in queries and `body_test_motion` only; an
`Area3D` does not detect a body whose shape is a trimesh or heightmap; query
shapes must be convex; friction combines as `sqrt(a * b)` and restitution as
`max(a, b)`; non-uniform shape scale is not certified.

## Tests

[`../../server_tests/`](../../server_tests) is a headless Godot project with
`physics/3d/physics_engine = "Box3D Physics"`. It holds godot-box3d's 35 tests
plus `stock_nodes_test.gd`, the `heightmap_*_test.gd` files, the WP-1025 tests and
the WP-1029 tests (`weld_joint_test.gd`, `weld_unsupported_test.gd`,
`joint_break_test.gd`, `slider_motor_test.gd`, `space_free_in_step_test.gd`; see
above). In the mbnb repo they run with
`tools/dev/locked.py godot -- python3 native/tests/run_server_tests.py`.
