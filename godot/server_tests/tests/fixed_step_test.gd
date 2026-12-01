extends SceneTree

# WP-1025 W1, W5 and A1 (TR-10, physics spec §4): the server steps every active space
# exactly once per physics tick by 1/120 s and ignores Godot's delta; a held space
# takes no automatic step; space_step_ticks(space, n) takes exactly n steps, each
# followed by the copy-back to nodes.
#
# The step counter is a body in free fall with no damping: Box3D adds g * h on each
# of its sub-steps, so after n steps of 1/120 s its speed is n * g / 120 whatever the
# sub-step count. A step of Godot's delta at 30 ticks per second would add four
# times that per tick. The server's own space_get_step_count() must agree.
#   1. 120 ticks per second: 60 ticks give 60 steps.
#   2. 30 ticks per second (0.25x slow motion): 30 ticks give 30 steps.
#   3. Held: 20 ticks give 0 steps; RigidBody3D state and queries still work.
#   4. Held, space_step_ticks(space, 1) on each of 10 ticks: 10 steps, and after each
#      one the RigidBody3D's node has moved and _integrate_forces has run once.
#      space_step_ticks(space, 5) once: 5 steps.
#   5. A call from inside _integrate_forces (the server's flush) is refused.
#   6. Released: no catch-up, 40 ticks give 40 steps.
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.


class CountingBody:
	extends RigidBody3D

	var integrations: int = 0
	var try_reentrant_step: bool = false
	var reentrant_result: int = -1

	func _integrate_forces(_state: PhysicsDirectBodyState3D) -> void:
		integrations += 1
		if try_reentrant_step:
			try_reentrant_step = false
			reentrant_result = PhysicsServer3D.call(&"space_step_ticks", get_world_3d().space, 1)


const FIXED_STEP: float = 1.0 / 120.0

var failures: int = 0
var gravity: float = 0.0
var node_ball: Node3D
var rigid_ball: CountingBody
var space: RID
var frame: int = 0
var phase_start_frame: int = 0
var phase_start_steps: int = 0
var phase_start_server_steps: int = 0
var phase: int = 0
var manual_ok: bool = true
var phase_start_integrations: int = 0


func _initialize() -> void:
	gravity = float(ProjectSettings.get_setting("physics/3d/default_gravity"))
	space = root.get_world_3d().space
	var world: Node3D = ClassDB.instantiate(&"Box3DWorld") as Node3D
	root.add_child(world)
	node_ball = ClassDB.instantiate(&"Box3DBody") as Node3D
	node_ball.set(&"body_type", 2)
	node_ball.set(&"shape_type", 1)
	node_ball.set(&"can_sleep", false)
	node_ball.position = Vector3(0, 1000, 0)
	world.add_child(node_ball)
	# A server body falls by the same steps (no damping, no sleep).
	rigid_ball = CountingBody.new()
	var shape: CollisionShape3D = CollisionShape3D.new()
	shape.shape = SphereShape3D.new()
	rigid_ball.add_child(shape)
	rigid_ball.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	rigid_ball.linear_damp = 0.0
	rigid_ball.can_sleep = false
	rigid_ball.position = Vector3(10, 1000, 0)
	root.add_child(rigid_ball)
	Engine.physics_ticks_per_second = 120


func _steps() -> int:
	var velocity: Vector3 = node_ball.call(&"get_linear_velocity")
	return roundi(-velocity.y / (gravity * FIXED_STEP))


func _rigid_steps() -> int:
	return roundi(-rigid_ball.linear_velocity.y / (gravity * FIXED_STEP))


func _server_steps() -> int:
	return int(PhysicsServer3D.call(&"space_get_step_count", space))


func _physics_process(_delta: float) -> bool:
	frame += 1
	# Frame 1 runs before the first step; begin counting at frame 10.
	if frame == 10:
		_begin(1)
	elif phase == 1 and frame - phase_start_frame == 60:
		_expect("120 ticks per second: 60 ticks give 60 steps", 60)
		Engine.physics_ticks_per_second = 30
		_begin(2)
	elif phase == 2 and frame - phase_start_frame == 30:
		_expect("30 ticks per second: 30 ticks give 30 steps of 1/120 s", 30)
		Engine.physics_ticks_per_second = 120
		PhysicsServer3D.call(&"space_set_step_held", space, true)
		_check("the space reports the hold", PhysicsServer3D.call(&"space_is_step_held", space))
		_begin(3)
	elif phase == 3 and frame - phase_start_frame == 20:
		_expect("held: 20 ticks give 0 steps", 0)
		_check(
			"held: the RigidBody3D's state still matches the steps taken",
			_rigid_steps() == _steps()
		)
		var query: PhysicsRayQueryParameters3D = PhysicsRayQueryParameters3D.create(
			Vector3(10, 1100, 0), Vector3(10, 900, 0)
		)
		_check(
			"held: queries still work",
			(
				root.get_world_3d().direct_space_state.intersect_ray(query).get("collider")
				== rigid_ball
			)
		)
		_check(
			(
				"held: _integrate_forces ran %d times in 20 ticks with no step"
				% (rigid_ball.integrations - phase_start_integrations)
			),
			rigid_ball.integrations == phase_start_integrations
		)
		_begin(4)
	elif phase == 4 and frame - phase_start_frame <= 10:
		var y_before: float = rigid_ball.global_position.y
		var integrations_before: int = rigid_ball.integrations
		var taken: int = PhysicsServer3D.call(&"space_step_ticks", space, 1)
		if (
			taken != 1
			or rigid_ball.global_position.y >= y_before
			or rigid_ball.integrations != integrations_before + 1
			or _rigid_steps() != _steps()
		):
			manual_ok = false
		if frame - phase_start_frame == 10:
			_expect("held, space_step_ticks(space, 1) on 10 ticks: 10 steps", 10)
			# Counted across the tick boundaries too: Godot's own copy-back at the start
			# of each tick must add none (review 1, finding 1).
			_check(
				(
					"and _integrate_forces ran 10 times over those 10 ticks (%d)"
					% (rigid_ball.integrations - phase_start_integrations)
				),
				rigid_ball.integrations - phase_start_integrations == 10
			)
			_check(
				"after each manual step the RigidBody3D node moved and integrated once", manual_ok
			)
			_begin(5)
			var five: int = PhysicsServer3D.call(&"space_step_ticks", space, 5)
			_expect("space_step_ticks(space, 5) returns 5 and takes 5 steps", 5)
			_check("and returns 5", five == 5)
			rigid_ball.try_reentrant_step = true
			_begin(6)
			PhysicsServer3D.call(&"space_step_ticks", space, 1)
			_expect("a call from inside _integrate_forces adds no step", 1)
			_check(
				"and is refused (returned %d)" % rigid_ball.reentrant_result,
				rigid_ball.reentrant_result == 0
			)
			PhysicsServer3D.call(&"space_set_step_held", space, false)
			_begin(7)
	elif phase == 7 and frame - phase_start_frame == 40:
		_expect("released, no catch-up: 40 ticks give 40 steps", 40)
		_check(
			"the RigidBody3D took the same steps (%d / %d)" % [_rigid_steps(), _steps()],
			_rigid_steps() == _steps()
		)
		_finish()
	return false


func _begin(p_phase: int) -> void:
	phase = p_phase
	phase_start_frame = frame
	phase_start_steps = _steps()
	phase_start_server_steps = _server_steps()
	phase_start_integrations = rigid_ball.integrations


func _expect(what: String, steps: int) -> void:
	var taken: int = _steps() - phase_start_steps
	var counted: int = _server_steps() - phase_start_server_steps
	_check(
		"%s (took %d, server count %d)" % [what, taken, counted],
		taken == steps and counted == steps
	)


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1


func _finish() -> void:
	if failures == 0:
		print("RESULT: PASS - one fixed step per tick, hold and step-n")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
