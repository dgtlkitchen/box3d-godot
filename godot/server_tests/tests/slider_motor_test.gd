extends SceneTree

# WP-1029 W3 and A3: the motor of a SliderJoint3D, set through PhysicsServer3D on the
# joint's RID (slider_joint_set_motor_*; Godot's SliderJointParam has no motor).
#
# Each SliderJoint3D here has one body (node_a), so it slides along the world, the way
# the motorised car rail of game/content/prefabs/vehicles/car_moving.tscn does. Box3D's
# prismatic motor drives body B's speed relative to body A along the slide axis (the
# joint's X); body B is the world here, so a target of -v moves the body along +X at v.
# - "lift": a 50 kg box on a vertical slider (the joint's X turned to world +Y), target
#   -2 m/s, at most 2000 N: the box rises at 2 m/s against gravity (490 N). A3: from tick
#   30 (0.25 s) to tick 120 its speed along the axis stays within 0.01 m/s of 2 m/s,
#   short of the 100 m limit. The motor is set before the node makes the joint.
# - "weak": the same at most 300 N, less than the weight: the box sinks.
# - "server" and "node": a horizontal server slider and a Box3DSliderJoint node in a
#   Box3DWorld (one body, no gravity), both with target 3 m/s: they move the same way at
#   the same speed, so a scene converted from the node keeps its direction (WP-1030).
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.

const TICKS: int = 120
const HOLD_FROM: int = 30
const LIFT_SPEED: float = 2.0
const TOLERANCE: float = 0.01
const SIDE_SPEED: float = 3.0

var failures: int = 0
var frame: int = 0
var lift: RigidBody3D
var weak: RigidBody3D
var side: RigidBody3D
var side_joint: SliderJoint3D
var node_body: Node3D
var lift_joint: SliderJoint3D
var worst_lift_error: float = 0.0
var reached_at: int = -1


func _initialize() -> void:
	var up: Basis = Basis(Vector3(0, 0, 1), PI / 2.0)  # the joint's X along world +Y
	lift = _box(Vector3(-3, 1, 0), 50.0, 1.0)
	lift_joint = _slider(lift, up, -LIFT_SPEED, 2000.0)
	weak = _box(Vector3(0, 1, 0), 50.0, 1.0)
	_slider(weak, up, -LIFT_SPEED, 300.0)
	side = _box(Vector3(3, 1, 0), 50.0, 0.0)
	side_joint = _slider(side, Basis(), SIDE_SPEED, 1000.0)

	var world: Node3D = ClassDB.instantiate(&"Box3DWorld") as Node3D
	root.add_child(world)
	node_body = ClassDB.instantiate(&"Box3DBody") as Node3D
	node_body.set(&"body_type", 2)
	node_body.set(&"shape_type", 0)
	node_body.set(&"box_size", Vector3(0.5, 0.5, 0.5))
	node_body.set(&"gravity_scale", 0.0)
	node_body.position = Vector3(3, 1, 4)
	world.add_child(node_body)
	var node_joint: Node3D = ClassDB.instantiate(&"Box3DSliderJoint") as Node3D
	node_joint.position = node_body.position
	world.add_child(node_joint)
	node_joint.set(&"body_a", node_joint.get_path_to(node_body))
	node_joint.set(&"limit_enabled", true)
	node_joint.set(&"lower_limit", -100.0)
	node_joint.set(&"upper_limit", 100.0)
	node_joint.set(&"motor_enabled", true)
	node_joint.set(&"motor_speed", SIDE_SPEED)
	node_joint.set(&"max_motor_force", 1000.0)


func _box(at: Vector3, mass: float, gravity: float) -> RigidBody3D:
	var body: RigidBody3D = RigidBody3D.new()
	var shape: CollisionShape3D = CollisionShape3D.new()
	var box: BoxShape3D = BoxShape3D.new()
	box.size = Vector3(0.5, 0.5, 0.5)
	shape.shape = box
	body.add_child(shape)
	body.mass = mass
	body.gravity_scale = gravity
	body.position = at
	root.add_child(body)
	return body


func _slider(body: RigidBody3D, basis: Basis, target: float, max_force: float) -> SliderJoint3D:
	var joint: SliderJoint3D = SliderJoint3D.new()
	joint.transform = Transform3D(basis, body.position)
	joint.set_param(SliderJoint3D.PARAM_LINEAR_LIMIT_UPPER, 100.0)
	joint.set_param(SliderJoint3D.PARAM_LINEAR_LIMIT_LOWER, -100.0)
	root.add_child(joint)
	joint.node_a = joint.get_path_to(body)
	# Set on the RID before the node has made its joint: the values belong to the RID.
	var rid: RID = joint.get_rid()
	PhysicsServer3D.call(&"slider_joint_set_motor_target_velocity", rid, target)
	PhysicsServer3D.call(&"slider_joint_set_motor_max_force", rid, max_force)
	PhysicsServer3D.call(&"slider_joint_set_motor_enabled", rid, true)
	return joint


func _physics_process(_delta: float) -> bool:
	frame += 1
	if reached_at < 0 and absf(lift.linear_velocity.y - LIFT_SPEED) < TOLERANCE:
		reached_at = frame
	if frame >= HOLD_FROM:
		worst_lift_error = maxf(worst_lift_error, absf(lift.linear_velocity.y - LIFT_SPEED))
	if frame < TICKS:
		return false
	var rid: RID = lift_joint.get_rid()
	_check(
		(
			"the motor settings read back (%s, %.1f m/s, %.0f N)"
			% [
				PhysicsServer3D.call(&"slider_joint_is_motor_enabled", rid),
				PhysicsServer3D.call(&"slider_joint_get_motor_target_velocity", rid),
				PhysicsServer3D.call(&"slider_joint_get_motor_max_force", rid),
			]
		),
		(
			bool(PhysicsServer3D.call(&"slider_joint_is_motor_enabled", rid))
			and (
				float(PhysicsServer3D.call(&"slider_joint_get_motor_target_velocity", rid))
				== -LIFT_SPEED
			)
			and float(PhysicsServer3D.call(&"slider_joint_get_motor_max_force", rid)) == 2000.0
		)
	)
	_check(
		(
			"lift: rises at %.1f m/s within %.2f m/s from tick %d (worst error %.5f m/s, now %.4f m/s)"
			% [LIFT_SPEED, TOLERANCE, HOLD_FROM, worst_lift_error, lift.linear_velocity.y]
		),
		worst_lift_error < TOLERANCE
	)
	_check(
		"lift: first within tolerance at tick %d" % reached_at,
		reached_at > 0 and reached_at <= HOLD_FROM
	)
	var risen: float = lift.global_position.y - 1.0
	_check(
		"lift: rose %.3f m, short of the limit, and stayed on its axis" % risen,
		risen > 1.5 and risen < 100.0 and absf(lift.global_position.x + 3.0) < 0.001
	)
	_check(
		"weak: 300 N cannot lift 50 kg, the box sinks (vy %.3f)" % weak.linear_velocity.y,
		weak.linear_velocity.y < -0.5
	)
	var node_velocity: Vector3 = node_body.call(&"get_linear_velocity")
	_check(
		(
			"server and node sliders move the same way (server vx %.4f, node vx %.4f)"
			% [side.linear_velocity.x, node_velocity.x]
		),
		(
			absf(side.linear_velocity.x - node_velocity.x) < TOLERANCE
			and absf(absf(side.linear_velocity.x) - SIDE_SPEED) < TOLERANCE
		)
	)
	PhysicsServer3D.call(&"slider_joint_set_motor_enabled", side_joint.get_rid(), false)
	_check(
		"a motor switched off reads back off",
		not bool(PhysicsServer3D.call(&"slider_joint_is_motor_enabled", side_joint.get_rid()))
	)
	if failures == 0:
		print("RESULT: PASS - the slider motor reaches and holds its target speed")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
	return false


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1
