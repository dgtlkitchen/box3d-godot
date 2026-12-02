extends SceneTree

# WP-1029 W1: a Generic6DOFJoint3D that is not fully locked makes no Box3D joint and
# prints one error naming WP-1027 (listed in run_server_tests.py's EXPECTED_ERRORS).
#
# Three boxes hang from the world by one Generic6DOFJoint3D each, gravity on:
# - "free_x": linear limit X switched off: unsupported, so the box falls;
# - "motor_y": a linear motor on Y: unsupported, so the box falls;
# - "relocked": configured locked, then unlocked (upper X limit 0.5) and locked again
#   before the first step: the weld is destroyed and built again, and the box hangs.
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.

const TICKS: int = 60

var failures: int = 0
var frame: int = 0
var boxes: Dictionary[String, RigidBody3D] = {}
var joints: Dictionary[String, Generic6DOFJoint3D] = {}


func _initialize() -> void:
	var x: float = -3.0
	for key: String in ["free_x", "motor_y", "relocked"]:
		var body: RigidBody3D = RigidBody3D.new()
		var shape: CollisionShape3D = CollisionShape3D.new()
		shape.shape = BoxShape3D.new()
		body.add_child(shape)
		body.position = Vector3(x, 5, 0)
		root.add_child(body)
		var joint: Generic6DOFJoint3D = Generic6DOFJoint3D.new()
		joint.position = Vector3(x, 5.5, 0)
		root.add_child(joint)
		joint.node_a = joint.get_path_to(body)
		boxes[key] = body
		joints[key] = joint
		x += 3.0
	joints["free_x"].set_flag_x(Generic6DOFJoint3D.FLAG_ENABLE_LINEAR_LIMIT, false)
	joints["motor_y"].set_flag_y(Generic6DOFJoint3D.FLAG_ENABLE_LINEAR_MOTOR, true)


func _physics_process(_delta: float) -> bool:
	frame += 1
	if frame == 1:
		# The joints are configured now: these reach the server's live joint.
		joints["relocked"].set_param_x(Generic6DOFJoint3D.PARAM_LINEAR_UPPER_LIMIT, 0.5)
		joints["relocked"].set_param_x(Generic6DOFJoint3D.PARAM_LINEAR_UPPER_LIMIT, 0.0)
	if frame < TICKS:
		return false
	for key: String in ["free_x", "motor_y"]:
		var y: float = boxes[key].global_position.y
		_check("%s: no joint, the box fell (y %.3f)" % [key, y], y < 4.0)
	var held: float = boxes["relocked"].global_position.y
	_check("relocked: the weld is back, the box hangs (y %.4f)" % held, absf(held - 5.0) < 0.01)
	var rid: RID = joints["free_x"].get_rid()
	_check(
		"an unsupported joint still reports the 6DOF type",
		PhysicsServer3D.joint_get_type(rid) == PhysicsServer3D.JOINT_TYPE_6DOF
	)
	if failures == 0:
		print("RESULT: PASS - unsupported Generic6DOFJoint3D set-ups make no joint")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
	return false


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1
