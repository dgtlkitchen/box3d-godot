extends SceneTree

# WP-1024: height maps the server refuses, each with one clear error (the runner checks
# that both errors are printed, see EXPECTED_ERRORS in native/tests/run_server_tests.py):
#   1. on a dynamic RigidBody3D: "HeightMapShape3D is only supported on static and
#      kinematic bodies", and the map has no collision; once the body is frozen as
#      kinematic, the map is created and hit;
#   2. with a mirrored (negative) scale: "negative (mirrored) or sheared scale", and no
#      collision; once the shape's transform is fixed to identity, the map is built at
#      once: rays hit it and a ball dropped on it comes to rest.

const Common := preload("res://tests/heightmap_common.gd")
const SETTLE_FRAMES: int = 180
const BALL_RADIUS: float = 0.2

var frame: int = 0
var failures: int = 0
var dynamic: RigidBody3D
var mirrored: StaticBody3D
var ball: RigidBody3D


func _initialize() -> void:
	dynamic = RigidBody3D.new()
	dynamic.gravity_scale = 0.0
	var field: CollisionShape3D = CollisionShape3D.new()
	field.shape = Common.flat(9, 1.0)
	dynamic.add_child(field)
	root.add_child(dynamic)

	mirrored = Common.static_body(
		root,
		Common.flat(9, 1.0),
		Transform3D(Basis(), Vector3(30, 0, 0)),
		Transform3D(Basis.from_scale(Vector3(-1, 1, 1)), Vector3())
	)


func _physics_process(_delta: float) -> bool:
	frame += 1
	var space: PhysicsDirectSpaceState3D = root.get_world_3d().direct_space_state
	if frame == 3:
		_check(
			"a height map on a dynamic RigidBody3D has no collision",
			Common.ray_down(space, 1, 1).is_empty()
		)
		_check(
			"a height map with a mirrored scale has no collision",
			Common.ray_down(space, 31, 1).is_empty()
		)
		dynamic.freeze_mode = RigidBody3D.FREEZE_MODE_KINEMATIC
		dynamic.freeze = true
		# Fix the refused map's scale: the stored transform must now be built.
		(mirrored.get_child(0) as CollisionShape3D).transform = Transform3D()
		# Off the ray at (31, 1) used above, so the ball cannot be the ray's hit.
		ball = Common.ball(root, Vector3(33, 4, 3), BALL_RADIUS)
	if frame == 6:
		var hit: Dictionary = Common.ray_down(space, 1, 1)
		_check(
			"frozen as kinematic, the same RigidBody3D's map is created and hit at height 1",
			(
				not hit.is_empty()
				and hit["collider"] == dynamic
				and absf((hit["position"] as Vector3).y - 1.0) <= Common.HEIGHT_TOLERANCE
			)
		)
		_check(
			"fixing the mirrored map's transform builds it: a ray hits it at height 1",
			_hits_at_height(space, 31, 1, 1.0)
		)
	if frame == SETTLE_FRAMES:
		var p: Vector3 = ball.global_position
		_check(
			"a ball dropped on the fixed mirrored map rests on it (y = %.4f)" % p.y,
			absf(p.y - (1.0 + BALL_RADIUS)) < 0.03
		)
		_finish()
	return false


func _hits_at_height(space: PhysicsDirectSpaceState3D, x: float, z: float, height: float) -> bool:
	var hit: Dictionary = Common.ray_down(space, x, z)
	return (
		not hit.is_empty()
		and absf((hit["position"] as Vector3).y - height) <= Common.HEIGHT_TOLERANCE
	)


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1


func _finish() -> void:
	if failures == 0:
		print("RESULT: PASS - refused height maps fail clearly")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
