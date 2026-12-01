extends SceneTree

# WP-1024: a HeightMapShape3D is where Godot puts it.
#   1. A flat 9 x 9 map (span -4..4, height 1) holds balls at its centre, near each of
#      its four edges and near two corners; balls just outside the span fall past it.
#   2. Rays on a ramp map hit the source height within HEIGHT_TOLERANCE.
#   3. The same ramp as a CollisionShape3D child with an offset and a rotation, and with
#      an offset, a rotation and a positive non-uniform scale, on a rotated body: rays hit
#      body * shape * (u, h(u, v), v) within HEIGHT_TOLERANCE.

const Common := preload("res://tests/heightmap_common.gd")
const SETTLE_FRAMES: int = 180
const BALL_RADIUS: float = 0.2

var frame: int = 0
var failures: int = 0
var inside: Array[RigidBody3D] = []
var outside: Array[RigidBody3D] = []
var ramp_body: StaticBody3D
var turned_body: StaticBody3D
var plain_child: Transform3D
var scaled_child: Transform3D


func _initialize() -> void:
	Common.static_body(root, Common.flat(9, 1.0), Transform3D(), Transform3D())
	var points: Array[Vector2] = [
		Vector2(0, 0),
		Vector2(-3.7, 0),
		Vector2(3.7, 0),
		Vector2(0, -3.7),
		Vector2(0, 3.7),
		Vector2(-3.7, -3.7),
		Vector2(3.7, 3.7),
	]
	for p: Vector2 in points:
		inside.append(Common.ball(root, Vector3(p.x, 2, p.y), BALL_RADIUS))
	for p: Vector2 in [Vector2(4.5, 0), Vector2(0, -4.5)]:
		outside.append(Common.ball(root, Vector3(p.x, 2, p.y), BALL_RADIUS))

	ramp_body = Common.static_body(
		root, Common.ramp(), Transform3D(Basis(), Vector3(40, 0, 0)), Transform3D()
	)

	# One rotated body with two ramp children: offset + rotation, and offset + rotation
	# + scale (2, 0.5, 1.5).
	turned_body = Common.static_body(
		root,
		Common.ramp(),
		Transform3D(Basis(Vector3.UP, deg_to_rad(30.0)), Vector3(80, 0, 0)),
		Transform3D(Basis(Vector3.UP, deg_to_rad(90.0)), Vector3(-10, 1, 2))
	)
	plain_child = (turned_body.get_child(0) as CollisionShape3D).transform
	var scaled: CollisionShape3D = CollisionShape3D.new()
	scaled.shape = Common.ramp()
	scaled.transform = Transform3D(
		Basis(Vector3.UP, deg_to_rad(-45.0)).scaled_local(Vector3(2, 0.5, 1.5)), Vector3(12, 2, -3)
	)
	scaled_child = scaled.transform
	turned_body.add_child(scaled)


func _physics_process(_delta: float) -> bool:
	frame += 1
	if frame == 3:
		_check_rays()
	if frame == SETTLE_FRAMES:
		for ball: RigidBody3D in inside:
			var p: Vector3 = ball.global_position
			_check(
				(
					"a ball at (%.1f, %.1f) inside the span rests on height 1 (y = %.4f)"
					% [p.x, p.z, p.y]
				),
				absf(p.y - (1.0 + BALL_RADIUS)) < 0.03
			)
		for ball: RigidBody3D in outside:
			var p: Vector3 = ball.global_position
			_check("a ball at (%.1f, %.1f) outside the span falls past it" % [p.x, p.z], p.y < -1.0)
		_finish()
	return false


func _check_rays() -> void:
	var space: PhysicsDirectSpaceState3D = root.get_world_3d().direct_space_state
	var samples: Array[Vector2] = [
		Vector2(0, 0), Vector2(-3.5, -3.5), Vector2(3.5, -2), Vector2(-1, 3.9), Vector2(2.25, 1.75)
	]
	var worst: float = 0.0
	var missed: int = 0
	for s: Vector2 in samples:
		var hit: Dictionary = Common.ray_down(space, 40 + s.x, s.y)
		if hit.is_empty():
			missed += 1
			continue
		worst = maxf(worst, absf((hit["position"] as Vector3).y - Common.ramp_height(s.x, s.y)))
	_check(
		"rays on the ramp hit the source height (worst error %.6f, %d missed)" % [worst, missed],
		missed == 0 and worst <= Common.HEIGHT_TOLERANCE
	)
	_check_child_rays(space, plain_child, "offset and rotated child")
	_check_child_rays(space, scaled_child, "offset, rotated and scaled (2, 0.5, 1.5) child")


func _check_child_rays(space: PhysicsDirectSpaceState3D, child: Transform3D, label: String) -> void:
	var xform: Transform3D = turned_body.global_transform * child
	var worst: float = 0.0
	var missed: int = 0
	for s: Vector2 in [Vector2(0, 0), Vector2(-3.5, 3.5), Vector2(3.5, -3.5), Vector2(2, 1)]:
		var expected: Vector3 = xform * Vector3(s.x, Common.ramp_height(s.x, s.y), s.y)
		var hit: Dictionary = Common.ray_down(space, expected.x, expected.z)
		if hit.is_empty():
			missed += 1
			continue
		worst = maxf(worst, ((hit["position"] as Vector3) - expected).length())
	_check(
		(
			"rays on the %s hit body * shape * (u, h, v) (worst error %.6f, %d missed)"
			% [label, worst, missed]
		),
		missed == 0 and worst <= Common.HEIGHT_TOLERANCE
	)


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1


func _finish() -> void:
	if failures == 0:
		print("RESULT: PASS - height maps are placed like Godot's")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
