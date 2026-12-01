extends SceneTree

# WP-1024: the hidden body behind a height map follows its owner.
#   1. An AnimatableBody3D (kinematic, sync_to_physics) with a flat map (height 0, span
#      -4..4) first rises 1.2 m over 120 frames, lifting a resting ball with it; then it
#      moves +3.6 m in x and turns 30 degrees about Y. Afterwards rays hit where the map
#      now is (also at a turned corner) and miss where it was. The hidden body is static
#      (Box3D allows height fields on static bodies only), so it follows by teleport and
#      has no velocity: a body resting on it is pushed up, but not carried sideways.
#   2. A StaticBody3D with the ramp map is teleported (global_position set): rays hit the
#      ramp at its new place, at the source height, and miss the old place.

const Common := preload("res://tests/heightmap_common.gd")
const RISE_START: int = 60
const RISE_FRAMES: int = 120
const RISE_STEP: float = 0.01
const MOVE_START: int = RISE_START + RISE_FRAMES + 30
const MOVE_FRAMES: int = 120
const MOVE_STEP: float = 0.03
const TURN: float = 30.0

var frame: int = 0
var failures: int = 0
var platform: AnimatableBody3D
var rider: RigidBody3D
var rider_start: Vector3
var teleported: StaticBody3D


func _initialize() -> void:
	platform = AnimatableBody3D.new()
	var field: CollisionShape3D = CollisionShape3D.new()
	field.shape = Common.flat(9, 0.0)
	platform.add_child(field)
	root.add_child(platform)
	rider = Common.ball(root, Vector3(0.5, 1, 0.5), 0.3)

	teleported = Common.static_body(
		root, Common.ramp(), Transform3D(Basis(), Vector3(30, 0, 0)), Transform3D()
	)


func _physics_process(_delta: float) -> bool:
	frame += 1
	if frame == RISE_START:
		rider_start = rider.global_position
	if frame > RISE_START and frame <= RISE_START + RISE_FRAMES:
		platform.position.y += RISE_STEP
	if frame == MOVE_START:
		var lifted: Vector3 = rider.global_position - rider_start
		print("rider moved ", lifted, " while the platform rose 1.2 m")
		_check("the rising map lifted the resting ball 1.2 m", absf(lifted.y - 1.2) < 0.05)
	if frame > MOVE_START and frame <= MOVE_START + MOVE_FRAMES:
		platform.position.x += MOVE_STEP
		platform.rotation.y += deg_to_rad(TURN) / MOVE_FRAMES
	if frame == 10:
		teleported.global_position = Vector3(30, 2, 20)
	if frame == 12:
		_check_teleported()
	if frame == MOVE_START + MOVE_FRAMES + 30:
		_check_platform()
		_finish()
	return false


func _check_platform() -> void:
	var space: PhysicsDirectSpaceState3D = root.get_world_3d().direct_space_state
	var top: float = platform.global_position.y
	var skip: Array[RID] = [rider.get_rid()]
	var centre: Dictionary = Common.ray_down(
		space, platform.global_position.x, platform.global_position.z, skip
	)
	_check(
		(
			"after moving, a ray hits the platform's map at its new centre (y = %.4f, expected %.4f)"
			% [(centre.get("position", Vector3.INF) as Vector3).y, top]
		),
		(
			not centre.is_empty()
			and centre["collider"] == platform
			and absf((centre["position"] as Vector3).y - top) <= Common.HEIGHT_TOLERANCE
		)
	)
	var corner: Vector3 = platform.global_transform * Vector3(3.8, 0, 3.8)
	var corner_hit: Dictionary = Common.ray_down(space, corner.x, corner.z, skip)
	_check(
		"and near its turned corner (%.2f, %.2f)" % [corner.x, corner.z],
		not corner_hit.is_empty() and corner_hit["collider"] == platform
	)
	var beside: Vector3 = platform.global_transform * Vector3(4.4, 0, 0)
	_check(
		"and misses just outside its turned edge",
		Common.ray_down(space, beside.x, beside.z, skip).is_empty()
	)
	_check("and misses where it started (-3, -3)", Common.ray_down(space, -3, -3, skip).is_empty())


func _check_teleported() -> void:
	var space: PhysicsDirectSpaceState3D = root.get_world_3d().direct_space_state
	var worst: float = 0.0
	var missed: int = 0
	for s: Vector2 in [Vector2(0, 0), Vector2(-3, 2), Vector2(3.5, -3.5)]:
		var hit: Dictionary = Common.ray_down(space, 30 + s.x, 20 + s.y)
		if hit.is_empty() or hit["collider"] != teleported:
			missed += 1
			continue
		worst = maxf(
			worst, absf((hit["position"] as Vector3).y - (2.0 + Common.ramp_height(s.x, s.y)))
		)
	_check(
		(
			"a teleported StaticBody3D's map is hit at its new place (worst error %.6f, %d missed)"
			% [worst, missed]
		),
		missed == 0 and worst <= Common.HEIGHT_TOLERANCE
	)
	_check("and missed at its old place", Common.ray_down(space, 30, 0).is_empty())


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1


func _finish() -> void:
	if failures == 0:
		print("RESULT: PASS - hidden height-map bodies follow their owners")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
