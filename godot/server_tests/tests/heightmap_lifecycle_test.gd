extends SceneTree

# WP-1024: no hidden height-map body outlives its attachment. The Box3D body count
# (PhysicsServer3D.get_process_info(INFO_ACTIVE_OBJECTS), every body in every active
# space) is compared with a baseline:
#   - a StaticBody3D with one height map adds two bodies (the owner and its hidden body);
#   - removing the CollisionShape3D removes the hidden body, and the ray misses;
#   - adding it back restores it, and the ray hits;
#   - leaving the tree (no space) removes both; re-entering restores both, in place;
#   - moving it to another space (body_set_space) moves the hit there;
#   - changing the shape's map data while attached rebuilds it (the ray sees new heights);
#   - 50 create / free cycles end at the baseline.

const Common := preload("res://tests/heightmap_common.gd")
const CYCLES: int = 50

var frame: int = 0
var failures: int = 0
var baseline: int = 0
var body: StaticBody3D
var field: CollisionShape3D
var cycle: int = 0
var other_space: RID
var cycle_body: StaticBody3D
var step: int = 0


func _initialize() -> void:
	# A plain box body far away, so the space is in use before the baseline is read.
	var box: BoxShape3D = BoxShape3D.new()
	Common.static_body(root, box, Transform3D(Basis(), Vector3(0, -100, 0)), Transform3D())


func _physics_process(_delta: float) -> bool:
	frame += 1
	if frame == 13:
		baseline = _bodies()
		print("baseline: ", baseline, " bodies")
		body = Common.static_body(root, Common.flat(9, 1.0), Transform3D(), Transform3D())
		field = body.get_child(0) as CollisionShape3D
	elif frame == 15:
		_expect("a height-map body adds the owner and one hidden body", 2, true)
		body.remove_child(field)
	elif frame == 17:
		_expect("removing its CollisionShape3D removes the hidden body", 1, false)
		body.add_child(field)
	elif frame == 19:
		_expect("adding it back restores the hidden body", 2, true)
		root.remove_child(body)
	elif frame == 21:
		_expect("leaving the tree (no space) removes both", 0, false)
		root.add_child(body)
	elif frame == 23:
		_expect("re-entering the tree restores both, in place", 2, true)
		other_space = PhysicsServer3D.space_create()
		PhysicsServer3D.space_set_active(other_space, true)
		PhysicsServer3D.body_set_space(body.get_rid(), other_space)
	elif frame == 24:
		var there: Dictionary = Common.ray_down(
			PhysicsServer3D.space_get_direct_state(other_space), 1, 1
		)
		_check(
			"moved to another space (body_set_space), it is hit there and not here",
			(
				not there.is_empty()
				and there["collider"] == body
				and Common.ray_down(root.get_world_3d().direct_space_state, 1, 1).is_empty()
			)
		)
		PhysicsServer3D.body_set_space(body.get_rid(), root.get_world_3d().space)
		PhysicsServer3D.free_rid(other_space)
	elif frame == 25:
		var heights: PackedFloat32Array = PackedFloat32Array()
		heights.resize(81)
		heights.fill(3.0)
		(field.shape as HeightMapShape3D).map_data = heights
	elif frame == 27:
		var hit: Dictionary = Common.ray_down(root.get_world_3d().direct_space_state, 1, 1)
		_check(
			(
				"changing the map data while attached rebuilds it (hit y = %.4f)"
				% (hit.get("position", Vector3.INF) as Vector3).y
			),
			(
				not hit.is_empty()
				and absf((hit["position"] as Vector3).y - 3.0) <= Common.HEIGHT_TOLERANCE
			)
		)
		_expect_count("and leaves exactly one hidden body", 2)
		body.queue_free()
	elif frame == 29:
		_expect_count("freeing the body removes both", 0)
	elif frame > 29 and cycle < CYCLES:
		# One cycle per two frames: create, then free.
		if step == 0:
			cycle_body = Common.static_body(
				root, Common.flat(5, 0.0), Transform3D(Basis(), Vector3(cycle, 0, 0)), Transform3D()
			)
			step = 1
		else:
			cycle_body.queue_free()
			step = 0
			cycle += 1
	elif cycle == CYCLES and step == 0:
		step = 2
	elif step == 2:
		_expect_count(
			"after %d create / free cycles the body count is back at the baseline" % CYCLES, 0
		)
		_finish()
	return false


func _bodies() -> int:
	return PhysicsServer3D.get_process_info(PhysicsServer3D.INFO_ACTIVE_OBJECTS)


func _expect_count(what: String, extra: int) -> void:
	var count: int = _bodies() - baseline
	_check("%s (%d over the baseline, expected %d)" % [what, count, extra], count == extra)


func _expect(what: String, extra: int, hit_expected: bool) -> void:
	_expect_count(what, extra)
	var hit: Dictionary = Common.ray_down(root.get_world_3d().direct_space_state, 1, 1)
	var hit_ok: bool = (
		not hit.is_empty()
		and hit["collider"] == body
		and absf((hit["position"] as Vector3).y - 1.0) <= Common.HEIGHT_TOLERANCE
	)
	if hit_expected:
		_check("  and a ray hits the map at height 1", hit_ok)
	else:
		_check("  and a ray misses", hit.is_empty())


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1


func _finish() -> void:
	if failures == 0:
		print("RESULT: PASS - hidden height-map bodies live and die with their attachments")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
