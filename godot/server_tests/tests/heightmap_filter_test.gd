extends SceneTree

# WP-1025: the server steps a fixed 1/120 s per physics tick and the project runs at
# 120 ticks per second, so every frame count is twice its upstream value (same time).

# WP-1024: layers, masks, collision exceptions and disabled shape slots reach the hidden
# body behind a height map. Four flat maps (height 1, span -4..4), each tried twice: a
# first ball while the map should be ignored, then, after a live change, a second ball
# that must rest on it.
#   layer: map on layer 2 with mask 0 ignores a layer-1/mask-1 ball; set layer 1 -> rests.
#   mask:  map on layer 4 with mask 0 ignores it; set mask 1 -> rests (Godot's either-mask rule).
#   exception: a ball with an exception falls through; a ball already resting on the map
#          falls once it adds an exception (the live contact is dropped); a ball whose
#          exception is removed while it is still in the air rests.
#   disabled: CollisionShape3D.disabled -> falls; enabled -> rests.
# Queries obey the same rules: a ray with the map excluded, or with a mask that misses
# the map's layer, finds nothing.

const Common := preload("res://tests/heightmap_common.gd")
const CHANGE_FRAME: int = 180
const END_FRAME: int = 440

var frame: int = 0
var failures: int = 0
var layer_map: StaticBody3D
var mask_map: StaticBody3D
var exception_map: StaticBody3D
var disabled_map: StaticBody3D
var disabled_shape: CollisionShape3D
var first: Dictionary = {}
var second: Dictionary = {}
var resting: RigidBody3D
var released: RigidBody3D


func _initialize() -> void:
	layer_map = _map(Vector3(0, 0, 0))
	layer_map.collision_layer = 2
	layer_map.collision_mask = 0
	mask_map = _map(Vector3(20, 0, 0))
	mask_map.collision_layer = 4
	mask_map.collision_mask = 0
	exception_map = _map(Vector3(40, 0, 0))
	disabled_map = _map(Vector3(60, 0, 0))
	disabled_shape = disabled_map.get_child(0) as CollisionShape3D
	disabled_shape.disabled = true

	first["layer"] = Common.ball(root, Vector3(0, 2, 0), 0.3)
	first["mask"] = Common.ball(root, Vector3(20, 2, 0), 0.3)
	var excepted: RigidBody3D = Common.ball(root, Vector3(40, 2, 0), 0.3)
	excepted.add_collision_exception_with(exception_map)
	first["exception"] = excepted
	first["disabled"] = Common.ball(root, Vector3(60, 2, 0), 0.3)
	resting = Common.ball(root, Vector3(38, 2, -2), 0.3)


func _physics_process(_delta: float) -> bool:
	frame += 1
	if frame == 3:
		var space: PhysicsDirectSpaceState3D = root.get_world_3d().direct_space_state
		var excluded: Array[RID] = [exception_map.get_rid()]
		_check("a ray hits a map normally", not Common.ray_down(space, 41, 1).is_empty())
		_check(
			"a ray with the map excluded misses it",
			Common.ray_down(space, 41, 1, excluded).is_empty()
		)
		_check(
			"a ray whose mask misses the map's layer misses it",
			Common.ray_down(space, 41, 1, [] as Array[RID], 8).is_empty()
		)
	if frame == CHANGE_FRAME:
		for key: String in first:
			_check(
				"%s: the first ball falls past the ignored map" % key,
				(first[key] as RigidBody3D).global_position.y < -1.0
			)
		layer_map.collision_layer = 1
		mask_map.collision_mask = 1
		disabled_shape.disabled = false
		second["layer"] = Common.ball(root, Vector3(1, 2, 1), 0.3)
		second["mask"] = Common.ball(root, Vector3(21, 2, 1), 0.3)
		_check(
			(
				"exception: a ball rests on the map before its exception (y = %.4f)"
				% resting.global_position.y
			),
			absf(resting.global_position.y - 1.3) < 0.03
		)
		resting.add_collision_exception_with(exception_map)
		released = Common.ball(root, Vector3(41, 2, 1), 0.3)
		released.add_collision_exception_with(exception_map)
		second["exception"] = released
		second["disabled"] = Common.ball(root, Vector3(61, 2, 1), 0.3)
	if frame == CHANGE_FRAME + 20:
		_check(
			"exception: the released ball is still above the map", released.global_position.y > 1.5
		)
		released.remove_collision_exception_with(exception_map)
	if frame == END_FRAME:
		_check(
			"exception: the resting ball fell through once it added the exception",
			resting.global_position.y < -1.0
		)
		for key: String in second:
			var y: float = (second[key] as RigidBody3D).global_position.y
			_check(
				"%s: after the change a second ball rests on the map (y = %.4f)" % [key, y],
				absf(y - 1.3) < 0.03
			)
		_finish()
	return false


func _map(at: Vector3) -> StaticBody3D:
	return Common.static_body(root, Common.flat(9, 1.0), Transform3D(Basis(), at), Transform3D())


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1


func _finish() -> void:
	if failures == 0:
		print("RESULT: PASS - filters reach hidden height-map bodies")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
