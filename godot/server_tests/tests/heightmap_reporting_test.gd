extends SceneTree

# WP-1024: everything that hits a height map reports the REAL body, never the hidden Box3D
# body behind it. The StaticBody3D carries a box first (shape index 0, far away) and the
# flat height map second (shape index 1, height 1, span -4..4). Checked: intersect_ray,
# intersect_shape, get_rest_info, ShapeCast3D, RayCast3D, a
# CharacterBody3D standing on it and body_test_motion, and a RigidBody3D's reported contacts.

const Common := preload("res://tests/heightmap_common.gd")

var frame: int = 0
var failures: int = 0
var ground: StaticBody3D
var shape_cast: ShapeCast3D
var ray_cast: RayCast3D
var character: CharacterBody3D
var dropped: RigidBody3D


func _initialize() -> void:
	var box: BoxShape3D = BoxShape3D.new()
	box.size = Vector3(1, 1, 1)
	ground = Common.static_body(
		root, box, Transform3D(), Transform3D(Basis(), Vector3(30, -0.5, 30))
	)
	var field: CollisionShape3D = CollisionShape3D.new()
	field.shape = Common.flat(9, 1.0)
	ground.add_child(field)

	shape_cast = ShapeCast3D.new()
	var probe: SphereShape3D = SphereShape3D.new()
	probe.radius = 0.25
	shape_cast.shape = probe
	shape_cast.position = Vector3(-2, 5, 2)
	shape_cast.target_position = Vector3(0, -10, 0)
	root.add_child(shape_cast)

	ray_cast = RayCast3D.new()
	ray_cast.position = Vector3(2, 5, -2)
	ray_cast.target_position = Vector3(0, -10, 0)
	root.add_child(ray_cast)

	character = CharacterBody3D.new()
	var capsule: CapsuleShape3D = CapsuleShape3D.new()
	capsule.radius = 0.3
	capsule.height = 1.2
	var character_shape: CollisionShape3D = CollisionShape3D.new()
	character_shape.shape = capsule
	character.add_child(character_shape)
	character.position = Vector3(-2, 1.7, -2)
	root.add_child(character)

	dropped = Common.ball(root, Vector3(2, 2, 2), 0.3)
	dropped.contact_monitor = true
	dropped.max_contacts_reported = 4


func _physics_process(delta: float) -> bool:
	frame += 1
	character.velocity.y -= 9.8 * delta
	character.move_and_slide()
	if frame == 5:
		_check_queries()
	if frame == 90:
		_check_motion_and_contacts()
		_finish()
	return false


func _is_ground(rid: RID, collider: Object, collider_id: int, shape: int) -> bool:
	return (
		rid == ground.get_rid()
		and collider == ground
		and collider_id == ground.get_instance_id()
		and shape == 1
	)


func _check_queries() -> void:
	var space: PhysicsDirectSpaceState3D = root.get_world_3d().direct_space_state
	var hit: Dictionary = Common.ray_down(space, 1, 1)
	_check(
		"intersect_ray reports the StaticBody3D (rid, collider, id) and shape 1",
		(
			not hit.is_empty()
			and _is_ground(hit["rid"], hit["collider"], hit["collider_id"], hit["shape"])
		)
	)

	var sphere: SphereShape3D = SphereShape3D.new()
	sphere.radius = 0.3
	var params: PhysicsShapeQueryParameters3D = PhysicsShapeQueryParameters3D.new()
	params.shape = sphere
	params.transform = Transform3D(Basis(), Vector3(1, 1.1, -1))
	var overlaps: Array[Dictionary] = space.intersect_shape(params)
	_check(
		"intersect_shape reports the StaticBody3D and shape 1",
		(
			overlaps.size() == 1
			and _is_ground(
				overlaps[0]["rid"],
				overlaps[0]["collider"],
				overlaps[0]["collider_id"],
				overlaps[0]["shape"]
			)
		)
	)

	var rest: Dictionary = space.get_rest_info(params)
	_check(
		"get_rest_info reports the StaticBody3D and shape 1",
		(
			not rest.is_empty()
			and rest["rid"] == ground.get_rid()
			and rest["collider_id"] == ground.get_instance_id()
			and rest["shape"] == 1
		)
	)

	_check(
		"ShapeCast3D reports the StaticBody3D and shape 1",
		(
			shape_cast.is_colliding()
			and shape_cast.get_collider(0) == ground
			and shape_cast.get_collider_rid(0) == ground.get_rid()
			and shape_cast.get_collider_shape(0) == 1
		)
	)
	_check(
		"RayCast3D reports the StaticBody3D and shape 1, at height 1",
		(
			ray_cast.is_colliding()
			and ray_cast.get_collider() == ground
			and ray_cast.get_collider_shape() == 1
			and absf(ray_cast.get_collision_point().y - 1.0) <= Common.HEIGHT_TOLERANCE
		)
	)


func _check_motion_and_contacts() -> void:
	_check(
		"a CharacterBody3D stands on it (on floor, y = %.3f)" % character.global_position.y,
		character.is_on_floor() and absf(character.global_position.y - 1.6) < 0.05
	)
	# The query move_and_slide runs, asked directly: move the character 0.5 m down.
	var motion: PhysicsTestMotionParameters3D = PhysicsTestMotionParameters3D.new()
	motion.from = character.global_transform
	motion.motion = Vector3(0, -0.5, 0)
	var result: PhysicsTestMotionResult3D = PhysicsTestMotionResult3D.new()
	var blocked: bool = PhysicsServer3D.body_test_motion(character.get_rid(), motion, result)
	_check(
		"body_test_motion down onto it reports the StaticBody3D and shape 1",
		(
			blocked
			and result.get_collider() == ground
			and result.get_collider_rid() == ground.get_rid()
			and result.get_collider_id() == ground.get_instance_id()
			and result.get_collider_shape() == 1
		)
	)

	var state: PhysicsDirectBodyState3D = PhysicsServer3D.body_get_direct_state(dropped.get_rid())
	var reported: bool = state.get_contact_count() > 0
	for i: int in state.get_contact_count():
		reported = (
			reported
			and state.get_contact_collider(i) == ground.get_rid()
			and state.get_contact_collider_object(i) == ground
			and state.get_contact_collider_id(i) == ground.get_instance_id()
			and state.get_contact_collider_shape(i) == 1
		)
	_check(
		(
			"a resting RigidBody3D's %d contact(s) report the StaticBody3D and shape 1"
			% state.get_contact_count()
		),
		reported
	)
	_check(
		"and get_colliding_bodies() lists the StaticBody3D",
		dropped.get_colliding_bodies() == [ground]
	)


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1


func _finish() -> void:
	if failures == 0:
		print("RESULT: PASS - height-map hits report the real body")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
