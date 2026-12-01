extends SceneTree

# WP-1024 A2: stock Godot physics nodes on the Box3D server.
#   1. A StaticBody3D with a box, a trimesh and a heightmap shape each holds a
#      falling RigidBody3D: once as three bodies with one shape each, and once as
#      ONE rotated body carrying all three, each with its own local transform (the
#      shape resources are shared with the single-shape bodies). Balls land off
#      centre. More heightmap checks are in the heightmap_*_test.gd files.
#   2. RayCast3D and ShapeCast3D hit the static box.
#   3. A CharacterBody3D walks up a 20 degree slope with move_and_slide().
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.
# WP-1025: the server steps a fixed 1/120 s per physics tick and the project runs at
# 120 ticks per second, so every frame count is twice its upstream value (same time).

const SETTLE_FRAMES: int = 480
const WALK_FRAMES: int = 240
const SLOPE_DEGREES: float = 20.0

var frame: int = 0
var failures: int = 0
var box_ground: StaticBody3D
var falling: Array[RigidBody3D] = []
var rest_heights: Array[float] = []
var labels: Array[String] = []
var ray: RayCast3D
var shape_cast: ShapeCast3D
var character: CharacterBody3D
var walk_start: Vector3
var floor_frames: int = 0


func _initialize() -> void:
	print("Physics engine: ", ProjectSettings.get_setting("physics/3d/physics_engine"))
	_check("the Box3D server class is registered", ClassDB.class_exists(&"Box3DPhysicsServer3D"))
	_check(
		"PhysicsServer3D is the Box3D server (%s)" % PhysicsServer3D.get_class(),
		PhysicsServer3D.is_class("Box3DPhysicsServer3D")
	)

	# Box ground at x = 0, top face at y = 0.
	var box: BoxShape3D = BoxShape3D.new()
	box.size = Vector3(6, 1, 6)
	box_ground = _static_body(box, Vector3(0, -0.5, 0))
	_drop_sphere(Vector3(1, 3, -1.2), 0.5, 0.0, "box")

	# Trimesh ground at x = 20: one quad at y = 0, two triangles facing up.
	var trimesh: ConcavePolygonShape3D = ConcavePolygonShape3D.new()
	(
		trimesh
		. set_faces(
			PackedVector3Array(
				[
					Vector3(-3, 0, -3),
					Vector3(3, 0, -3),
					Vector3(3, 0, 3),
					Vector3(-3, 0, -3),
					Vector3(3, 0, 3),
					Vector3(-3, 0, 3),
				]
			)
		)
	)
	_static_body(trimesh, Vector3(20, 0, 0))
	_drop_sphere(Vector3(21, 3, -1.2), 0.5, 0.0, "trimesh")

	# Heightmap ground at x = 40: 5 x 5 samples at height 1, so it spans -2..2 in x
	# and z around the body and a ball of radius 0.5 rests at y = 1.5.
	var heightmap: HeightMapShape3D = HeightMapShape3D.new()
	heightmap.map_width = 5
	heightmap.map_depth = 5
	var heights: PackedFloat32Array = PackedFloat32Array()
	heights.resize(25)
	heights.fill(1.0)
	heightmap.map_data = heights
	_static_body(heightmap, Vector3(40, 0, 0))
	_drop_sphere(Vector3(38.8, 4, -1.3), 0.5, 1.0, "heightmap")

	# One StaticBody3D at (20, 0, 20), turned 30 degrees about Y, carrying the
	# box at local (-4, -0.5, 0), the trimesh at local (4, 0.5, 0) turned 90
	# degrees about Y (an offset trimesh is rebuilt with its transform baked in)
	# and the heightmap at local (10, 0, 2) (it gets its own hidden Box3D body).
	var multi_xform: Transform3D = Transform3D(
		Basis(Vector3.UP, deg_to_rad(30.0)), Vector3(20, 0, 20)
	)
	var multi: StaticBody3D = StaticBody3D.new()
	multi.transform = multi_xform
	var box_part: CollisionShape3D = CollisionShape3D.new()
	box_part.shape = box
	box_part.position = Vector3(-4, -0.5, 0)
	multi.add_child(box_part)
	var trimesh_part: CollisionShape3D = CollisionShape3D.new()
	trimesh_part.shape = trimesh
	trimesh_part.transform = Transform3D(Basis(Vector3.UP, deg_to_rad(90.0)), Vector3(4, 0.5, 0))
	multi.add_child(trimesh_part)
	var heightmap_part: CollisionShape3D = CollisionShape3D.new()
	heightmap_part.shape = heightmap
	heightmap_part.position = Vector3(10, 0, 2)
	multi.add_child(heightmap_part)
	root.add_child(multi)
	_drop_sphere(multi_xform * Vector3(-3, 4, 1), 0.5, 0.0, "one body, box shape")
	_drop_sphere(multi_xform * Vector3(5, 4, -1), 0.5, 0.5, "one body, trimesh shape")
	_drop_sphere(multi_xform * Vector3(9, 4, 3.2), 0.5, 1.0, "one body, heightmap shape")

	# Ray and shape cast straight down onto the box ground, beside the ball.
	ray = RayCast3D.new()
	ray.position = Vector3(2, 5, 2)
	ray.target_position = Vector3(0, -10, 0)
	root.add_child(ray)

	shape_cast = ShapeCast3D.new()
	var probe: SphereShape3D = SphereShape3D.new()
	probe.radius = 0.25
	shape_cast.shape = probe
	shape_cast.position = Vector3(-2, 5, -2)
	shape_cast.target_position = Vector3(0, -10, 0)
	root.add_child(shape_cast)

	# A long slope at x = 60, rising towards +x, with its surface through the
	# origin of the body.
	var ramp: BoxShape3D = BoxShape3D.new()
	ramp.size = Vector3(40, 1, 6)
	var slope: StaticBody3D = _static_body(ramp, Vector3(60, 0, 0))
	slope.rotation = Vector3(0, 0, deg_to_rad(SLOPE_DEGREES))

	character = CharacterBody3D.new()
	var capsule: CapsuleShape3D = CapsuleShape3D.new()
	capsule.radius = 0.4
	capsule.height = 1.8
	var character_shape: CollisionShape3D = CollisionShape3D.new()
	character_shape.shape = capsule
	character.add_child(character_shape)
	# Just above the slope surface at x = 55 (the slope top is 0.5 above its
	# centre line, measured along the slope normal).
	var start_x: float = 55.0
	var surface_y: float = tan(deg_to_rad(SLOPE_DEGREES)) * (start_x - 60.0)
	surface_y += 0.5 / cos(deg_to_rad(SLOPE_DEGREES))
	character.position = Vector3(start_x, surface_y + 1.0, 0)
	root.add_child(character)


func _physics_process(delta: float) -> bool:
	frame += 1

	# Let the character settle onto the slope for 60 frames, then walk uphill.
	var gravity: float = float(ProjectSettings.get_setting("physics/3d/default_gravity"))
	if not character.is_on_floor():
		character.velocity.y -= gravity * delta
	if frame == 60:
		walk_start = character.global_position
	if frame > 60 and frame <= 60 + WALK_FRAMES:
		character.velocity.x = 3.0
		character.velocity.z = 0.0
		if character.is_on_floor():
			floor_frames += 1
	elif frame > 60 + WALK_FRAMES:
		character.velocity.x = 0.0
	character.move_and_slide()

	if frame == 60 + WALK_FRAMES:
		var walked: Vector3 = character.global_position - walk_start
		print(
			"Character walked ",
			walked,
			", on the floor ",
			floor_frames,
			"/",
			WALK_FRAMES,
			" frames"
		)
		_check(
			"the character moved up the slope (dx > 3, dy > 1)", walked.x > 3.0 and walked.y > 1.0
		)
		_check(
			"and stayed on the floor while walking (>= 90%)", floor_frames >= int(WALK_FRAMES * 0.9)
		)

	if frame == 5:
		# Casts update on the physics step; by frame 5 both have run.
		_check(
			"RayCast3D hits the static box", ray.is_colliding() and ray.get_collider() == box_ground
		)
		_check(
			"and at its top face (y = %.3f)" % ray.get_collision_point().y,
			absf(ray.get_collision_point().y) < 0.01
		)
		_check(
			"ShapeCast3D hits the static box",
			shape_cast.is_colliding() and shape_cast.get_collider(0) == box_ground
		)

	if frame == SETTLE_FRAMES:
		for i: int in falling.size():
			var body: RigidBody3D = falling[i]
			var y: float = body.global_position.y
			print(
				"%s: ball at y = %.4f, speed %.4f" % [labels[i], y, body.linear_velocity.length()]
			)
			_check(
				"%s: the StaticBody3D holds a falling RigidBody3D" % labels[i],
				absf(y - rest_heights[i]) < 0.05 and body.linear_velocity.length() < 0.05
			)
		_finish()
	return false


func _static_body(shape: Shape3D, at: Vector3) -> StaticBody3D:
	var body: StaticBody3D = StaticBody3D.new()
	var collision: CollisionShape3D = CollisionShape3D.new()
	collision.shape = shape
	body.add_child(collision)
	body.position = at
	root.add_child(body)
	return body


func _drop_sphere(at: Vector3, radius: float, top: float, label: String) -> void:
	var body: RigidBody3D = RigidBody3D.new()
	var sphere: SphereShape3D = SphereShape3D.new()
	sphere.radius = radius
	var collision: CollisionShape3D = CollisionShape3D.new()
	collision.shape = sphere
	body.add_child(collision)
	body.position = at
	root.add_child(body)
	falling.append(body)
	labels.append(label)
	# The ball rests on the surface at height `top`.
	rest_heights.append(top + radius)


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1


func _finish() -> void:
	if failures == 0:
		print("RESULT: PASS - stock nodes work on the Box3D server")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
