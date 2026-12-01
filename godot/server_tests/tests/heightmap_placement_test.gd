extends SceneTree

# WP-1024: a HeightMapShape3D must sit where Godot puts it. Godot centres the
# grid on the shape's origin (a 5 x 5 map spans -2..2 in x and z) and applies the
# CollisionShape3D's local transform. Balls land on points inside Godot's span:
#   1. a heightmap alone on a StaticBody3D, ball at (-1.5, -1.5) off centre;
#   2. a heightmap child at local offset (10, 0, 0), ball at its centre.
# Both must rest on height 1. This was the gate for the hidden-body fix: Box3D's height
# field starts at the body origin and takes no local transform, so before the fix both
# balls fell through. heightmap_surface_test.gd checks the placement in more detail.

const SETTLE_FRAMES: int = 180

var frame: int = 0
var failures: int = 0
var balls: Array[RigidBody3D] = []
var labels: Array[String] = []


func _initialize() -> void:
	var heightmap: HeightMapShape3D = HeightMapShape3D.new()
	heightmap.map_width = 5
	heightmap.map_depth = 5
	var heights: PackedFloat32Array = PackedFloat32Array()
	heights.resize(25)
	heights.fill(1.0)
	heightmap.map_data = heights

	var alone: StaticBody3D = StaticBody3D.new()
	var alone_shape: CollisionShape3D = CollisionShape3D.new()
	alone_shape.shape = heightmap
	alone.add_child(alone_shape)
	root.add_child(alone)
	_drop(Vector3(-1.5, 3, -1.5), "heightmap alone, ball off centre")

	var offset: StaticBody3D = StaticBody3D.new()
	offset.position = Vector3(40, 0, 0)
	var offset_shape: CollisionShape3D = CollisionShape3D.new()
	offset_shape.shape = heightmap
	offset_shape.position = Vector3(10, 0, 0)
	offset.add_child(offset_shape)
	root.add_child(offset)
	_drop(Vector3(50, 3, 0), "heightmap child at a local offset, ball at its centre")


func _physics_process(_delta: float) -> bool:
	frame += 1
	if frame == SETTLE_FRAMES:
		for i: int in balls.size():
			var y: float = balls[i].global_position.y
			print("%s: ball at y = %.4f" % [labels[i], y])
			var ok: bool = absf(y - 1.5) < 0.05
			print(("ok   " if ok else "FAIL ") + labels[i] + " holds the ball at height 1")
			if not ok:
				failures += 1
		if failures == 0:
			print("RESULT: PASS - heightmaps are placed like Godot's")
		else:
			print("RESULT: FAIL - %d heightmap placement check(s) failed" % failures)
		quit(0 if failures == 0 else 1)
	return false


func _drop(at: Vector3, label: String) -> void:
	var body: RigidBody3D = RigidBody3D.new()
	var sphere: SphereShape3D = SphereShape3D.new()
	sphere.radius = 0.5
	var collision: CollisionShape3D = CollisionShape3D.new()
	collision.shape = sphere
	body.add_child(collision)
	body.position = at
	root.add_child(body)
	balls.append(body)
	labels.append(label)
