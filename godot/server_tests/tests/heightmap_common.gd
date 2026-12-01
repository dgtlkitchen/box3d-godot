extends RefCounted

# Helpers for the heightmap_*_test.gd scripts (WP-1024). Not a test itself: the runner
# only runs files named *_test.gd.

# Every ray hit on a height map must match the source height within this. Box3D quantises
# heights to 16 bits over the field's min..max (6 m here, so about 0.0001 m per step).
const HEIGHT_TOLERANCE: float = 0.001
const RAMP_SIZE: int = 9


static func flat(size: int, height: float) -> HeightMapShape3D:
	var shape: HeightMapShape3D = HeightMapShape3D.new()
	shape.map_width = size
	shape.map_depth = size
	var heights: PackedFloat32Array = PackedFloat32Array()
	heights.resize(size * size)
	heights.fill(height)
	shape.map_data = heights
	return shape


# A plane rising 0.25 per cell along x and 0.5 per cell along z, so a mix-up of rows and
# columns, a missing rotation or a missing offset all show in the hit height.
static func ramp() -> HeightMapShape3D:
	var shape: HeightMapShape3D = HeightMapShape3D.new()
	shape.map_width = RAMP_SIZE
	shape.map_depth = RAMP_SIZE
	var heights: PackedFloat32Array = PackedFloat32Array()
	heights.resize(RAMP_SIZE * RAMP_SIZE)
	for z: int in RAMP_SIZE:
		for x: int in RAMP_SIZE:
			heights[z * RAMP_SIZE + x] = 0.25 * x + 0.5 * z
	shape.map_data = heights
	return shape


# The ramp's height at shape-space (u, v); Godot centres the grid on the shape origin.
static func ramp_height(u: float, v: float) -> float:
	var half: float = (RAMP_SIZE - 1) * 0.5
	return 0.25 * (u + half) + 0.5 * (v + half)


static func static_body(
	parent: Node, shape: Shape3D, body_xform: Transform3D, shape_xform: Transform3D
) -> StaticBody3D:
	var body: StaticBody3D = StaticBody3D.new()
	body.transform = body_xform
	var collision: CollisionShape3D = CollisionShape3D.new()
	collision.shape = shape
	collision.transform = shape_xform
	body.add_child(collision)
	parent.add_child(body)
	return body


static func ball(parent: Node, at: Vector3, radius: float) -> RigidBody3D:
	var body: RigidBody3D = RigidBody3D.new()
	var sphere: SphereShape3D = SphereShape3D.new()
	sphere.radius = radius
	var collision: CollisionShape3D = CollisionShape3D.new()
	collision.shape = sphere
	body.add_child(collision)
	body.position = at
	parent.add_child(body)
	return body


# Straight down through (x, z), from y = 50 to y = -50.
static func ray_down(
	space: PhysicsDirectSpaceState3D,
	x: float,
	z: float,
	exclude: Array[RID] = [],
	mask: int = 0xFFFFFFFF
) -> Dictionary:
	var query: PhysicsRayQueryParameters3D = PhysicsRayQueryParameters3D.create(
		Vector3(x, 50, z), Vector3(x, -50, z), mask, exclude
	)
	return space.intersect_ray(query)
