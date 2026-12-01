extends SceneTree

# WP-1025 A2 and W8: a Box3DWorld joins the server's space, so Box3D* nodes and
# Godot's physics nodes collide in one Box3D world.
#   A. A RigidBody3D rests on a static Box3DBody.
#   B. A dynamic Box3DBody rests on a StaticBody3D, although the static body's
#      mask (1) does not hold the node's layer: Godot's either-mask rule (TR-11).
#   C. Two node bodies keep Box3D's both-masks rule: the physics spec §5 pair
#      skater_ragdoll (5) / rider_proxy (7), where only the ragdoll's mask holds
#      the other layer, does not collide; the same pair with both masks does.
#   D. A RigidBody3D on layer 2 / mask 2 rests on a node box on layer 1 / mask 2.
#   E. Queries: Box3DWorld.raycast hits a Godot static body and reports no node
#      collider; a Godot ray ignores node bodies.
#   F. Box3DWorld.step() does nothing: the server owns the step (TR-10).
#   G. A second Box3DWorld in the same viewport joins the same world. Each world's
#      contact_began signal reports only pairs with one of its own bodies: not a
#      pair of two server bodies, not the other world's pairs (review 1, finding 3).
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.

const SETTLE_FRAMES: int = 240
const LAYER_RAGDOLL: int = 1 << 4
const LAYER_RIDER_PROXY: int = 1 << 6
# physics spec §5 rows 5 and 7, as game/sim/physics/facade/phys.gd has them today.
const MASK_RAGDOLL: int = 0x1F7
const MASK_RIDER_PROXY: int = 0x187

var frame: int = 0
var failures: int = 0
var world: Node3D
var rigid_on_node: RigidBody3D
var node_on_static: Node3D
var node_through_proxy: Node3D
var node_on_proxy: Node3D
var rigid_layer_two: RigidBody3D
var world_two: Node3D
var node_on_world_two: Node3D
var contacts: Dictionary = {}
var foreign_contacts: Dictionary = {}


func _initialize() -> void:
	_check(
		"PhysicsServer3D is the Box3D server (%s)" % PhysicsServer3D.get_class(),
		PhysicsServer3D.is_class("Box3DPhysicsServer3D")
	)
	world = ClassDB.instantiate(&"Box3DWorld") as Node3D
	root.add_child(world)

	# A: a RigidBody3D on a static node box.
	_node_box(Vector3(0, -0.5, 0), 1, 0xFFFFFFFF)
	rigid_on_node = _rigid_ball(Vector3(0.2, 3, 0), 1, 1)

	# B: a node ball (ragdoll layer) on a StaticBody3D with Godot's default layer and mask.
	_static_box(Vector3(10, -0.5, 0))
	node_on_static = _node_ball(Vector3(10.2, 3, 0), LAYER_RAGDOLL, MASK_RAGDOLL)

	# C: ragdoll ball over a rider-proxy box (one-sided masks), and the two-sided control.
	_node_box(Vector3(20, -0.5, 0), LAYER_RIDER_PROXY, MASK_RIDER_PROXY)
	node_through_proxy = _node_ball(Vector3(20.2, 3, 0), LAYER_RAGDOLL, MASK_RAGDOLL)
	_node_box(Vector3(30, -0.5, 0), LAYER_RIDER_PROXY, MASK_RIDER_PROXY | LAYER_RAGDOLL)
	node_on_proxy = _node_ball(Vector3(30.2, 3, 0), LAYER_RAGDOLL, MASK_RAGDOLL)

	# D: a server body whose mask holds the node's mask bit, not its layer.
	_node_box(Vector3(40, -0.5, 0), 1, 2)
	rigid_layer_two = _rigid_ball(Vector3(40.2, 3, 0), 2, 2)

	# G: a second world with its own pair, and a pair of two server bodies.
	world_two = ClassDB.instantiate(&"Box3DWorld") as Node3D
	root.add_child(world_two)
	_node_box(Vector3(50, -0.5, 0), 1, 0xFFFFFFFF, world_two)
	node_on_world_two = _node_ball(Vector3(50.2, 3, 0), 1, 0xFFFFFFFF, world_two)
	_static_box(Vector3(60, -0.5, 0))
	_rigid_ball(Vector3(60.2, 3, 0), 1, 1)
	node_on_static.set(&"contact_monitor", true)
	node_on_world_two.set(&"contact_monitor", true)
	for w: Node3D in [world, world_two]:
		contacts[w] = 0
		foreign_contacts[w] = 0
		w.connect(&"contact_began", _on_contact_began.bind(w))


func _physics_process(_delta: float) -> bool:
	frame += 1
	if frame == SETTLE_FRAMES:
		_check_rest("A: a RigidBody3D rests on a static Box3DBody", rigid_on_node)
		_check_rest("B: a dynamic Box3DBody rests on a StaticBody3D", node_on_static)
		_check(
			(
				"C: a ragdoll node does not collide with a rider-proxy node (y = %.3f)"
				% node_through_proxy.global_position.y
			),
			node_through_proxy.global_position.y < -2.0
		)
		_check_rest("C: the same pair collides once both masks hold the layers", node_on_proxy)
		_check_rest("D: layer 2 / mask 2 rests on a node box with mask 2", rigid_layer_two)
		_check_rest("G: a ball of a second Box3DWorld rests on its box", node_on_world_two)
		for w: Node3D in [world, world_two]:
			_check(
				(
					"G: %s reported %d contact(s), %d not its own"
					% [w.name, contacts[w], foreign_contacts[w]]
				),
				contacts[w] > 0 and foreign_contacts[w] == 0
			)
		_check_queries()
		_check_step_is_ignored()
		_finish()
	return false


func _on_contact_began(data: Dictionary, w: Node3D) -> void:
	contacts[w] += 1
	var own: bool = false
	for key: String in ["body_a", "body_b"]:
		var body: Node = data.get(key) as Node
		if body != null and body.get_parent() == w:
			own = true
	if not own:
		foreign_contacts[w] += 1


func _check_rest(what: String, body: Node3D) -> void:
	var y: float = body.global_position.y
	_check("%s (y = %.4f)" % [what, y], absf(y - 0.5) < 0.05)


func _check_queries() -> void:
	# Off the ball of lane B, on the StaticBody3D's top face.
	var hit: Dictionary = world.call(&"raycast", Vector3(12, 5, 0), Vector3(12, -5, 0), -1, -1)
	_check("E: Box3DWorld.raycast hits a StaticBody3D", bool(hit.get("hit", false)))
	_check(
		"E: at its top face (y = %.3f)" % float((hit.get("position", Vector3.INF) as Vector3).y),
		absf((hit.get("position", Vector3.INF) as Vector3).y) < 0.01
	)
	_check("E: and reports no node collider", hit.get("collider") == null)
	var space: PhysicsDirectSpaceState3D = root.get_world_3d().direct_space_state
	var query: PhysicsRayQueryParameters3D = PhysicsRayQueryParameters3D.create(
		Vector3(-2, 5, 0), Vector3(-2, -5, 0)
	)
	_check("E: a Godot ray ignores a node body", space.intersect_ray(query).is_empty())


func _check_step_is_ignored() -> void:
	var before: Vector3 = node_on_static.global_position
	for i: int in 10:
		world.call(&"step", 1.0 / 60.0)
	_check(
		"F: Box3DWorld.step() does not move the shared world",
		node_on_static.global_position == before
	)


func _node_box(at: Vector3, layer: int, mask: int, parent: Node3D = null) -> Node3D:
	var body: Node3D = ClassDB.instantiate(&"Box3DBody") as Node3D
	body.set(&"body_type", 0)  # static
	body.set(&"shape_type", 0)  # box
	body.set(&"box_size", Vector3(6, 1, 6))
	body.set(&"collision_layer", layer)
	body.set(&"collision_mask", mask)
	body.position = at
	(world if parent == null else parent).add_child(body)
	return body


func _node_ball(at: Vector3, layer: int, mask: int, parent: Node3D = null) -> Node3D:
	var body: Node3D = ClassDB.instantiate(&"Box3DBody") as Node3D
	body.set(&"body_type", 2)  # dynamic
	body.set(&"shape_type", 1)  # sphere
	body.set(&"sphere_radius", 0.5)
	body.set(&"collision_layer", layer)
	body.set(&"collision_mask", mask)
	body.position = at
	(world if parent == null else parent).add_child(body)
	return body


func _static_box(at: Vector3) -> StaticBody3D:
	var body: StaticBody3D = StaticBody3D.new()
	var shape: CollisionShape3D = CollisionShape3D.new()
	var box: BoxShape3D = BoxShape3D.new()
	box.size = Vector3(6, 1, 6)
	shape.shape = box
	body.add_child(shape)
	body.position = at
	root.add_child(body)
	return body


func _rigid_ball(at: Vector3, layer: int, mask: int) -> RigidBody3D:
	var body: RigidBody3D = RigidBody3D.new()
	var shape: CollisionShape3D = CollisionShape3D.new()
	var sphere: SphereShape3D = SphereShape3D.new()
	sphere.radius = 0.5
	shape.shape = sphere
	body.add_child(shape)
	body.collision_layer = layer
	body.collision_mask = mask
	body.position = at
	root.add_child(body)
	return body


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1


func _finish() -> void:
	if failures == 0:
		print("RESULT: PASS - Box3D* nodes and Godot physics nodes share one world")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
