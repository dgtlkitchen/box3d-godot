extends SceneTree

# WP-1029 W1 and A1: a fully locked Generic6DOFJoint3D is a Box3D weld.
#
# The scaffold of game/content/prefabs/structures/scaffold.tscn, built from stock nodes:
# four poles (0.12 x 3 x 0.12 m, 15 kg) welded to the world at their base (a joint with
# node_a only), a deck (2.8 x 0.12 x 1.6 m, 40 kg) welded to each pole top, and a plank
# (2.4 x 0.06 x 0.8 m, 10 kg) welded to two poles. A load of 80 kg (a box, about a
# skater) is dropped onto the deck from 0.5 m, off-centre, and a sideways push of 300 N
# acts on the deck for the first second. The joints keep their default set-up (all axes
# locked at 0), so each is a weld; no break threshold is set.
#
# The linear separation of a joint is the distance between its anchor seen from body A
# and from body B (or the world), from the node transforms and the joint frames taken at
# creation. A1's limits, over 3 s: every weld stays below 1 cm of separation at every
# tick (the peak is the load's impact), and below 1 mm in the last second (settled).
# Box3D joints are soft at their default constraint tuning (60 Hz, damping ratio 2, the
# same as the Box3DFixedJoint node), so an impact opens a weld by a few millimetres.
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.

const TICKS: int = 360
const PUSH_TICKS: int = 120
const PUSH: Vector3 = Vector3(300, 0, 0)
const MAX_SEPARATION: float = 0.01
const SETTLED_FROM: int = 240
const MAX_SETTLED_SEPARATION: float = 0.001

var failures: int = 0
var frame: int = 0
var welds: Array[Dictionary] = []
var deck: RigidBody3D
var load_box: RigidBody3D
var max_separation: float = 0.0
var worst: String = ""
var max_settled: float = 0.0
var worst_settled: String = ""
var deck_start: Vector3


func _initialize() -> void:
	_static_box(Vector3(0, -0.5, 0), Vector3(20, 1, 20))
	var poles: Array[RigidBody3D] = []
	var corners: Array[Vector3] = [
		Vector3(-1.2, 0, -0.6), Vector3(1.2, 0, -0.6), Vector3(-1.2, 0, 0.6), Vector3(1.2, 0, 0.6)
	]
	for corner: Vector3 in corners:
		poles.append(_box(corner + Vector3(0, 1.5, 0), Vector3(0.12, 3, 0.12), 15.0))
	deck = _box(Vector3(0, 3.06, 0), Vector3(2.8, 0.12, 1.6), 40.0)
	var plank: RigidBody3D = _box(Vector3(0, 1.56, 0), Vector3(2.4, 0.06, 0.8), 10.0)
	for i: int in 4:
		_weld("BaseWeld%d" % (i + 1), corners[i], poles[i], null)
		_weld("DeckWeld%d" % (i + 1), corners[i] + Vector3(0, 3, 0), poles[i], deck)
	_weld("PlankWeldA", Vector3(-1.2, 1.56, -0.6), poles[0], plank)
	_weld("PlankWeldB", Vector3(1.2, 1.56, 0.6), poles[3], plank)
	load_box = _box(Vector3(0.6, 3.62, 0.2), Vector3(0.5, 0.5, 0.5), 80.0)
	deck_start = deck.position


func _box(at: Vector3, size: Vector3, mass: float) -> RigidBody3D:
	var body: RigidBody3D = RigidBody3D.new()
	var shape: CollisionShape3D = CollisionShape3D.new()
	var box: BoxShape3D = BoxShape3D.new()
	box.size = size
	shape.shape = box
	body.add_child(shape)
	body.mass = mass
	body.position = at
	root.add_child(body)
	return body


func _static_box(at: Vector3, size: Vector3) -> void:
	var body: StaticBody3D = StaticBody3D.new()
	var shape: CollisionShape3D = CollisionShape3D.new()
	var box: BoxShape3D = BoxShape3D.new()
	box.size = size
	shape.shape = box
	body.add_child(shape)
	body.position = at
	root.add_child(body)


func _weld(weld_name: String, at: Vector3, a: RigidBody3D, b: RigidBody3D) -> void:
	var joint: Generic6DOFJoint3D = Generic6DOFJoint3D.new()
	joint.name = weld_name
	joint.position = at
	root.add_child(joint)
	joint.node_a = joint.get_path_to(a)
	if b != null:
		joint.node_b = joint.get_path_to(b)
	# Every node is a child of the root (identity), so local transforms are global here;
	# the nodes are not inside the tree yet during _initialize.
	var frame_world: Transform3D = joint.transform
	(
		welds
		. append(
			{
				"name": weld_name,
				"joint": joint,
				"a": a,
				"b": b,
				"local_a": a.transform.affine_inverse() * frame_world,
				"local_b": frame_world if b == null else b.transform.affine_inverse() * frame_world,
			}
		)
	)


func _separation(weld: Dictionary) -> float:
	var a: RigidBody3D = weld["a"]
	var b: RigidBody3D = weld["b"]
	var anchor_a: Vector3 = a.global_transform * (weld["local_a"] as Transform3D).origin
	var local_b: Transform3D = weld["local_b"]
	var anchor_b: Vector3 = local_b.origin if b == null else b.global_transform * local_b.origin
	return anchor_a.distance_to(anchor_b)


func _physics_process(_delta: float) -> bool:
	frame += 1
	if frame == 1:
		for weld: Dictionary in welds:
			var rid: RID = (weld["joint"] as Joint3D).get_rid()
			var kind: int = PhysicsServer3D.joint_get_type(rid)
			_check(
				"%s is a 6DOF joint (type %d)" % [weld["name"], kind],
				kind == PhysicsServer3D.JOINT_TYPE_6DOF
			)
	if frame <= PUSH_TICKS:
		deck.apply_central_force(PUSH)
	for weld: Dictionary in welds:
		var separation: float = _separation(weld)
		if separation > max_separation:
			max_separation = separation
			worst = "%s at tick %d" % [weld["name"], frame]
		if frame >= SETTLED_FROM and separation > max_settled:
			max_settled = separation
			worst_settled = "%s at tick %d" % [weld["name"], frame]
	if frame < TICKS:
		return false
	_check(
		(
			"every weld below %.3f m of separation (max %.5f m, %s)"
			% [MAX_SEPARATION, max_separation, worst]
		),
		max_separation < MAX_SEPARATION
	)
	_check(
		(
			"every weld below %.3f m once settled (max %.5f m, %s)"
			% [MAX_SETTLED_SEPARATION, max_settled, worst_settled]
		),
		max_settled < MAX_SETTLED_SEPARATION
	)
	var moved: float = deck.global_position.distance_to(deck_start)
	_check("the deck stays in place (moved %.5f m)" % moved, moved < MAX_SETTLED_SEPARATION)
	_check(
		"the load rests on the deck (y %.3f)" % load_box.global_position.y,
		absf(load_box.global_position.y - 3.37) < 0.02
	)
	if failures == 0:
		print("RESULT: PASS - fully locked Generic6DOFJoint3D welds hold the scaffold")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
	return false


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1
