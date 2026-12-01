extends SceneTree

# WP-1025 A4 (physics spec §4, §6): the same scripted scene, run twice with 1 worker
# and twice with the most workers, gives the same checksum stream.
#
# Each run is its own World3D (so its own server space and b3World), created after
# physics/box3d/worker_count is set, because the server reads the count when a space
# is created. The four runs step side by side, one fixed step per tick each.
# The scene mixes both kinds of body in one world: a Box3DWorld with a stack of node
# boxes and a node ball, Godot static ground and walls, and RigidBody3D boxes and
# balls thrown into the stack. The checksum of a tick hashes every body's transform
# bit for bit (positions and bases as raw float bytes), so any difference shows.
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.

const TICKS: int = 360
const WORKER_SETTING: String = "physics/box3d/worker_count"

var failures: int = 0
var frame: int = 0
var runs: Array[Dictionary] = []


func _initialize() -> void:
	var most: int = clampi(OS.get_processor_count(), 2, 64)
	for workers: int in [1, 1, most, most]:
		runs.append(_make_run(workers))
	ProjectSettings.set_setting(WORKER_SETTING, 0)


func _make_run(workers: int) -> Dictionary:
	ProjectSettings.set_setting(WORKER_SETTING, workers)
	var viewport: SubViewport = SubViewport.new()
	var world_3d: World3D = World3D.new()
	# World3D creates its space on first use: create it now, with this count.
	var space: RID = world_3d.space
	assert(space.is_valid())
	viewport.world_3d = world_3d
	viewport.disable_3d = false
	root.add_child(viewport)
	var world: Node3D = ClassDB.instantiate(&"Box3DWorld") as Node3D
	viewport.add_child(world)
	var bodies: Array[Node3D] = []
	_static_box(viewport, Vector3(0, -0.5, 0), Vector3(20, 1, 20))
	_static_box(viewport, Vector3(0, 2, -6), Vector3(20, 5, 1))
	for i: int in 8:
		var box: Node3D = ClassDB.instantiate(&"Box3DBody") as Node3D
		box.set(&"body_type", 2)
		box.set(&"shape_type", 0)
		box.set(&"box_size", Vector3(1, 1, 1))
		box.position = Vector3(0.05 * float(i % 2), 0.5 + float(i), 0)
		world.add_child(box)
		bodies.append(box)
	var ball: Node3D = ClassDB.instantiate(&"Box3DBody") as Node3D
	ball.set(&"body_type", 2)
	ball.set(&"shape_type", 1)
	ball.position = Vector3(-6, 1, 0.3)
	world.add_child(ball)
	ball.call(&"set_linear_velocity", Vector3(12, 3, 0))
	bodies.append(ball)
	for i: int in 6:
		var rigid: RigidBody3D = RigidBody3D.new()
		var shape: CollisionShape3D = CollisionShape3D.new()
		if i % 2 == 0:
			shape.shape = BoxShape3D.new()
		else:
			shape.shape = SphereShape3D.new()
		rigid.add_child(shape)
		rigid.position = Vector3(6 + float(i) * 0.4, 1 + float(i) * 1.1, -0.2 * float(i))
		rigid.linear_velocity = Vector3(-9, 2, 0.5)
		viewport.add_child(rigid)
		bodies.append(rigid)
	return {
		"workers": workers,
		"world": world,
		"bodies": bodies,
		"stream": PackedInt64Array(),
	}


func _static_box(parent: Node, at: Vector3, size: Vector3) -> void:
	var body: StaticBody3D = StaticBody3D.new()
	var shape: CollisionShape3D = CollisionShape3D.new()
	var box: BoxShape3D = BoxShape3D.new()
	box.size = size
	shape.shape = box
	body.add_child(shape)
	body.position = at
	parent.add_child(body)


func _checksum(bodies: Array[Node3D]) -> int:
	var values: PackedFloat32Array = PackedFloat32Array()
	for body: Node3D in bodies:
		var xform: Transform3D = body.global_transform
		(
			values
			. append_array(
				[
					xform.origin.x,
					xform.origin.y,
					xform.origin.z,
					xform.basis.x.x,
					xform.basis.x.y,
					xform.basis.x.z,
					xform.basis.y.x,
					xform.basis.y.y,
					xform.basis.y.z,
					xform.basis.z.x,
					xform.basis.z.y,
					xform.basis.z.z,
				]
			)
		)
	return hash(values.to_byte_array())


func _physics_process(_delta: float) -> bool:
	frame += 1
	for run: Dictionary in runs:
		# Packed arrays are values: append to the copy, then store it back.
		var stream: PackedInt64Array = run["stream"]
		stream.append(_checksum(run["bodies"] as Array[Node3D]))
		run["stream"] = stream
	if frame == TICKS:
		_compare()
	return false


func _compare() -> void:
	var counts: Array[int] = []
	for run: Dictionary in runs:
		var settings: Dictionary = (run["world"] as Node3D).call(&"get_live_settings")
		counts.append(int(settings.get("workerCount", -1)))
	print("worker counts: ", counts)
	_check("runs 1 and 2 use 1 worker", counts[0] == 1 and counts[1] == 1)
	_check("runs 3 and 4 use %d workers" % runs[2]["workers"], counts[2] == runs[2]["workers"])
	var reference: PackedInt64Array = runs[0]["stream"]
	# Compare this line between two processes to check run-to-run equality too.
	print("stream digest: %x" % hash(reference.to_byte_array()))
	var moving: bool = reference[0] != reference[reference.size() - 1]
	_check("the scene moves (the checksum stream is not constant)", moving)
	for i: int in range(1, runs.size()):
		var stream: PackedInt64Array = runs[i]["stream"]
		var first_diff: int = -1
		for t: int in stream.size():
			if stream[t] != reference[t]:
				first_diff = t
				break
		_check(
			(
				"run %d (%d workers) matches run 1 over %d ticks%s"
				% [
					i + 1,
					runs[i]["workers"],
					stream.size(),
					"" if first_diff < 0 else " (first difference at tick %d)" % first_diff
				]
			),
			first_diff < 0 and stream.size() == reference.size()
		)
	_finish()


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1


func _finish() -> void:
	if failures == 0:
		print("RESULT: PASS - the checksum stream does not depend on the worker count")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
