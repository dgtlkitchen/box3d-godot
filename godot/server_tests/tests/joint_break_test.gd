extends SceneTree

# WP-1029 W2 and A2: break thresholds by joint RID. A joint breaks on the step whose load
# exceeds its threshold and not before, the same step in two runs and with 1 worker and
# with the most, and the joints broken by one step are reported in RID order.
#
# Four runs step side by side (1, 1, n, n workers), each in its own World3D, so its own
# server space created with that worker count. Each run has three boxes (10 kg, no
# gravity), each welded to the world at its centre by a default Generic6DOFJoint3D:
# - "force_a" and "force_b": a force along +X that grows by 8 N per step, against a break
#   force of 1000 N (no torque threshold);
# - "torque": a torque about +Y that grows by 3 N m per step, against a break torque of
#   500 N m (no force threshold).
# The thresholds are set through PhysicsServer3D on the joints' RIDs before the nodes
# have made their joints. A joint holding a box still feels exactly the applied load, so
# the expected break step is the first step whose load reaches the threshold; Box3D
# measures the reaction inside the step's sub-steps, so the break may come one step later,
# never earlier. Twenty ticks before the end, force_a's node re-makes its joint (its
# node_a path is cleared and set again): the joint stays broken, so the box keeps flying
# away from its old anchor instead of being welded back to it.
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.

const TICKS: int = 240
const WORKER_SETTING: String = "physics/box3d/worker_count"
const BREAK_FORCE: float = 1000.0
const FORCE_RAMP: float = 8.0
const BREAK_TORQUE: float = 500.0
const TORQUE_RAMP: float = 3.0
const KEYS: Array[String] = ["force_a", "force_b", "torque"]
const REMAKE_AT: int = TICKS - 20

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
	var space: RID = world_3d.space
	viewport.world_3d = world_3d
	viewport.disable_3d = false
	root.add_child(viewport)
	var bodies: Dictionary[String, RigidBody3D] = {}
	var joints: Dictionary[String, Generic6DOFJoint3D] = {}
	# Side by side along Z: a freed box flies along X or spins, clear of the others.
	var z: float = 0.0
	for key: String in KEYS:
		var body: RigidBody3D = RigidBody3D.new()
		var shape: CollisionShape3D = CollisionShape3D.new()
		shape.shape = BoxShape3D.new()
		body.add_child(shape)
		body.mass = 10.0
		body.gravity_scale = 0.0
		body.position = Vector3(0, 0, z)
		viewport.add_child(body)
		var joint: Generic6DOFJoint3D = Generic6DOFJoint3D.new()
		joint.position = Vector3(0, 0, z)
		viewport.add_child(joint)
		joint.node_a = joint.get_path_to(body)
		var rid: RID = joint.get_rid()
		if key == "torque":
			PhysicsServer3D.call(&"joint_set_break_torque", rid, BREAK_TORQUE)
		else:
			PhysicsServer3D.call(&"joint_set_break_force", rid, BREAK_FORCE)
		bodies[key] = body
		joints[key] = joint
		z += 3.0
	return {
		"workers": workers,
		"space": space,
		"bodies": bodies,
		"joints": joints,
		# step -> the load applied in that step, per key
		"loads": {},
		# step -> the RIDs space_get_broken_joints() reported after it
		"reports": {},
	}


func _physics_process(_delta: float) -> bool:
	frame += 1
	for run: Dictionary in runs:
		var space: RID = run["space"]
		var done: int = PhysicsServer3D.call(&"space_get_step_count", space)
		var broken: Array = PhysicsServer3D.call(&"space_get_broken_joints", space)
		if not broken.is_empty():
			(run["reports"] as Dictionary)[done] = broken
		# The force applied now acts on the next step, which ends this tick.
		var step: int = done + 1
		var bodies: Dictionary[String, RigidBody3D] = run["bodies"]
		bodies["force_a"].apply_central_force(Vector3(FORCE_RAMP * step, 0, 0))
		bodies["force_b"].apply_central_force(Vector3(FORCE_RAMP * step, 0, 0))
		bodies["torque"].apply_torque(Vector3(0, TORQUE_RAMP * step, 0))
		(run["loads"] as Dictionary)[step] = [
			FORCE_RAMP * step, FORCE_RAMP * step, TORQUE_RAMP * step
		]
	if frame == REMAKE_AT:
		for run: Dictionary in runs:
			var joint: Generic6DOFJoint3D = (run["joints"] as Dictionary)["force_a"]
			var path: NodePath = joint.node_a
			joint.node_a = NodePath()
			joint.node_a = path
			var box: RigidBody3D = (run["bodies"] as Dictionary)["force_a"]
			run["remade_x"] = box.global_position.x
			run["remade_vx"] = box.linear_velocity.x
	if frame < TICKS:
		return false
	_judge()
	return false


func _first_step_reaching(run: Dictionary, index: int, threshold: float) -> int:
	var loads: Dictionary = run["loads"]
	var steps: Array = loads.keys()
	steps.sort()
	for step: int in steps:
		if float((loads[step] as Array)[index]) >= threshold:
			return step
	return -1


func _break_steps(run: Dictionary) -> Array[int]:
	var result: Array[int] = []
	var joints: Dictionary[String, Generic6DOFJoint3D] = run["joints"]
	for key: String in KEYS:
		result.append(int(PhysicsServer3D.call(&"joint_get_break_step", joints[key].get_rid())))
	return result


func _judge() -> void:
	var first: Dictionary = runs[0]
	var expected: Array[int] = [
		_first_step_reaching(first, 0, BREAK_FORCE),
		_first_step_reaching(first, 1, BREAK_FORCE),
		_first_step_reaching(first, 2, BREAK_TORQUE),
	]
	var reference: Array[int] = _break_steps(first)
	print(
		"expected break steps (load reaches the threshold) %s, broke at %s" % [expected, reference]
	)
	for i: int in KEYS.size():
		var got: int = reference[i]
		_check(
			(
				"%s broke on step %d, the first one at or over its threshold or the next (%d)"
				% [KEYS[i], got, expected[i]]
			),
			got == expected[i] or got == expected[i] + 1
		)
	for run: Dictionary in runs:
		var steps: Array[int] = _break_steps(run)
		_check("%d workers: the same break steps %s" % [run["workers"], steps], steps == reference)
		var joints: Dictionary[String, Generic6DOFJoint3D] = run["joints"]
		var by_step: Dictionary = {}
		for i: int in KEYS.size():
			var rid: RID = joints[KEYS[i]].get_rid()
			var at: int = steps[i]
			if not by_step.has(at):
				by_step[at] = []
			(by_step[at] as Array).append(rid)
		for at: int in by_step:
			var want: Array = by_step[at]
			want.sort_custom(func(a: RID, b: RID) -> bool: return a.get_id() < b.get_id())
			var got: Array = (run["reports"] as Dictionary).get(at, [])
			_check(
				(
					"%d workers: step %d reported %d joint(s) in RID order"
					% [run["workers"], at, want.size()]
				),
				got == want
			)
		_check(
			(
				"%d workers: breaks were reported on those steps only (%s)"
				% [run["workers"], (run["reports"] as Dictionary).keys()]
			),
			(run["reports"] as Dictionary).size() == by_step.size()
		)
		var bodies: Dictionary[String, RigidBody3D] = run["bodies"]
		_check(
			(
				"%d workers: the broken boxes are free (force_a vx %.2f, torque wy %.2f)"
				% [
					run["workers"],
					bodies["force_a"].linear_velocity.x,
					bodies["torque"].angular_velocity.y
				]
			),
			bodies["force_a"].linear_velocity.x > 1.0 and bodies["torque"].angular_velocity.y > 1.0
		)
		var rid: RID = joints["force_a"].get_rid()
		var moved: float = bodies["force_a"].global_position.x - float(run["remade_x"])
		# Still pushed along +X, so a free box moves at least as far as its speed carries it.
		var coast: float = float(run["remade_vx"]) * float(TICKS - REMAKE_AT) / 120.0
		_check(
			(
				"%d workers: re-made force_a stays broken and free (moved %.2f m, at least %.2f), %.0f N kept"
				% [
					run["workers"],
					moved,
					coast,
					PhysicsServer3D.call(&"joint_get_break_force", rid)
				]
			),
			(
				bool(PhysicsServer3D.call(&"joint_is_broken", rid))
				and moved >= coast * 0.99
				and coast > 1.0
				and float(PhysicsServer3D.call(&"joint_get_break_force", rid)) == BREAK_FORCE
			)
		)
	ProjectSettings.set_setting(WORKER_SETTING, 0)
	if failures == 0:
		print("RESULT: PASS - joints break on the step that exceeds their threshold")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1
