extends SceneTree

# WP-1029 W5 (b), from WP-1025's review: a space freed during its own step or copy-back.
# The server deletes such a space only when its step or flush has ended; until then the
# space is unreachable by RID and skipped. Three ways in:
# - copy-back: a body's force-integration callback, run in the space's automatic flush,
#   takes the body out and frees the space;
# - manual steps: the same from the flush of a space_step_ticks(space, 5) call, which then
#   stops after the step that freed it and returns 1;
# - step: a Box3DWorld's contact_began handler, emitted inside the server's step, frees
#   the space of its SubViewport's World3D (what freeing that World3D does; changing a
#   SubViewport's world inside a physics callback trips an unrelated headless renderer
#   error, so the RID is freed directly; the World3D's own free later is a no-op).
# A third space keeps stepping throughout. The test passes when it runs to the end
# without a crash, an error or a leak, and every check holds. What it cannot see on its
# own: with the old immediate delete these paths read freed memory, which is silent
# without a sanitizer or a scribbling allocator (the macOS Godot binary ignores
# MallocScribble), so a build that deletes at once passed it too (checked 2026-12-02).
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.

const TICKS: int = 60

var failures: int = 0
var frame: int = 0
var witness_space: RID
var witness_body: RID
var shape: RID
var flushed_space: RID
var flushed_body: RID
var flushed_calls: int = 0
var manual_space: RID
var manual_body: RID
var manual_calls: int = 0
var manual_taken: int = -1
var viewport: SubViewport
var handler_calls: int = 0
var freed_in_step: bool = false
var witness_start: int = 0


func _make_space(active: bool) -> RID:
	var space: RID = PhysicsServer3D.space_create()
	PhysicsServer3D.space_set_active(space, active)
	return space


func _make_body(space: RID, callback: Callable) -> RID:
	var body: RID = PhysicsServer3D.body_create()
	PhysicsServer3D.body_set_mode(body, PhysicsServer3D.BODY_MODE_RIGID)
	PhysicsServer3D.body_add_shape(body, shape)
	PhysicsServer3D.body_set_space(body, space)
	if callback.is_valid():
		PhysicsServer3D.body_set_force_integration_callback(body, callback)
	return body


func _free_flushed(_state: PhysicsDirectBodyState3D) -> void:
	flushed_calls += 1
	PhysicsServer3D.body_set_space(flushed_body, RID())
	PhysicsServer3D.free_rid(flushed_space)


func _free_manual(_state: PhysicsDirectBodyState3D) -> void:
	manual_calls += 1
	PhysicsServer3D.body_set_space(manual_body, RID())
	PhysicsServer3D.free_rid(manual_space)


func _on_contact_began(_contact: Dictionary) -> void:
	handler_calls += 1
	if handler_calls > 1:
		return
	var space: RID = viewport.world_3d.space
	var before: int = PhysicsServer3D.call(&"space_get_step_count", space)
	PhysicsServer3D.free_rid(space)
	# The signal is emitted inside the space's step, after it has stepped.
	freed_in_step = before > 0


func _initialize() -> void:
	shape = PhysicsServer3D.sphere_shape_create()
	PhysicsServer3D.shape_set_data(shape, 0.5)
	witness_space = _make_space(true)
	witness_body = _make_body(witness_space, Callable())
	flushed_space = _make_space(true)
	flushed_body = _make_body(flushed_space, _free_flushed)
	manual_space = _make_space(false)
	manual_body = _make_body(manual_space, _free_manual)

	viewport = SubViewport.new()
	viewport.world_3d = World3D.new()
	viewport.disable_3d = false
	root.add_child(viewport)
	var world: Node3D = ClassDB.instantiate(&"Box3DWorld") as Node3D
	viewport.add_child(world)
	var ground: Node3D = ClassDB.instantiate(&"Box3DBody") as Node3D
	ground.set(&"body_type", 0)
	ground.set(&"shape_type", 0)
	ground.set(&"box_size", Vector3(10, 1, 10))
	ground.position = Vector3(0, -0.5, 0)
	world.add_child(ground)
	var ball: Node3D = ClassDB.instantiate(&"Box3DBody") as Node3D
	ball.set(&"body_type", 2)
	ball.set(&"shape_type", 1)
	ball.position = Vector3(0, 0.75, 0)
	ball.set(&"contact_monitor", true)
	world.add_child(ball)
	world.connect(&"contact_began", _on_contact_began)


func _physics_process(_delta: float) -> bool:
	frame += 1
	if frame == 1:
		witness_start = PhysicsServer3D.call(&"space_get_step_count", witness_space)
	if frame == 2:
		manual_taken = PhysicsServer3D.call(&"space_step_ticks", manual_space, 5)
	if frame < TICKS:
		return false
	var witness_steps: int = (
		int(PhysicsServer3D.call(&"space_get_step_count", witness_space)) - witness_start
	)
	_check(
		"copy-back: the callback freed its space once (%d call)" % flushed_calls, flushed_calls == 1
	)
	_check(
		"manual steps: one call, and 1 of 5 steps taken (%d, %d)" % [manual_calls, manual_taken],
		manual_calls == 1 and manual_taken == 1
	)
	_check("step: the handler ran (%d)" % handler_calls, handler_calls >= 1)
	_check("step: the space was freed inside its step", freed_in_step)
	_check(
		"the witness space kept stepping (%d steps in %d ticks)" % [witness_steps, TICKS - 1],
		witness_steps == TICKS - 1
	)
	PhysicsServer3D.free_rid(flushed_body)
	PhysicsServer3D.free_rid(manual_body)
	PhysicsServer3D.free_rid(witness_body)
	PhysicsServer3D.free_rid(witness_space)
	PhysicsServer3D.free_rid(shape)
	if failures == 0:
		print("RESULT: PASS - a space freed in its own step or copy-back is deleted afterwards")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
	return false


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1
