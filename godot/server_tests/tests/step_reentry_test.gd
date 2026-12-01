extends SceneTree

# WP-1025 review 1, finding 2: space_step_ticks() is never re-entrant, also for a
# space that was never activated (it is not walked by the server's own flush). A
# body's state-sync callback calls space_step_ticks() on its own space during the
# copy-back of a manual step: the nested call must be refused (one error) and add
# no step.
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.

var space: RID
var body: RID
var shape: RID
var depth: int = 0
var max_depth: int = 0
var nested_results: Array[int] = []
var failures: int = 0


func _sync(_state: PhysicsDirectBodyState3D) -> void:
	depth += 1
	max_depth = maxi(max_depth, depth)
	if nested_results.size() < 3:
		nested_results.append(int(PhysicsServer3D.call(&"space_step_ticks", space, 1)))
	depth -= 1


func _initialize() -> void:
	space = PhysicsServer3D.space_create()  # never activated
	body = PhysicsServer3D.body_create()
	PhysicsServer3D.body_set_mode(body, PhysicsServer3D.BODY_MODE_RIGID)
	shape = PhysicsServer3D.sphere_shape_create()
	PhysicsServer3D.shape_set_data(shape, 0.5)
	PhysicsServer3D.body_add_shape(body, shape)
	PhysicsServer3D.body_set_space(body, space)
	PhysicsServer3D.body_set_state_sync_callback(body, _sync)


func _physics_process(_delta: float) -> bool:
	var outer: int = PhysicsServer3D.call(&"space_step_ticks", space, 1)
	var steps: int = PhysicsServer3D.call(&"space_get_step_count", space)
	_check("the outer call takes 1 step (returned %d)" % outer, outer == 1)
	_check("the space took 1 step in all (%d)" % steps, steps == 1)
	_check("the nested call was made and refused %s" % [nested_results], nested_results == [0])
	_check("no nesting below the callback (depth %d)" % max_depth, max_depth == 1)
	PhysicsServer3D.free_rid(body)
	PhysicsServer3D.free_rid(shape)
	PhysicsServer3D.free_rid(space)
	if failures == 0:
		print("RESULT: PASS - space_step_ticks() is not re-entrant")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)
	return false


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1
