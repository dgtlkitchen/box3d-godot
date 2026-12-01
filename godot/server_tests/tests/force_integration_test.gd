extends SceneTree

# WP-1025 review 1, finding 1: a force applied in _integrate_forces acts on exactly
# one step, whoever triggers the steps. Each driver has its own World3D (its own
# server space) with one body that applies a constant force in _integrate_forces:
#   auto        automatic steps, 120 then 30 ticks per second
#   held_1      held, space_step_ticks(space, 1) on every tick
#   held_every4 held, space_step_ticks(space, 1) on every 4th tick
#   held_n5     held, space_step_ticks(space, 5) on every 10th tick
# For every driver: velocity = steps * F / m * (1/120) (the same change per step),
# and _integrate_forces ran steps + 1 times (once before each step, the first in
# the first copy-back after the space was created).
# A last driver documents forces applied from _physics_process during a hold:
# applied on each of 4 held ticks, they all act on the next step.
# Every check prints one line; the run ends with RESULT: PASS or RESULT: FAIL.


class PushBody:
	extends RigidBody3D

	var integrations: int = 0

	func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
		integrations += 1
		state.apply_central_force(Vector3(ACCEL * mass, 0, 0))


const ACCEL: float = 12.0
const FIXED_STEP: float = 1.0 / 120.0
const FAST_TICKS: int = 120
const SLOW_TICKS: int = 40

var failures: int = 0
var frame: int = 0
var drivers: Array[Dictionary] = []
var outside: Dictionary = {}
var outside_before: float = 0.0


func _initialize() -> void:
	for driver_name: String in ["auto", "held_1", "held_every4", "held_n5"]:
		drivers.append(_make_driver(driver_name, PushBody.new()))
	outside = _make_driver("outside", RigidBody3D.new())
	Engine.physics_ticks_per_second = 120


func _make_driver(driver_name: String, body: RigidBody3D) -> Dictionary:
	var viewport: SubViewport = SubViewport.new()
	var world_3d: World3D = World3D.new()
	var space: RID = world_3d.space
	viewport.world_3d = world_3d
	root.add_child(viewport)
	var shape: CollisionShape3D = CollisionShape3D.new()
	shape.shape = SphereShape3D.new()
	body.add_child(shape)
	body.gravity_scale = 0.0
	body.can_sleep = false
	body.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	body.linear_damp = 0.0
	viewport.add_child(body)
	if driver_name != "auto":
		PhysicsServer3D.call(&"space_set_step_held", space, true)
	return {"name": driver_name, "space": space, "body": body}


func _step(driver: Dictionary, ticks: int) -> void:
	PhysicsServer3D.call(&"space_step_ticks", driver["space"], ticks)


func _physics_process(_delta: float) -> bool:
	frame += 1
	for driver: Dictionary in drivers:
		match driver["name"]:
			"held_1":
				_step(driver, 1)
			"held_every4":
				if frame % 4 == 0:
					_step(driver, 1)
			"held_n5":
				if frame % 10 == 0:
					_step(driver, 5)
	_drive_outside()
	if frame == FAST_TICKS:
		Engine.physics_ticks_per_second = 30
	if frame == FAST_TICKS + SLOW_TICKS:
		_finish()
	return false


# Forces from _physics_process on a held space: 4 ticks of F, then one step.
func _drive_outside() -> void:
	var body: RigidBody3D = outside["body"]
	if frame == 10:
		outside_before = body.linear_velocity.x
	if frame >= 10 and frame < 14:
		body.apply_central_force(Vector3(ACCEL * body.mass, 0, 0))
	if frame == 14:
		_step(outside, 1)
		var dv: float = body.linear_velocity.x - outside_before
		_check(
			(
				"outside a callback, forces of 4 held ticks act on the next step together (dv = %.4f)"
				% dv
			),
			absf(dv - 4.0 * ACCEL * FIXED_STEP) < 1e-4
		)


func _finish() -> void:
	for driver: Dictionary in drivers:
		var body: PushBody = driver["body"]
		var steps: int = int(PhysicsServer3D.call(&"space_get_step_count", driver["space"]))
		var expected: float = float(steps) * ACCEL * FIXED_STEP
		_check(
			(
				"%s: %d steps, velocity %.5f (expected %.5f)"
				% [driver["name"], steps, body.linear_velocity.x, expected]
			),
			steps > 20 and absf(body.linear_velocity.x - expected) < 1e-3
		)
		_check(
			(
				"%s: _integrate_forces ran %d times for %d steps"
				% [driver["name"], body.integrations, steps]
			),
			body.integrations == steps + 1
		)
	if failures == 0:
		print("RESULT: PASS - one _integrate_forces per step for every driver")
	else:
		print("RESULT: FAIL - %d check(s) failed" % failures)
	quit(0 if failures == 0 else 1)


func _check(what: String, ok: bool) -> void:
	print(("ok   " if ok else "FAIL ") + what)
	if not ok:
		failures += 1
