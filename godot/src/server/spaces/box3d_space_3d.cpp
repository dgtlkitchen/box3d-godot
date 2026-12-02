#include "box3d_space_3d.hpp"

#include "../joints/box3d_joint_impl_3d.hpp"
#include "../misc/box3d_globals.hpp"
#include "../misc/type_conversions.hpp"
#include "../objects/box3d_area_impl_3d.hpp"
#include "../objects/box3d_body_impl_3d.hpp"
#include "../objects/box3d_physics_direct_body_state_3d.hpp"
#include "../objects/box3d_shaped_object_impl_3d.hpp"
#include "../servers/box3d_physics_server_3d.hpp"
#include "box3d_physics_direct_space_state_3d.hpp"
#include "box3d_user_data.h"

#include <box3d/box3d.h>

#include <algorithm>

namespace {
// Collision exceptions are Box3D filter joints between the two owner bodies, which do not
// reach a hidden height-map body (WP-1024). Height-map shapes enable custom filtering, so
// Box3D asks here before pairing them; the exception maps are only written between steps.
bool exception_filter(Box3DShapedObjectImpl3D* p_object_a, Box3DShapedObjectImpl3D* p_object_b) {
	auto* body_a = dynamic_cast<Box3DBodyImpl3D*>(p_object_a);
	auto* body_b = dynamic_cast<Box3DBodyImpl3D*>(p_object_b);
	if (body_a == nullptr || body_b == nullptr) {
		return true;
	}
	return !body_a->get_collision_exceptions().has(body_b->get_rid()) &&
		   !body_b->get_collision_exceptions().has(body_a->get_rid());
}

// Box3D's own rule over the 32-bit layer and mask a node shape carries in its low halves
// (see Box3DWorld::to_shared_filter): both masks must hold the other layer.
bool node_layers_collide(const b3Filter& p_a, const b3Filter& p_b) {
	const uint64_t low = 0xFFFFFFFFull;
	return ((p_a.categoryBits & low) & (p_b.maskBits & low)) != 0 &&
		   ((p_b.categoryBits & low) & (p_a.maskBits & low)) != 0;
}
} // namespace

// The one custom filter of a space's b3World (Box3D holds a single slot per world). Box3D
// calls it only for a pair that already passed the filter bits and where at least one
// shape enabled custom filtering: server height-map shapes, and every Box3D* node shape in
// a shared world (WP-1025). It routes by owner:
// - two server objects: the collision exceptions of hidden height-map bodies (WP-1024);
// - two node shapes: Box3D's both-masks rule on the node layers, exactly as in a world of
//   their own, then the node binding's filter (Box3DContactRules) if one is installed;
// - one of each: Godot's either-mask rule already decided it through the bits; only the
//   node binding's filter is asked.
bool Box3DSpace3D::shared_filter(b3ShapeId p_shape_a, b3ShapeId p_shape_b, void* p_context) {
	auto* space = static_cast<Box3DSpace3D*>(p_context);
	void* data_a = b3Body_GetUserData(b3Shape_GetBody(p_shape_a));
	void* data_b = b3Body_GetUserData(b3Shape_GetBody(p_shape_b));
	auto* object_a = box3d_server_object<Box3DShapedObjectImpl3D>(data_a);
	auto* object_b = box3d_server_object<Box3DShapedObjectImpl3D>(data_b);
	if (object_a != nullptr && object_b != nullptr) {
		return exception_filter(object_a, object_b);
	}
	if (object_a == nullptr && object_b == nullptr) {
		const b3Filter filter_a = b3Shape_GetFilter(p_shape_a);
		const b3Filter filter_b = b3Shape_GetFilter(p_shape_b);
		// A shared positive group collides whatever the bits say (b3ShouldShapesCollide).
		const bool same_positive_group = filter_a.groupIndex == filter_b.groupIndex && filter_a.groupIndex > 0;
		if (!same_positive_group && !node_layers_collide(filter_a, filter_b)) {
			return false;
		}
	}
	if (space->node_filter != nullptr) {
		return space->node_filter(p_shape_a, p_shape_b, space->node_filter_context);
	}
	return true;
}

Box3DSpace3D::Box3DSpace3D() {
	b3WorldDef def = b3DefaultWorldDef();
	// Physics spec §4: the worker count comes from physics/box3d/worker_count, read when
	// the space is created. With no task callbacks set, any count above 1 engages Box3D's
	// internal scheduler; Box3D's results do not depend on the count.
	def.workerCount = box3d_worker_count();
	world_id = b3CreateWorld(&def);
	b3World_SetCustomFilterCallback(world_id, &Box3DSpace3D::shared_filter, this);
	// Tagged, so a Box3DWorld node can tell a server world from its own (WP-1025).
	b3World_SetUserData(world_id, box3d_server_user_data(this));

	direct_state = memnew(Box3DPhysicsDirectSpaceState3D);
	direct_state->set_space(this);
}

Box3DSpace3D::~Box3DSpace3D() {
	// Copy first: a listener detaches itself from inside the call.
	const std::vector<Box3DSpaceListener*> leaving = listeners;
	for (Box3DSpaceListener* listener : leaving) {
		listener->space_destroyed();
	}
	listeners.clear();
	if (direct_state != nullptr) {
		memdelete(direct_state);
		direct_state = nullptr;
	}
	if (B3_IS_NON_NULL(world_id)) {
		b3DestroyWorld(world_id);
		world_id = b3_nullWorldId;
	}
}

double Box3DSpace3D::get_param(PhysicsServer3D::SpaceParameter p_param) const {
	switch (p_param) {
	case PhysicsServer3D::SPACE_PARAM_CONTACT_RECYCLE_RADIUS:
		return b3World_GetContactRecycleDistance(world_id);
	case PhysicsServer3D::SPACE_PARAM_CONTACT_MAX_SEPARATION:
		return 0.0;
	case PhysicsServer3D::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION:
		return 0.0;
	case PhysicsServer3D::SPACE_PARAM_CONTACT_DEFAULT_BIAS:
		return 0.0;
	case PhysicsServer3D::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD:
		return 0.05;
	case PhysicsServer3D::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD:
		return 0.05;
	case PhysicsServer3D::SPACE_PARAM_BODY_TIME_TO_SLEEP:
		return 0.5;
	case PhysicsServer3D::SPACE_PARAM_SOLVER_ITERATIONS:
		return box3d_substep_count();
	default:
		return 0.0;
	}
}

void Box3DSpace3D::set_param(PhysicsServer3D::SpaceParameter p_param, double p_value) {
	switch (p_param) {
	case PhysicsServer3D::SPACE_PARAM_CONTACT_RECYCLE_RADIUS:
		b3World_SetContactRecycleDistance(world_id, (float)p_value);
		break;
	default:
		// No direct Box3D equivalent for the remaining space parameters.
		break;
	}
}

void Box3DSpace3D::set_default_area(Box3DAreaImpl3D* p_area) {
	default_area = p_area;
}

void Box3DSpace3D::register_body(Box3DBodyImpl3D* p_body) {
	bodies[p_body->get_rid().get_id()] = p_body;
}

void Box3DSpace3D::unregister_body(Box3DBodyImpl3D* p_body) {
	bodies.erase(p_body->get_rid().get_id());
}

void Box3DSpace3D::register_area(Box3DAreaImpl3D* p_area) {
	areas[p_area->get_rid().get_id()] = p_area;
}

void Box3DSpace3D::unregister_area(Box3DAreaImpl3D* p_area) {
	areas.erase(p_area->get_rid().get_id());
}

void Box3DSpace3D::add_listener(Box3DSpaceListener* p_listener) {
	if (p_listener != nullptr && std::find(listeners.begin(), listeners.end(), p_listener) == listeners.end()) {
		listeners.push_back(p_listener);
	}
}

void Box3DSpace3D::remove_listener(Box3DSpaceListener* p_listener) {
	listeners.erase(std::remove(listeners.begin(), listeners.end(), p_listener), listeners.end());
}

void Box3DSpace3D::set_node_filter(b3CustomFilterFcn* p_filter, void* p_context) {
	node_filter = p_filter;
	node_filter_context = p_filter != nullptr ? p_context : nullptr;
}

void Box3DSpace3D::step(float p_step) {
	last_step = p_step;

	if (default_area != nullptr) {
		b3World_SetGravity(world_id, godot_to_b3(default_area->compute_gravity(Vector3())));
	}

	_apply_area_overrides();

	for (const auto& entry : bodies) {
		entry.second->pre_step();
	}

	// Copies: a listener may leave (its node freed) while another one runs.
	const std::vector<Box3DSpaceListener*> pre = listeners;
	for (Box3DSpaceListener* listener : pre) {
		listener->space_pre_step(p_step);
	}

	b3World_Step(world_id, p_step, box3d_substep_count());
	step_count++;
	stepped_since_flush = true;

	// Before any user code can run (the Box3DWorld signals below): a joint that broke in
	// this step is gone before the next one, and its bodies are awake.
	_break_joints();
	_pull_body_events();
	_pull_sensor_events();

	// Manifold pointers are only valid until the next step, so cache contacts now.
	for (const auto& entry : bodies) {
		Box3DBodyImpl3D* body = entry.second;
		if (body->get_mode() == PhysicsServer3D::BODY_MODE_KINEMATIC) {
			// Snap hidden height-map bodies onto the owner's new pose for the queries
			// that run before the next step.
			body->sync_aux_bodies();
		}
		body->refresh_contacts();
	}

	// The nodes read the same event arrays; they are valid until the next step.
	const std::vector<Box3DSpaceListener*> post = listeners;
	for (Box3DSpaceListener* listener : post) {
		if (std::find(listeners.begin(), listeners.end(), listener) != listeners.end()) {
			listener->space_post_step(p_step);
		}
	}
}

// Godot walks areas highest priority first, so a REPLACE there wins; ties stay stable.
struct AreaPriorityComparator {
	bool operator()(Box3DAreaImpl3D* p_a, Box3DAreaImpl3D* p_b) const {
		if (p_a->get_priority() != p_b->get_priority()) {
			return p_a->get_priority() > p_b->get_priority();
		}
		return p_a->get_rid().get_id() > p_b->get_rid().get_id();
	}
};

Box3DSpace3D::AreaOverrides Box3DSpace3D::compute_area_overrides(Box3DBodyImpl3D* p_body) const {
	AreaOverrides result;

	LocalVector<Box3DAreaImpl3D*> overlapping;
	for (const auto& entry : areas) {
		Box3DAreaImpl3D* area = entry.second;
		if (area->get_gravity_mode() == PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED &&
			area->get_linear_damp_mode() == PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED &&
			area->get_angular_damp_mode() == PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED) {
			continue;
		}
		if (area->get_overlaps().has(p_body->get_rid())) {
			overlapping.push_back(area);
		}
	}
	overlapping.sort_custom<AreaPriorityComparator>();

	bool gravity_done = false;
	bool linear_done = false;
	bool angular_done = false;

	for (Box3DAreaImpl3D* area : overlapping) {
		const PhysicsServer3D::AreaSpaceOverrideMode gravity_mode = area->get_gravity_mode();
		if (!gravity_done && gravity_mode != PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED) {
			const Vector3 gravity = area->compute_gravity(p_body->get_transform().origin);
			result.affects_gravity = true;
			switch (gravity_mode) {
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE:
				result.gravity += gravity;
				break;
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE_REPLACE:
				result.gravity += gravity;
				result.replaces_world_gravity = true;
				gravity_done = true;
				break;
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE:
				result.gravity = gravity;
				result.replaces_world_gravity = true;
				gravity_done = true;
				break;
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE_COMBINE:
				result.gravity = gravity;
				result.replaces_world_gravity = true;
				break;
			default:
				break;
			}
		}

		const PhysicsServer3D::AreaSpaceOverrideMode linear_mode = area->get_linear_damp_mode();
		if (!linear_done && linear_mode != PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED) {
			const real_t damp = area->get_linear_damp();
			switch (linear_mode) {
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE:
				result.linear_damp += damp;
				break;
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE_REPLACE:
				result.linear_damp += damp;
				linear_done = true;
				break;
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE:
				result.linear_damp = damp;
				linear_done = true;
				break;
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE_COMBINE:
				result.linear_damp = damp;
				break;
			default:
				break;
			}
		}

		const PhysicsServer3D::AreaSpaceOverrideMode angular_mode = area->get_angular_damp_mode();
		if (!angular_done && angular_mode != PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED) {
			const real_t damp = area->get_angular_damp();
			switch (angular_mode) {
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE:
				result.angular_damp += damp;
				break;
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE_REPLACE:
				result.angular_damp += damp;
				angular_done = true;
				break;
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE:
				result.angular_damp = damp;
				angular_done = true;
				break;
			case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE_COMBINE:
				result.angular_damp = damp;
				break;
			default:
				break;
			}
		}
	}

	if (!linear_done && default_area != nullptr) {
		result.linear_damp += default_area->get_linear_damp();
	}
	if (!angular_done && default_area != nullptr) {
		result.angular_damp += default_area->get_angular_damp();
	}

	if (p_body->get_linear_damp_mode() == PhysicsServer3D::BODY_DAMP_MODE_REPLACE) {
		result.linear_damp = p_body->get_linear_damping();
	} else {
		result.linear_damp += p_body->get_linear_damping();
	}
	if (p_body->get_angular_damp_mode() == PhysicsServer3D::BODY_DAMP_MODE_REPLACE) {
		result.angular_damp = p_body->get_angular_damping();
	} else {
		result.angular_damp += p_body->get_angular_damping();
	}

	return result;
}

void Box3DSpace3D::_apply_area_overrides() {
	for (const auto& entry : bodies) {
		Box3DBodyImpl3D* body = entry.second;
		if (!body->has_body_id() || body->is_omitting_force_integration()) {
			continue;
		}

		const AreaOverrides overrides = compute_area_overrides(body);

		b3Body_SetLinearDamping(body->get_body_id(), (float)overrides.linear_damp);
		b3Body_SetAngularDamping(body->get_body_id(), (float)overrides.angular_damp);

		if (!overrides.affects_gravity) {
			b3Body_SetGravityScale(body->get_body_id(), (float)body->get_gravity_scale());
			continue;
		}

		// Box3D has no per-body gravity vector, so contribute the area gravity as an
		// equivalent velocity delta. A force would divide by mass and damp differently.
		const float world_scale = overrides.replaces_world_gravity ? 0.0f : (float)body->get_gravity_scale();
		b3Body_SetGravityScale(body->get_body_id(), world_scale);
		const Vector3 delta = overrides.gravity * body->get_gravity_scale() * last_step;
		const b3Vec3 velocity = b3Body_GetLinearVelocity(body->get_body_id());
		b3Body_SetLinearVelocity(body->get_body_id(), b3Add(velocity, godot_to_b3(delta)));
	}
}

void Box3DSpace3D::_break_joints() {
	broken_joints.clear();
	// Box3D reports an awake joint whose constraint force or torque reached its threshold
	// in any sub-step of this step. The thresholds of server joints are FLT_MAX unless a
	// break threshold is set, so every server joint reported here breaks. Box3D lists the
	// events in its joint-id order, the same with any worker count; they are broken (and
	// reported) in RID order, i.e. creation order, all the same.
	const b3JointEvents events = b3World_GetJointEvents(world_id);
	std::vector<Box3DJointImpl3D*> breaking;
	for (int i = 0; i < events.count; i++) {
		const b3JointEvent& event = events.jointEvents[i];
		// Null for a Box3D* node's joint in a shared world; the node reports its own.
		auto* joint = box3d_server_object<Box3DJointImpl3D>(event.userData);
		if (joint == nullptr || !joint->has_joint_id() || !B3_ID_EQUALS(joint->get_joint_id(), event.jointId)) {
			continue;
		}
		breaking.push_back(joint);
	}
	std::sort(breaking.begin(), breaking.end(), [](Box3DJointImpl3D* p_a, Box3DJointImpl3D* p_b) {
		return p_a->get_rid().get_id() < p_b->get_rid().get_id();
	});
	for (Box3DJointImpl3D* joint : breaking) {
		joint->break_joint(step_count);
		broken_joints.push_back(joint->get_rid());
	}
}

void Box3DSpace3D::_pull_body_events() {
	// event.userData is set to the raw C++ object pointer at body creation time (see
	// Box3DBodyImpl3D::_create_body_id / Box3DAreaImpl3D::_create_body_id), but both
	// regular bodies AND area-backing kinematic bodies generate move events (areas move
	// too). The two are sibling classes under Box3DShapedObjectImpl3D, not related to
	// each other, so a blind static_cast<Box3DBodyImpl3D*> on an area's userData produces
	// a garbage pointer and crashes. dynamic_cast safely yields nullptr for area bodies.
	const b3BodyEvents events = b3World_GetBodyEvents(world_id);
	for (int i = 0; i < events.moveCount; i++) {
		const b3BodyMoveEvent& event = events.moveEvents[i];
		// Null for a Box3D* node body in a shared world (WP-1025); the node reads its own.
		auto* body = dynamic_cast<Box3DBodyImpl3D*>(box3d_server_object<Box3DShapedObjectImpl3D>(event.userData));
		if (body == nullptr || !body->get_state_sync_callback().is_valid()) {
			continue;
		}
		body->set_needs_state_sync(true);
	}
}

void Box3DSpace3D::_pull_sensor_events() {
	const b3SensorEvents events = b3World_GetSensorEvents(world_id);

	for (int i = 0; i < events.beginCount; i++) {
		const b3SensorBeginTouchEvent& event = events.beginEvents[i];
		if (!b3Shape_IsValid(event.sensorShapeId) || !b3Shape_IsValid(event.visitorShapeId)) {
			continue;
		}
		const b3BodyId sensor_body_id = b3Shape_GetBody(event.sensorShapeId);
		const b3BodyId visitor_body_id = b3Shape_GetBody(event.visitorShapeId);
		// A sensor of a Box3D* node, or a node body visiting an Area3D, is not the server's
		// (WP-1025): Area3D does not report Box3D* node bodies.
		auto* sensor_object = box3d_server_object<Box3DShapedObjectImpl3D>(b3Body_GetUserData(sensor_body_id));
		auto* area = dynamic_cast<Box3DAreaImpl3D*>(sensor_object);
		auto* other = box3d_server_object<Box3DShapedObjectImpl3D>(b3Body_GetUserData(visitor_body_id));
		if (area == nullptr || other == nullptr || other == area) {
			continue;
		}

		SensorPair pair;
		pair.area = area->get_rid();
		pair.other = other->get_rid();
		pair.other_instance_id = other->get_instance_id();
		pair.other_is_area = dynamic_cast<Box3DAreaImpl3D*>(other) != nullptr;
		sensor_pairs.insert({b3StoreShapeId(event.sensorShapeId), b3StoreShapeId(event.visitorShapeId)}, pair);

		if (area->add_overlap(pair.other)) {
			_queue_area_event(*area, pair, PhysicsServer3D::AREA_BODY_ADDED);
		}
	}

	for (int i = 0; i < events.endCount; i++) {
		const b3SensorEndTouchEvent& event = events.endEvents[i];
		const SensorPairKey key{b3StoreShapeId(event.sensorShapeId), b3StoreShapeId(event.visitorShapeId)};
		const SensorPair* pair = sensor_pairs.getptr(key);
		if (pair == nullptr) {
			continue;
		}

		Box3DAreaImpl3D* area = Box3DPhysicsServer3D::get_singleton()->get_area(pair->area);
		if (area != nullptr && area->remove_overlap(pair->other)) {
			_queue_area_event(*area, *pair, PhysicsServer3D::AREA_BODY_REMOVED);
		}
		sensor_pairs.erase(key);
	}
}

void Box3DSpace3D::_queue_area_event(const Box3DAreaImpl3D& p_area, const SensorPair& p_pair,
									 PhysicsServer3D::AreaBodyStatus p_status) {
	const Callable& callback =
		p_pair.other_is_area ? p_area.get_area_monitor_callback() : p_area.get_body_monitor_callback();
	if (!callback.is_valid()) {
		return;
	}

	PendingAreaEvent event;
	event.callback = callback;
	event.status = p_status;
	event.other_rid = p_pair.other;
	event.other_instance_id = p_pair.other_instance_id;
	pending_area_events.push_back(event);
}

// Mirrors GodotBody3D::call_queries: force integration then state sync, back to back, so a
// node that applies forces from its state-sync callback has them picked up by the next step.
void Box3DSpace3D::_call_body_queries() {
	LocalVector<RID> body_rids;
	body_rids.reserve(bodies.size());
	for (const auto& entry : bodies) {
		body_rids.push_back(entry.second->get_rid());
	}

	// Callbacks may detach or free bodies, so re-resolve each RID instead of holding a
	// pointer across the call.
	for (const RID& body_rid : body_rids) {
		Box3DBodyImpl3D* body = Box3DPhysicsServer3D::get_singleton()->get_body(body_rid);
		if (body == nullptr || body->get_space() != this) {
			continue;
		}

		const Callable integration_callback = body->get_force_integration_callback();
		if (integration_callback.is_valid()) {
			const Variant userdata = body->get_force_integration_userdata();
			Array arguments;
			if (userdata.get_type() == Variant::NIL) {
				arguments.resize(1);
				arguments[0] = body->get_direct_state_or_null();
			} else {
				arguments.resize(2);
				arguments[0] = body->get_direct_state_or_null();
				arguments[1] = userdata;
			}
			integration_callback.callv(arguments);
		}

		body = Box3DPhysicsServer3D::get_singleton()->get_body(body_rid);
		if (body == nullptr || body->get_space() != this) {
			continue;
		}
		// Godot syncs every awake body, not just ones Box3D reported as moved: nodes like
		// VehicleBody3D drive themselves from this callback and would never start moving.
		if (body->is_sleeping() && !body->needs_state_sync()) {
			continue;
		}
		const Callable sync_callback = body->get_state_sync_callback();
		if (sync_callback.is_valid()) {
			Array arguments;
			arguments.resize(1);
			arguments[0] = body->get_direct_state_or_null();
			sync_callback.callv(arguments);
		}
		body->set_needs_state_sync(false);
	}
}

void Box3DSpace3D::flush_queries() {
	flushing_queries = true;

	// Only the first flush after a step runs the body callbacks: a held space, or one
	// stepped by hand inside a tick, must not integrate forces again on a tick with no
	// step, or forces would pile up per Godot tick instead of per step.
	if (stepped_since_flush) {
		stepped_since_flush = false;
		_call_body_queries();
	}

	for (const PendingAreaEvent& event : pending_area_events) {
		Array arguments;
		arguments.resize(5);
		arguments[0] = event.status;
		arguments[1] = event.other_rid;
		arguments[2] = event.other_instance_id;
		arguments[3] = 0;
		arguments[4] = 0;
		event.callback.callv(arguments);
	}
	pending_area_events.clear();

	flushing_queries = false;
}
