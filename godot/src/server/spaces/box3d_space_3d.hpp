#pragma once

#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/templates/hash_map.hpp>
#include <godot_cpp/templates/hash_set.hpp>
#include <godot_cpp/templates/local_vector.hpp>
#include <godot_cpp/variant/callable.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/transform3d.hpp>

#include <box3d/id.h>
#include <box3d/types.h>

#include "box3d_space_listener.hpp"

#include <cstdint>
#include <map>
#include <vector>

using namespace godot;

class Box3DAreaImpl3D;
class Box3DBodyImpl3D;
class Box3DPhysicsDirectSpaceState3D;
class Box3DShapedObjectImpl3D;

// Wraps one b3WorldId 1:1. Owns per-step event draining: b3World_Step's event arrays are
// transient (Box3D documents them as becoming invalid once bodies/shapes are destroyed),
// and _step()/_flush_queries() are separate engine-driven calls, so every event is
// converted into a queued descriptor immediately after b3World_Step returns rather than
// held onto across the _step/_flush_queries boundary (see step()).
class Box3DSpace3D {
  public:
	explicit Box3DSpace3D();

	~Box3DSpace3D();

	b3WorldId get_world_id() const { return world_id; }

	RID get_rid() const { return rid; }

	void set_rid(const RID& p_rid) { rid = p_rid; }

	bool is_active() const { return active; }

	void set_active(bool p_active) { active = p_active; }

	double get_param(PhysicsServer3D::SpaceParameter p_param) const;

	void set_param(PhysicsServer3D::SpaceParameter p_param, double p_value);

	Box3DAreaImpl3D* get_default_area() const { return default_area; }

	void set_default_area(Box3DAreaImpl3D* p_area);

	Box3DPhysicsDirectSpaceState3D* get_direct_state() const { return direct_state; }

	float get_last_step() const { return last_step; }

	bool is_flushing_queries() const { return flushing_queries; }

	void register_body(Box3DBodyImpl3D* p_body);

	void unregister_body(Box3DBodyImpl3D* p_body);

	void register_area(Box3DAreaImpl3D* p_area);

	void unregister_area(Box3DAreaImpl3D* p_area);

	// Applies area gravity/damp overrides + constant-force accumulators, steps the world
	// once by p_step with the configured sub-steps, then immediately drains every Box3D
	// event array into the pending queues below. The server always passes the fixed step
	// (box3d_fixed_step(), physics spec §4), never Godot's delta (WP-1025).
	void step(float p_step);

	// Steps taken since the space was created (one per server step while active).
	uint64_t get_step_count() const { return step_count; }

	// The server joints broken by the most recent step, in RID order (WP-1029 W2).
	const LocalVector<RID>& get_broken_joints() const { return broken_joints; }

	// A held space keeps its place among the active spaces (its copy-back to nodes and
	// its queries keep working), but the server's automatic step skips it (WP-1025 W5).
	bool is_step_held() const { return step_held; }

	void set_step_held(bool p_held) { step_held = p_held; }

	// --- Sharing the b3World with Box3DWorld nodes (WP-1025) ---

	void add_listener(Box3DSpaceListener* p_listener);

	void remove_listener(Box3DSpaceListener* p_listener);

	// The node binding's own custom filter (Box3DContactRules), consulted for pairs that
	// involve a node shape. The space keeps Box3D's single custom-filter slot for itself.
	void set_node_filter(b3CustomFilterFcn* p_filter, void* p_context);

	// Drains the pending queues, invoking every queued callable directly (this call *is*
	// the deferred point, so callables run synchronously here rather than via
	// call_deferred).
	void flush_queries();

	struct AreaOverrides {
		// Area contribution only; world gravity is added on top unless replaces_world is set.
		Vector3 gravity;
		real_t linear_damp = 0.0;
		real_t angular_damp = 0.0;
		bool affects_gravity = false;
		bool replaces_world_gravity = false;
	};

	// Resolves the areas overlapping a body into the gravity and damping it should feel.
	AreaOverrides compute_area_overrides(Box3DBodyImpl3D* p_body) const;

  private:
	struct PendingAreaEvent {
		Callable callback;
		PhysicsServer3D::AreaBodyStatus status = PhysicsServer3D::AREA_BODY_ADDED;
		RID other_rid;
		uint64_t other_instance_id = 0;
	};

	// End events can name shapes that were already destroyed, so pairs are resolved from begin time.
	struct SensorPairKey {
		uint64_t sensor = 0;
		uint64_t visitor = 0;

		static uint32_t hash(const SensorPairKey& p_key) {
			return hash_fmix32(hash_murmur3_one_64(p_key.visitor, hash_murmur3_one_64(p_key.sensor)));
		}

		bool operator==(const SensorPairKey& p_other) const {
			return sensor == p_other.sensor && visitor == p_other.visitor;
		}
	};

	struct SensorPair {
		RID area;
		RID other;
		uint64_t other_instance_id = 0;
		bool other_is_area = false;
	};

	void _call_body_queries();

	void _apply_area_overrides();

	void _pull_body_events();

	void _pull_sensor_events();

	// Breaks every server joint whose threshold the step exceeded, in RID order.
	void _break_joints();

	void _queue_area_event(const Box3DAreaImpl3D& p_area, const SensorPair& p_pair,
						   PhysicsServer3D::AreaBodyStatus p_status);

	RID rid;
	b3WorldId world_id = b3_nullWorldId;
	Box3DPhysicsDirectSpaceState3D* direct_state = nullptr;
	Box3DAreaImpl3D* default_area = nullptr;

	static bool shared_filter(b3ShapeId p_shape_a, b3ShapeId p_shape_b, void* p_context);

	// Ordered by RID id, i.e. creation order, so every walk over them has a stated order
	// that a removal does not reshuffle (physics spec §6.1 rule 6).
	std::map<uint64_t, Box3DBodyImpl3D*> bodies;
	std::map<uint64_t, Box3DAreaImpl3D*> areas;

	// In join order.
	std::vector<Box3DSpaceListener*> listeners;
	b3CustomFilterFcn* node_filter = nullptr;
	void* node_filter_context = nullptr;
	uint64_t step_count = 0;
	LocalVector<RID> broken_joints;
	bool step_held = false;
	// Set by step(), cleared by flush_queries(). Body callbacks (force integration, state
	// sync) run only in the first flush after a step, so each step gets exactly one
	// _integrate_forces whatever the number of Godot ticks around it (WP-1025 review 1).
	// True at creation: the first flush prepares the first step.
	bool stepped_since_flush = true;

	HashMap<SensorPairKey, SensorPair, SensorPairKey> sensor_pairs;
	LocalVector<PendingAreaEvent> pending_area_events;

	float last_step = 0.0f;
	bool active = false;
	bool flushing_queries = false;
};
