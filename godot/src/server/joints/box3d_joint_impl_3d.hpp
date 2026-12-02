#pragma once

#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/transform3d.hpp>

#include <box3d/id.h>
#include <box3d/math_functions.h>

#include <cstdint>

using namespace godot;

class Box3DBodyImpl3D;

// What the server keeps per joint RID, across _joint_clear() and every _joint_make_*()
// (WP-1029): Godot re-makes a joint whenever its node reconfigures, and the authoring
// code may set these before the node has made the joint at all.
struct Box3DJointMeta {
	// Break thresholds in newtons and newton-metres. 0 (the default) means "never".
	real_t break_force = 0.0;
	real_t break_torque = 0.0;
	// A broken joint stays broken for the life of its RID: a re-make does not mend it.
	bool broken = false;
	// The space's step count (space_get_step_count) of the step that broke it; 0 if intact.
	uint64_t break_step = 0;
	// SliderJoint3D motor (W3): Godot's SliderJointParam has no motor, so it is set by RID.
	bool motor_enabled = false;
	real_t motor_target_velocity = 0.0;
	real_t motor_max_force = 0.0;
};

// Base for pin/hinge/slider joint wrappers. Box3D joints are created eagerly against two
// live b3BodyIds (unlike Godot's PhysicsServer3D API, which allows _joint_make_* to be
// called with bodies that may not yet be attached to a space) so, similar to
// Box3DShapedObjectImpl3D, the b3JointId is only created once both bodies have a valid
// b3BodyId; until then all construction state is cached here.
class Box3DJointImpl3D {
  public:
	virtual ~Box3DJointImpl3D();

	virtual PhysicsServer3D::JointType get_type() const { return PhysicsServer3D::JOINT_TYPE_MAX; }

	RID get_rid() const { return rid; }

	void set_rid(const RID& p_rid) { rid = p_rid; }

	Box3DBodyImpl3D* get_body_a() const { return body_a; }

	Box3DBodyImpl3D* get_body_b() const { return body_b; }

	b3JointId get_joint_id() const { return joint_id; }

	bool has_joint_id() const { return B3_IS_NON_NULL(joint_id); }

	bool is_collision_disabled() const { return collision_disabled; }

	void set_collision_disabled(bool p_disabled);

	const Transform3D& get_local_frame_a() const { return local_frame_a; }

	const Transform3D& get_local_frame_b() const { return local_frame_b; }

	// Applied to the live joint without rebuilding, so the solver keeps its warm start.
	void set_local_frame_a(const Transform3D& p_frame);

	void set_local_frame_b(const Transform3D& p_frame);

	// Called by the server once both bodies (or either body's space attachment) may have
	// changed, to (re)build the live b3JointId if both bodies now have a b3BodyId. A null
	// body B anchors body A to the world (Godot's Joint3D with one body): the joint then
	// gets its own shapeless static Box3D body at the origin, and local frame B is in
	// world space, as Godot passes it (WP-1029).
	void rebuild();

	// Per-RID settings owned by the server (null for collision-exception filter joints).
	void set_meta(Box3DJointMeta* p_meta) { meta = p_meta; }

	Box3DJointMeta* get_meta() const { return meta; }

	// Pushes the meta's break thresholds to the live joint (0 or less: never).
	void apply_break_thresholds();

	// Destroys the live joint for good (it stays broken for this RID) and records the
	// step that broke it. Called by the space right after that step (WP-1029 W2).
	void break_joint(uint64_t p_step);

  protected:
	Box3DJointImpl3D(Box3DBodyImpl3D* p_body_a, Box3DBodyImpl3D* p_body_b, const Transform3D& p_local_frame_a,
					 const Transform3D& p_local_frame_b);

	virtual b3JointId _create_joint_id(b3WorldId p_world_id, b3BodyId p_body_a, b3BodyId p_body_b,
									   b3Transform p_local_frame_a, b3Transform p_local_frame_b) = 0;

	void _destroy_joint_id();

	Box3DJointMeta* meta = nullptr;

	Transform3D local_frame_a;
	Transform3D local_frame_b;

  private:
	RID rid;
	Box3DBodyImpl3D* body_a = nullptr;
	Box3DBodyImpl3D* body_b = nullptr;
	b3JointId joint_id = b3_nullJointId;
	// The world anchor for a joint with no body B.
	b3BodyId anchor_id = b3_nullBodyId;
	bool collision_disabled = false;
};
