#pragma once

#include "box3d_joint_impl_3d.hpp"

// Generic6DOFJoint3D (WP-1029 W1, TR-16). Only the fully locked set-up is supported: every
// axis has its linear and angular limit enabled with lower == upper == 0, and no spring or
// motor flag is on. It becomes a rigid Box3D weld joint (b3WeldJointDef, stiffness 0).
// Every other set-up makes no Box3D joint and prints one error per make naming WP-1027,
// which brings the rest of the 6DOF set-ups.
//
// Godot's Generic6DOFJoint3D calls joint_make_generic_6dof first and only then sends every
// parameter and flag, so the set-up is checked again on each change, and the Box3D joint is
// built or destroyed when it starts or stops being fully locked. The starting values are
// the node's defaults (all axes locked), so a locked node never passes through an unlocked
// state while it is configured.
class Box3DGeneric6DOFJointImpl3D final : public Box3DJointImpl3D {
  public:
	using Param = PhysicsServer3D::G6DOFJointAxisParam;
	using Flag = PhysicsServer3D::G6DOFJointAxisFlag;

	Box3DGeneric6DOFJointImpl3D(Box3DBodyImpl3D* p_body_a, Box3DBodyImpl3D* p_body_b,
								const Transform3D& p_local_frame_a, const Transform3D& p_local_frame_b);

	PhysicsServer3D::JointType get_type() const override { return PhysicsServer3D::JOINT_TYPE_6DOF; }

	real_t get_param(Vector3::Axis p_axis, Param p_param) const;

	void set_param(Vector3::Axis p_axis, Param p_param, real_t p_value);

	bool get_flag(Vector3::Axis p_axis, Flag p_flag) const;

	void set_flag(Vector3::Axis p_axis, Flag p_flag, bool p_enabled);

	// True when the set-up is the fully locked weld.
	bool is_fully_locked() const;

  protected:
	b3JointId _create_joint_id(b3WorldId p_world_id, b3BodyId p_body_a, b3BodyId p_body_b, b3Transform p_local_frame_a,
							   b3Transform p_local_frame_b) override;

  private:
	// Builds or destroys the weld after a change of the set-up.
	void _refresh();

	real_t params[3][PhysicsServer3D::G6DOF_JOINT_MAX] = {};
	bool flags[3][PhysicsServer3D::G6DOF_JOINT_FLAG_MAX] = {};
	bool reported_unsupported = false;
};
