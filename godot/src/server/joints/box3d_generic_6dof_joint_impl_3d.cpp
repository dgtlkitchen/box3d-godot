#include "box3d_generic_6dof_joint_impl_3d.hpp"

#include <box3d/box3d.h>

Box3DGeneric6DOFJointImpl3D::Box3DGeneric6DOFJointImpl3D(Box3DBodyImpl3D* p_body_a, Box3DBodyImpl3D* p_body_b,
														 const Transform3D& p_local_frame_a,
														 const Transform3D& p_local_frame_b)
	: Box3DJointImpl3D(p_body_a, p_body_b, p_local_frame_a, p_local_frame_b) {
	// Generic6DOFJoint3D's defaults: both limits enabled on every axis, all limits 0, no
	// springs or motors; so a new joint is fully locked.
	for (int axis = 0; axis < 3; axis++) {
		flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT] = true;
		flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT] = true;
	}
}

bool Box3DGeneric6DOFJointImpl3D::is_fully_locked() const {
	for (int axis = 0; axis < 3; axis++) {
		const bool* f = flags[axis];
		const real_t* p = params[axis];
		if (!f[PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT] ||
			!f[PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT]) {
			return false;
		}
		if (f[PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_SPRING] ||
			f[PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_SPRING] ||
			f[PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR] ||
			f[PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_MOTOR]) {
			return false;
		}
		if (p[PhysicsServer3D::G6DOF_JOINT_LINEAR_LOWER_LIMIT] != 0.0 ||
			p[PhysicsServer3D::G6DOF_JOINT_LINEAR_UPPER_LIMIT] != 0.0 ||
			p[PhysicsServer3D::G6DOF_JOINT_ANGULAR_LOWER_LIMIT] != 0.0 ||
			p[PhysicsServer3D::G6DOF_JOINT_ANGULAR_UPPER_LIMIT] != 0.0) {
			return false;
		}
	}
	return true;
}

b3JointId Box3DGeneric6DOFJointImpl3D::_create_joint_id(b3WorldId p_world_id, b3BodyId p_body_a, b3BodyId p_body_b,
														b3Transform p_local_frame_a, b3Transform p_local_frame_b) {
	if (!is_fully_locked()) {
		if (!reported_unsupported) {
			reported_unsupported = true;
			ERR_PRINT("Box3D Physics: this Generic6DOFJoint3D set-up is not supported yet, so the joint does "
					  "nothing. Only a fully locked joint (linear and angular limits enabled at 0 on every axis, "
					  "no springs or motors) is supported, as a weld; the other set-ups come with WP-1027.");
		}
		return b3_nullJointId;
	}
	b3WeldJointDef def = b3DefaultWeldJointDef();
	def.base.bodyIdA = p_body_a;
	def.base.bodyIdB = p_body_b;
	def.base.localFrameA = p_local_frame_a;
	def.base.localFrameB = p_local_frame_b;
	// 0 Hz is Box3D's rigid weld (no spring).
	def.linearHertz = 0.0f;
	def.angularHertz = 0.0f;
	return b3CreateWeldJoint(p_world_id, &def);
}

real_t Box3DGeneric6DOFJointImpl3D::get_param(Vector3::Axis p_axis, Param p_param) const {
	ERR_FAIL_INDEX_V((int)p_axis, 3, 0.0);
	ERR_FAIL_INDEX_V((int)p_param, (int)PhysicsServer3D::G6DOF_JOINT_MAX, 0.0);
	return params[p_axis][p_param];
}

void Box3DGeneric6DOFJointImpl3D::set_param(Vector3::Axis p_axis, Param p_param, real_t p_value) {
	ERR_FAIL_INDEX((int)p_axis, 3);
	ERR_FAIL_INDEX((int)p_param, (int)PhysicsServer3D::G6DOF_JOINT_MAX);
	if (params[p_axis][p_param] == p_value) {
		return;
	}
	params[p_axis][p_param] = p_value;
	_refresh();
}

bool Box3DGeneric6DOFJointImpl3D::get_flag(Vector3::Axis p_axis, Flag p_flag) const {
	ERR_FAIL_INDEX_V((int)p_axis, 3, false);
	ERR_FAIL_INDEX_V((int)p_flag, (int)PhysicsServer3D::G6DOF_JOINT_FLAG_MAX, false);
	return flags[p_axis][p_flag];
}

void Box3DGeneric6DOFJointImpl3D::set_flag(Vector3::Axis p_axis, Flag p_flag, bool p_enabled) {
	ERR_FAIL_INDEX((int)p_axis, 3);
	ERR_FAIL_INDEX((int)p_flag, (int)PhysicsServer3D::G6DOF_JOINT_FLAG_MAX);
	if (flags[p_axis][p_flag] == p_enabled) {
		return;
	}
	flags[p_axis][p_flag] = p_enabled;
	_refresh();
}

void Box3DGeneric6DOFJointImpl3D::_refresh() {
	// Only a change between "weld" and "not supported" touches Box3D; parameters with no
	// meaning for a weld (softness, damping, ERP, ...) change nothing.
	if (is_fully_locked() != has_joint_id()) {
		rebuild();
	}
}
