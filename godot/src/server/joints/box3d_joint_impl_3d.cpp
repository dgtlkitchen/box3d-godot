#include "box3d_joint_impl_3d.hpp"

#include "../misc/type_conversions.hpp"
#include "../objects/box3d_body_impl_3d.hpp"
#include "../spaces/box3d_space_3d.hpp"
#include "box3d_user_data.h"

#include <box3d/box3d.h>

#include <cfloat>
#include <cmath>

namespace {
// The node binding's convention, kept for the server API: 0 or less (or not finite) means
// "never", which is FLT_MAX to Box3D. Box3D's own 0 would report every awake joint.
float to_box3d_threshold(real_t p_value) {
	if (!(p_value > 0.0) || !std::isfinite((double)p_value)) {
		return FLT_MAX;
	}
	return (float)p_value;
}
} // namespace

Box3DJointImpl3D::Box3DJointImpl3D(Box3DBodyImpl3D* p_body_a, Box3DBodyImpl3D* p_body_b,
								   const Transform3D& p_local_frame_a, const Transform3D& p_local_frame_b)
	: local_frame_a(p_local_frame_a), local_frame_b(p_local_frame_b), body_a(p_body_a), body_b(p_body_b) {}

Box3DJointImpl3D::~Box3DJointImpl3D() {
	_destroy_joint_id();
}

void Box3DJointImpl3D::set_collision_disabled(bool p_disabled) {
	collision_disabled = p_disabled;
	if (has_joint_id()) {
		b3Joint_SetCollideConnected(joint_id, !p_disabled);
	}
}

void Box3DJointImpl3D::set_local_frame_a(const Transform3D& p_frame) {
	// PinJoint3D rewrites its anchors on every transform notification, so skip no-op writes.
	if (local_frame_a == p_frame) {
		return;
	}
	local_frame_a = p_frame;
	if (has_joint_id()) {
		b3Joint_SetLocalFrameA(get_joint_id(), godot_to_b3_transform(p_frame));
	}
}

void Box3DJointImpl3D::set_local_frame_b(const Transform3D& p_frame) {
	if (local_frame_b == p_frame) {
		return;
	}
	local_frame_b = p_frame;
	if (has_joint_id()) {
		b3Joint_SetLocalFrameB(get_joint_id(), godot_to_b3_transform(p_frame));
	}
}

void Box3DJointImpl3D::rebuild() {
	_destroy_joint_id();

	if (body_a == nullptr || !body_a->has_body_id()) {
		return;
	}
	if (body_b != nullptr && !body_b->has_body_id()) {
		return;
	}
	if (body_a->get_space() == nullptr) {
		return;
	}
	if (meta != nullptr && meta->broken) {
		return;
	}

	const b3Transform frame_a = godot_to_b3_transform(local_frame_a);
	const b3Transform frame_b = godot_to_b3_transform(local_frame_b);
	const b3WorldId world_id = body_a->get_space()->get_world_id();

	b3BodyId id_b = b3_nullBodyId;
	if (body_b != nullptr) {
		id_b = body_b->get_body_id();
	} else {
		// Godot's Joint3D with one body passes local frame B in world space; a static
		// body at the origin makes that frame exact. It has no shapes and no user data.
		b3BodyDef def = b3DefaultBodyDef();
		def.type = b3_staticBody;
		anchor_id = b3CreateBody(world_id, &def);
		id_b = anchor_id;
	}

	joint_id = _create_joint_id(world_id, body_a->get_body_id(), id_b, frame_a, frame_b);

	if (!has_joint_id()) {
		_destroy_joint_id();
		return;
	}
	b3Joint_SetCollideConnected(joint_id, !collision_disabled);
	// Tagged, so the space can tell its joints' events from a Box3D* node's (WP-1025).
	b3Joint_SetUserData(joint_id, box3d_server_user_data(this));
	apply_break_thresholds();
}

void Box3DJointImpl3D::apply_break_thresholds() {
	if (!has_joint_id() || !b3Joint_IsValid(joint_id)) {
		return;
	}
	b3Joint_SetForceThreshold(joint_id, to_box3d_threshold(meta != nullptr ? meta->break_force : 0.0));
	b3Joint_SetTorqueThreshold(joint_id, to_box3d_threshold(meta != nullptr ? meta->break_torque : 0.0));
}

void Box3DJointImpl3D::break_joint(uint64_t p_step) {
	_destroy_joint_id();
	if (meta != nullptr) {
		meta->broken = true;
		meta->break_step = p_step;
	}
}

void Box3DJointImpl3D::_destroy_joint_id() {
	if (has_joint_id()) {
		// b3DestroyBody already destroyed this joint if either body went away first.
		// Destroying it wakes both bodies, so a broken joint's bodies move at once.
		if (b3Joint_IsValid(joint_id)) {
			b3DestroyJoint(joint_id, true);
		}
		joint_id = b3_nullJointId;
	}
	if (B3_IS_NON_NULL(anchor_id)) {
		if (b3Body_IsValid(anchor_id)) {
			b3DestroyBody(anchor_id);
		}
		anchor_id = b3_nullBodyId;
	}
}
