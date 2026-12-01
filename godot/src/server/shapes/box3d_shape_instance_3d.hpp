#pragma once

#include <godot_cpp/variant/transform3d.hpp>

#include <box3d/id.h>

typedef struct b3MeshData b3MeshData;
typedef struct b3HeightFieldData b3HeightFieldData;

class Box3DShapeImpl3D;
class Box3DShapedObjectImpl3D;

// Bridges one body/area attachment (an index inside the owning object's LocalVector) to
// one live b3ShapeId. Needs no separate RID -- it is addressed purely by index inside its
// owning Box3DShapedObjectImpl3D, mirroring godot-jolt's identical design.
//
// Box3D bakes local geometry (sphere center, capsule endpoints, hull vertices/scale) at
// shape-creation time; there is no generic transform setter. So whenever the local
// transform changes, the shape must be destroyed and its geometry rebuilt & recreated
// (or, for sphere/capsule/hull, updated in place via the matching b3Shape_Set* call).
class Box3DShapeInstance3D {
  public:
	Box3DShapeInstance3D() = default;

	Box3DShapeInstance3D(Box3DShapeImpl3D* p_shape, const Transform3D& p_transform)
		: shape(p_shape), transform(p_transform) {}

	Box3DShapeImpl3D* get_shape() const { return shape; }

	void set_shape(Box3DShapeImpl3D* p_shape) { shape = p_shape; }

	const Transform3D& get_transform() const { return transform; }

	void set_transform(const Transform3D& p_transform) { transform = p_transform; }

	bool is_disabled() const { return disabled; }

	void set_disabled(bool p_disabled) { disabled = p_disabled; }

	b3ShapeId get_shape_id() const { return shape_id; }

	void set_shape_id(b3ShapeId p_id) { shape_id = p_id; }

	bool has_shape_id() const { return B3_IS_NON_NULL(shape_id); }

	uint32_t get_index() const { return index; }

	void set_index(uint32_t p_index) { index = p_index; }

	// Set when a trimesh instance needs its local transform baked into its own mesh copy.
	b3MeshData* get_owned_mesh() const { return owned_mesh; }

	void set_owned_mesh(b3MeshData* p_mesh) { owned_mesh = p_mesh; }

	// Height maps (WP-1024): Box3D height fields take no local transform and start at the
	// body origin, so each height-map attachment lives on its own hidden static b3Body
	// (Box3D allows height shapes on static bodies only). aux_body_id is that body, aux_local its pose relative to the
	// owner (the attachment's rotation and offset plus Godot's centring), and owned_height_field a scaled copy of the
	// field when the attachment carries a scale.
	b3BodyId get_aux_body_id() const { return aux_body_id; }

	void set_aux_body_id(b3BodyId p_id) { aux_body_id = p_id; }

	bool has_aux_body() const { return B3_IS_NON_NULL(aux_body_id); }

	const Transform3D& get_aux_local() const { return aux_local; }

	void set_aux_local(const Transform3D& p_local) { aux_local = p_local; }

	b3HeightFieldData* get_owned_height_field() const { return owned_height_field; }

	void set_owned_height_field(b3HeightFieldData* p_field) { owned_height_field = p_field; }

  private:
	Box3DShapeImpl3D* shape = nullptr;
	Transform3D transform;
	b3ShapeId shape_id = b3_nullShapeId;
	b3MeshData* owned_mesh = nullptr;
	b3BodyId aux_body_id = b3_nullBodyId;
	Transform3D aux_local;
	b3HeightFieldData* owned_height_field = nullptr;
	uint32_t index = 0;
	bool disabled = false;
};
