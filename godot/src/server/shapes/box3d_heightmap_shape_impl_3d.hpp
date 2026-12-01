#pragma once

#include "box3d_shape_impl_3d.hpp"

#include <godot_cpp/variant/packed_float32_array.hpp>

#include <box3d/types.h>

// HeightMapShape3D -> a b3HeightFieldData* built via b3CreateHeightField() and shared by
// every unscaled attachment. Box3D's height field starts at grid corner (0,0) and takes no
// local transform; Godot centres the grid on the shape origin. So every attachment lives on
// its own hidden b3Body placed at owner * attachment * centring offset (WP-1024, see
// Box3DShapedObjectImpl3D::_create_heightmap_instance). Static and kinematic owners only.
class Box3DHeightMapShapeImpl3D final : public Box3DShapeImpl3D {
  public:
	~Box3DHeightMapShapeImpl3D() override;

	ShapeType get_type() const override { return PhysicsServer3D::SHAPE_HEIGHTMAP; }

	Variant get_data() const override;

	void set_data(const Variant& p_data) override;

	AABB get_aabb() const override { return aabb; }

	const b3HeightFieldData* get_height_field() const { return height_field; }

	int get_width() const { return width; }

	int get_depth() const { return depth; }

	// A new field with the given positive per-axis scale (for scaled attachments). The
	// caller owns it and destroys it with b3DestroyHeightField after its shape.
	b3HeightFieldData* create_scaled_height_field(const Vector3& p_scale) const;

	// The grid's half extent in x and z in shape space (unscaled), which Godot centres.
	Vector3 get_centring_offset() const;

  private:
	void _rebuild();

	b3HeightFieldData* _create_height_field(const Vector3& p_scale) const;

	PackedFloat32Array heights;
	int width = 0;
	int depth = 0;
	b3HeightFieldData* height_field = nullptr;
	AABB aabb;
};
