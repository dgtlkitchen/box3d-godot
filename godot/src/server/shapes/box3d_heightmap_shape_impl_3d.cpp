#include "box3d_heightmap_shape_impl_3d.hpp"

#include <box3d/collision.h>

#include <limits>

Box3DHeightMapShapeImpl3D::~Box3DHeightMapShapeImpl3D() {
	if (height_field != nullptr) {
		b3DestroyHeightField(height_field);
		height_field = nullptr;
	}
}

Variant Box3DHeightMapShapeImpl3D::get_data() const {
	Dictionary data;
	data["width"] = width;
	data["depth"] = depth;
	data["heights"] = heights;
	return data;
}

void Box3DHeightMapShapeImpl3D::set_data(const Variant& p_data) {
	ERR_FAIL_COND(p_data.get_type() != Variant::DICTIONARY);

	const Dictionary data = p_data;

	const Variant maybe_heights = data.get("heights", Variant());
	ERR_FAIL_COND(maybe_heights.get_type() != Variant::PACKED_FLOAT32_ARRAY &&
				  maybe_heights.get_type() != Variant::PACKED_FLOAT64_ARRAY);

	const Variant maybe_width = data.get("width", Variant());
	ERR_FAIL_COND(maybe_width.get_type() != Variant::INT);

	const Variant maybe_depth = data.get("depth", Variant());
	ERR_FAIL_COND(maybe_depth.get_type() != Variant::INT);

	if (maybe_heights.get_type() == Variant::PACKED_FLOAT64_ARRAY) {
		const PackedFloat64Array heights64 = maybe_heights;
		heights.resize(heights64.size());
		for (int i = 0; i < heights64.size(); i++) {
			heights.set(i, (float)heights64[i]);
		}
	} else {
		heights = maybe_heights;
	}

	width = maybe_width;
	depth = maybe_depth;

	_rebuild();
}

void Box3DHeightMapShapeImpl3D::_rebuild() {
	if (height_field != nullptr) {
		b3DestroyHeightField(height_field);
		height_field = nullptr;
	}

	if (width < 2 || depth < 2 || heights.size() != width * depth) {
		return;
	}

	height_field = _create_height_field(Vector3(1, 1, 1));

	float min_height = heights[0];
	float max_height = heights[0];
	for (int i = 0; i < heights.size(); i++) {
		min_height = MIN(min_height, heights[i]);
		max_height = MAX(max_height, heights[i]);
	}
	const float half_x = (float)(width - 1) * 0.5f;
	const float half_z = (float)(depth - 1) * 0.5f;
	aabb = AABB(Vector3(-half_x, min_height, -half_z),
				Vector3((float)(width - 1), max_height - min_height, (float)(depth - 1)));
}

b3HeightFieldData* Box3DHeightMapShapeImpl3D::create_scaled_height_field(const Vector3& p_scale) const {
	if (width < 2 || depth < 2 || heights.size() != width * depth) {
		return nullptr;
	}
	return _create_height_field(p_scale);
}

Vector3 Box3DHeightMapShapeImpl3D::get_centring_offset() const {
	return Vector3((real_t)(width - 1) * 0.5f, 0.0f, (real_t)(depth - 1) * 0.5f);
}

b3HeightFieldData* Box3DHeightMapShapeImpl3D::_create_height_field(const Vector3& p_scale) const {
	float min_height = heights[0];
	float max_height = heights[0];
	for (int i = 0; i < heights.size(); i++) {
		const float h = heights[i];
		if (h < min_height) {
			min_height = h;
		}
		if (h > max_height) {
			max_height = h;
		}
	}

	if (min_height == max_height) {
		// Box3D requires a non-degenerate quantization range.
		max_height = min_height + 0.001f;
	}

	// Box3D reads the heights row by row (row = z, column = x), the same order as
	// Godot's map_data, and copies them (quantised to 16 bits over min..max).
	b3HeightFieldDef def = {};
	def.heights = const_cast<float*>(heights.ptr());
	def.materialIndices = nullptr;
	def.scale = b3Vec3{(float)p_scale.x, (float)p_scale.y, (float)p_scale.z};
	def.countX = width;
	def.countZ = depth;
	def.globalMinimumHeight = min_height;
	def.globalMaximumHeight = max_height;
	def.clockwiseWinding = false;

	return b3CreateHeightField(&def);
}
