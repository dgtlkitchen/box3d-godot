#include "box3d_shaped_object_impl_3d.hpp"

#include "../misc/type_conversions.hpp"
#include "../shapes/box3d_box_shape_impl_3d.hpp"
#include "../shapes/box3d_capsule_shape_impl_3d.hpp"
#include "../shapes/box3d_concave_polygon_shape_impl_3d.hpp"
#include "../shapes/box3d_convex_polygon_shape_impl_3d.hpp"
#include "../shapes/box3d_cylinder_shape_impl_3d.hpp"
#include "../shapes/box3d_heightmap_shape_impl_3d.hpp"
#include "../shapes/box3d_shape_impl_3d.hpp"
#include "../shapes/box3d_sphere_shape_impl_3d.hpp"
#include "../shapes/box3d_world_boundary_shape_impl_3d.hpp"
#include "../spaces/box3d_space_3d.hpp"
#include "box3d_user_data.h"

#include <box3d/box3d.h>
#include <box3d/collision.h>

namespace {

b3ShapeDef make_shape_def(PhysicsServer3D::ShapeType p_type, uint32_t p_layer, uint32_t p_mask, bool p_is_sensor,
						  void* p_user_data, float p_friction, float p_restitution) {
	const bool is_concave =
		(p_type == PhysicsServer3D::SHAPE_CONCAVE_POLYGON || p_type == PhysicsServer3D::SHAPE_HEIGHTMAP);

	b3ShapeDef def = b3DefaultShapeDef();
	// Tagged: the world may be shared with the Box3D* nodes (box3d_user_data.h, WP-1025).
	def.userData = box3d_server_user_data(p_user_data);
	def.filter = godot_to_b3_filter(p_layer, p_mask);
	def.isSensor = p_is_sensor;
	// A concave shape may be a sensor, but never a sensor visitor (Box3D can't proxy it).
	def.enableSensorEvents = p_is_sensor || !is_concave;
	def.enableContactEvents = !p_is_sensor;
	def.density = 1.0f;
	def.baseMaterial = b3DefaultSurfaceMaterial();
	def.baseMaterial.friction = p_friction;
	def.baseMaterial.restitution = p_restitution;
	return def;
}

// Builds and attaches a live b3ShapeId for the given shape instance, dispatching by
// concrete Box3DShapeImpl3D subtype. p_is_sensor marks every shape on an area body as a
// sensor (per the plan's area-bridging design). Returns b3_nullShapeId if the shape has no
// buildable geometry yet (e.g. a convex hull with fewer than 4 points).
b3ShapeId create_box3d_shape(b3BodyId p_body_id, Box3DShapeInstance3D& p_instance, uint32_t p_layer, uint32_t p_mask,
							 bool p_is_sensor, void* p_user_data, float p_friction, float p_restitution) {
	Box3DShapeImpl3D* shape = p_instance.get_shape();
	if (shape == nullptr || p_instance.is_disabled()) {
		return b3_nullShapeId;
	}

	const PhysicsServer3D::ShapeType type = shape->get_type();
	b3ShapeDef def = make_shape_def(type, p_layer, p_mask, p_is_sensor, p_user_data, p_friction, p_restitution);

	const Transform3D& local = p_instance.get_transform();

	switch (type) {
	case PhysicsServer3D::SHAPE_SEPARATION_RAY:
		// Separation rays only participate in motion queries. Giving a zero-width
		// segment a live fixture would make it affect mass and regular contacts.
		return b3_nullShapeId;

	case PhysicsServer3D::SHAPE_SPHERE: {
		auto* sphere_shape = static_cast<Box3DSphereShapeImpl3D*>(shape);
		b3Sphere sphere;
		sphere.center = godot_to_b3(local.origin);
		sphere.radius = (float)sphere_shape->get_radius();
		return b3CreateSphereShape(p_body_id, &def, &sphere);
	}

	case PhysicsServer3D::SHAPE_CAPSULE: {
		auto* capsule_shape = static_cast<Box3DCapsuleShapeImpl3D*>(shape);
		const float radius = (float)capsule_shape->get_radius();
		const float height = (float)capsule_shape->get_height();
		const float half_seg = MAX(0.0f, height * 0.5f - radius);
		const Vector3 local_c1 = local.xform(Vector3(0, half_seg, 0));
		const Vector3 local_c2 = local.xform(Vector3(0, -half_seg, 0));
		b3Capsule capsule;
		capsule.center1 = godot_to_b3(local_c1);
		capsule.center2 = godot_to_b3(local_c2);
		capsule.radius = radius;
		return b3CreateCapsuleShape(p_body_id, &def, &capsule);
	}

	case PhysicsServer3D::SHAPE_BOX: {
		auto* box_shape = static_cast<Box3DBoxShapeImpl3D*>(shape);
		const Vector3 half = box_shape->get_half_extents();
		const b3Transform box_transform = godot_to_b3_transform(local);
		b3BoxHull box_hull = b3MakeTransformedBoxHull((float)half.x, (float)half.y, (float)half.z, box_transform);
		return b3CreateHullShape(p_body_id, &def, &box_hull.base);
	}

	case PhysicsServer3D::SHAPE_CYLINDER: {
		auto* cylinder_shape = static_cast<Box3DCylinderShapeImpl3D*>(shape);
		const float height = (float)cylinder_shape->get_height();
		b3HullData* cylinder = b3CreateCylinder(height, (float)cylinder_shape->get_radius(), -0.5f * height,
												Box3DCylinderShapeImpl3D::HULL_SIDES);
		ERR_FAIL_NULL_V(cylinder, b3_nullShapeId);
		const b3Transform cylinder_transform = godot_to_b3_transform(local);
		const b3ShapeId shape_id =
			b3CreateTransformedHullShape(p_body_id, &def, cylinder, cylinder_transform, b3Vec3{1.0f, 1.0f, 1.0f});
		b3DestroyHull(cylinder);
		return shape_id;
	}

	case PhysicsServer3D::SHAPE_CONVEX_POLYGON: {
		auto* convex_shape = static_cast<Box3DConvexPolygonShapeImpl3D*>(shape);
		const b3HullData* hull = convex_shape->get_hull();
		if (hull == nullptr) {
			return b3_nullShapeId;
		}
		if (local.origin == Vector3() && local.basis.is_equal_approx(Basis())) {
			return b3CreateHullShape(p_body_id, &def, hull);
		}
		const b3Transform hull_transform = godot_to_b3_transform(local);
		return b3CreateTransformedHullShape(p_body_id, &def, hull, hull_transform, b3Vec3{1.0f, 1.0f, 1.0f});
	}

	case PhysicsServer3D::SHAPE_CONCAVE_POLYGON: {
		auto* mesh_shape = static_cast<Box3DConcavePolygonShapeImpl3D*>(shape);
		def.invokeContactCreation = true;

		// b3CreateMeshShape takes no transform, so an offset or rotated instance needs
		// its own mesh with the local transform baked into the vertices.
		if (local.origin == Vector3() && local.basis.is_equal_approx(Basis())) {
			const b3MeshData* mesh = mesh_shape->get_mesh();
			if (mesh == nullptr) {
				return b3_nullShapeId;
			}
			return b3CreateMeshShape(p_body_id, &def, mesh, b3Vec3{1.0f, 1.0f, 1.0f});
		}

		b3MeshData* baked = Box3DConcavePolygonShapeImpl3D::build_mesh(mesh_shape->get_faces(), local);
		if (baked == nullptr) {
			return b3_nullShapeId;
		}
		p_instance.set_owned_mesh(baked);
		return b3CreateMeshShape(p_body_id, &def, baked, b3Vec3{1.0f, 1.0f, 1.0f});
	}

	case PhysicsServer3D::SHAPE_HEIGHTMAP: {
		// Height maps never live on the owner body: see _create_heightmap_instance().
		ERR_FAIL_V_MSG(b3_nullShapeId, "Box3D: internal error, a height map reached the owner body.");
	}

	case PhysicsServer3D::SHAPE_WORLD_BOUNDARY: {
		auto* boundary_shape = static_cast<Box3DWorldBoundaryShapeImpl3D*>(shape);
		const Plane plane = boundary_shape->get_plane();
		const Vector3 normal = plane.normal.normalized();
		// Build a box hull plate centered `distance` along `normal` from the origin,
		// oriented so its local +Y faces along the plane normal.
		const Vector3 up(0, 1, 0);
		Basis basis;
		if (Math::abs(normal.dot(up)) > 0.999f) {
			basis = Basis::from_euler(Vector3(normal.y < 0 ? Math_PI : 0, 0, 0));
		} else {
			const Vector3 axis = up.cross(normal).normalized();
			const real_t angle = Math::acos(CLAMP(up.dot(normal), -1.0, 1.0));
			basis = Basis(axis, angle);
		}
		const Vector3 origin = normal * (real_t)(plane.d - Box3DWorldBoundaryShapeImpl3D::PLATE_HALF_THICKNESS);
		const Transform3D plate_transform(basis, origin);
		const Transform3D combined = local * plate_transform;
		const b3Transform box_transform = godot_to_b3_transform(combined);
		b3BoxHull box_hull = b3MakeTransformedBoxHull(Box3DWorldBoundaryShapeImpl3D::PLATE_HALF_EXTENT,
													  Box3DWorldBoundaryShapeImpl3D::PLATE_HALF_THICKNESS,
													  Box3DWorldBoundaryShapeImpl3D::PLATE_HALF_EXTENT, box_transform);
		return b3CreateHullShape(p_body_id, &def, &box_hull.base);
	}

	default: {
		ERR_FAIL_V_MSG(b3_nullShapeId, "Box3D: unsupported shape type used on a body.");
	}
	}
}

} // namespace

Box3DShapedObjectImpl3D::~Box3DShapedObjectImpl3D() {
	for (auto& instance : shapes) {
		_destroy_shape_instance(instance);
		if (Box3DShapeImpl3D* shape = instance.get_shape()) {
			shape->remove_owner(this);
		}
	}
	_destroy_body_id();
}

Transform3D Box3DShapedObjectImpl3D::get_transform() const {
	if (has_body_id()) {
		return b3_to_godot(b3Body_GetTransform(body_id));
	}
	return cached_transform;
}

void Box3DShapedObjectImpl3D::set_transform(const Transform3D& p_transform) {
	cached_transform = p_transform;
	if (has_body_id()) {
		const b3Transform t = godot_to_b3_transform(p_transform);
		b3Body_SetTransform(body_id, t.p, t.q);
		// Hidden height-map bodies follow a teleported owner at once.
		sync_aux_bodies();
	}
}

void Box3DShapedObjectImpl3D::set_collision_layer(uint32_t p_layer) {
	Box3DObjectImpl3D::set_collision_layer(p_layer);
	_apply_filter_to_live_shapes();
}

void Box3DShapedObjectImpl3D::set_collision_mask(uint32_t p_mask) {
	Box3DObjectImpl3D::set_collision_mask(p_mask);
	_apply_filter_to_live_shapes();
}

void Box3DShapedObjectImpl3D::_apply_filter_to_live_shapes() {
	// WP-1024: upstream stored the new layer and mask but left live shapes on the old
	// filter until they were rebuilt. Apply it to every live shape, hidden height-map
	// shapes included; invokeContacts drops contacts the new filter no longer allows.
	const b3Filter filter = godot_to_b3_filter(collision_layer, collision_mask);
	for (auto& instance : shapes) {
		if (instance.has_shape_id() && b3Shape_IsValid(instance.get_shape_id())) {
			b3Shape_SetFilter(instance.get_shape_id(), filter, true);
		}
	}
}

void Box3DShapedObjectImpl3D::sync_aux_bodies() {
	if (!has_body_id()) {
		return;
	}
	const Transform3D owner_xform = b3_to_godot(b3Body_GetTransform(body_id));
	for (auto& instance : shapes) {
		if (!instance.has_aux_body() || !b3Body_IsValid(instance.get_aux_body_id())) {
			continue;
		}
		// The hidden body is static (Box3D allows height fields on static bodies only), so
		// it follows its owner by teleport and carries no velocity.
		const b3BodyId aux = instance.get_aux_body_id();
		const Transform3D target = owner_xform * instance.get_aux_local();
		if (b3_to_godot(b3Body_GetTransform(aux)).is_equal_approx(target)) {
			continue;
		}
		const b3Transform t = godot_to_b3_transform(target);
		b3Body_SetTransform(aux, t.p, t.q);
		// Moving a static body does not wake what rests on it; wake every touching body so
		// it reacts to the new pose instead of hanging in the air or sinking.
		const int capacity = b3Body_GetContactCapacity(aux);
		if (capacity > 0) {
			LocalVector<b3ContactData> contacts;
			contacts.resize(capacity);
			const int count = b3Body_GetContactData(aux, contacts.ptr(), capacity);
			for (int i = 0; i < count; i++) {
				const b3BodyId a = b3Shape_GetBody(contacts[i].shapeIdA);
				const b3BodyId b = b3Shape_GetBody(contacts[i].shapeIdB);
				b3Body_SetAwake(B3_ID_EQUALS(a, aux) ? b : a, true);
			}
		}
	}
}

void Box3DShapedObjectImpl3D::refresh_heightmap_instances() {
	bool changed = false;
	for (auto& instance : shapes) {
		Box3DShapeImpl3D* shape = instance.get_shape();
		if (shape == nullptr || shape->get_type() != PhysicsServer3D::SHAPE_HEIGHTMAP) {
			continue;
		}
		_destroy_shape_instance(instance);
		if (has_body_id() && !instance.is_disabled()) {
			_create_shape_instance(instance);
		}
		changed = true;
	}
	if (changed) {
		_shapes_changed();
	}
}

bool Box3DShapedObjectImpl3D::get_closest_point(const Vector3& p_point, Vector3& r_closest) const {
	if (!has_body_id()) {
		return false;
	}
	const b3Vec3 target = godot_to_b3(p_point);
	b3Vec3 best{};
	float best_distance = b3Body_GetClosestPoint(body_id, &best, target);
	for (const auto& instance : shapes) {
		if (!instance.has_aux_body() || !b3Body_IsValid(instance.get_aux_body_id())) {
			continue;
		}
		b3Vec3 candidate{};
		const float distance = b3Body_GetClosestPoint(instance.get_aux_body_id(), &candidate, target);
		if (distance < best_distance) {
			best_distance = distance;
			best = candidate;
		}
	}
	r_closest = b3_to_godot(best);
	return true;
}

void Box3DShapedObjectImpl3D::add_shape(Box3DShapeImpl3D* p_shape, const Transform3D& p_transform, bool p_disabled) {
	p_shape->add_owner(this);
	Box3DShapeInstance3D instance(p_shape, p_transform);
	instance.set_disabled(p_disabled);
	instance.set_index((uint32_t)shapes.size());
	shapes.push_back(instance);

	if (has_body_id()) {
		_create_shape_instance(shapes[shapes.size() - 1]);
		_shapes_changed();
	}
}

void Box3DShapedObjectImpl3D::remove_shape(const Box3DShapeImpl3D* p_shape) {
	for (int32_t i = (int32_t)shapes.size() - 1; i >= 0; i--) {
		if (shapes[i].get_shape() == p_shape) {
			remove_shape(i);
		}
	}
}

void Box3DShapedObjectImpl3D::remove_shape(int32_t p_index) {
	ERR_FAIL_INDEX(p_index, (int32_t)shapes.size());
	Box3DShapeInstance3D& instance = shapes[p_index];
	_destroy_shape_instance(instance);
	if (Box3DShapeImpl3D* shape = instance.get_shape()) {
		shape->remove_owner(this);
	}
	shapes.remove_at(p_index);
	for (uint32_t i = p_index; i < shapes.size(); i++) {
		shapes[i].set_index(i);
	}
	_shapes_changed();
}

void Box3DShapedObjectImpl3D::set_shape(int32_t p_index, Box3DShapeImpl3D* p_shape) {
	ERR_FAIL_INDEX(p_index, (int32_t)shapes.size());
	Box3DShapeInstance3D& instance = shapes[p_index];
	Box3DShapeImpl3D* old_shape = instance.get_shape();
	if (old_shape == p_shape) {
		return;
	}
	_destroy_shape_instance(instance);
	if (old_shape != nullptr) {
		old_shape->remove_owner(this);
	}
	p_shape->add_owner(this);
	instance.set_shape(p_shape);
	if (has_body_id()) {
		_create_shape_instance(instance);
	}
	_shapes_changed();
}

void Box3DShapedObjectImpl3D::clear_shapes() {
	for (int32_t i = (int32_t)shapes.size() - 1; i >= 0; i--) {
		Box3DShapeInstance3D& instance = shapes[i];
		_destroy_shape_instance(instance);
		if (Box3DShapeImpl3D* shape = instance.get_shape()) {
			shape->remove_owner(this);
		}
	}
	shapes.clear();
	_shapes_changed();
}

void Box3DShapedObjectImpl3D::shape_data_will_change(const Box3DShapeImpl3D* p_shape) {
	for (auto& instance : shapes) {
		if (instance.get_shape() == p_shape) {
			_destroy_shape_instance(instance);
		}
	}
}

void Box3DShapedObjectImpl3D::shape_data_changed(const Box3DShapeImpl3D* p_shape) {
	bool changed = false;
	for (auto& instance : shapes) {
		if (instance.get_shape() != p_shape) {
			continue;
		}
		if (has_body_id() && !instance.is_disabled()) {
			_create_shape_instance(instance);
		}
		changed = true;
	}
	if (changed) {
		_shapes_changed();
	}
}

Box3DShapeImpl3D* Box3DShapedObjectImpl3D::get_shape(int32_t p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int32_t)shapes.size(), nullptr);
	return shapes[p_index].get_shape();
}

Transform3D Box3DShapedObjectImpl3D::get_shape_transform(int32_t p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int32_t)shapes.size(), Transform3D());
	return shapes[p_index].get_transform();
}

b3ShapeId Box3DShapedObjectImpl3D::get_shape_id(int32_t p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int32_t)shapes.size(), b3_nullShapeId);
	return shapes[p_index].get_shape_id();
}

int32_t Box3DShapedObjectImpl3D::find_shape_index(b3ShapeId p_shape_id) const {
	// LocalVector can relocate its elements, so resolve the stable Box3D ID rather than
	// storing shape-instance pointers as user data.
	for (uint32_t i = 0; i < shapes.size(); i++) {
		if (shapes[i].has_shape_id() && B3_ID_EQUALS(shapes[i].get_shape_id(), p_shape_id)) {
			return (int32_t)i;
		}
	}
	return -1;
}

bool Box3DShapedObjectImpl3D::has_shape_id(int32_t p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int32_t)shapes.size(), false);
	return shapes[p_index].has_shape_id();
}

void Box3DShapedObjectImpl3D::set_shape_transform(int32_t p_index, const Transform3D& p_transform) {
	ERR_FAIL_INDEX(p_index, (int32_t)shapes.size());
	Box3DShapeInstance3D& instance = shapes[p_index];
	instance.set_transform(p_transform);
	// Rebuild whenever the slot should have a shape, not only when one exists: a height map
	// refused for a zero, mirrored or sheared scale has no shape id, and must come back once
	// its transform is fixed. Disabled slots and owners outside a space stay unbuilt.
	if (has_body_id() && !instance.is_disabled()) {
		_destroy_shape_instance(instance);
		_create_shape_instance(instance);
		_shapes_changed();
	}
}

bool Box3DShapedObjectImpl3D::is_shape_disabled(int32_t p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int32_t)shapes.size(), false);
	return shapes[p_index].is_disabled();
}

void Box3DShapedObjectImpl3D::set_shape_disabled(int32_t p_index, bool p_disabled) {
	ERR_FAIL_INDEX(p_index, (int32_t)shapes.size());
	Box3DShapeInstance3D& instance = shapes[p_index];
	if (instance.is_disabled() == p_disabled) {
		return;
	}
	instance.set_disabled(p_disabled);
	if (p_disabled) {
		_destroy_shape_instance(instance);
	} else if (has_body_id()) {
		_create_shape_instance(instance);
	}
	_shapes_changed();
}

void Box3DShapedObjectImpl3D::set_space(Box3DSpace3D* p_space) {
	if (space == p_space) {
		return;
	}

	if (space != nullptr) {
		cached_transform = get_transform();
		for (auto& instance : shapes) {
			_destroy_shape_instance(instance);
		}
		_destroy_body_id();
	}

	Box3DObjectImpl3D::set_space(p_space);

	if (space != nullptr) {
		body_id = _create_body_id(space->get_world_id());
		rebuild_shapes();
	}
}

void Box3DShapedObjectImpl3D::rebuild_shapes() {
	if (!has_body_id()) {
		return;
	}
	for (auto& instance : shapes) {
		if (!instance.is_disabled()) {
			_create_shape_instance(instance);
		}
	}
	_shapes_changed();
}

void Box3DShapedObjectImpl3D::_destroy_body_id() {
	if (has_body_id()) {
		for (auto& instance : shapes) {
			// Hidden height-map bodies are separate Box3D bodies: destroy them explicitly.
			if (instance.has_aux_body()) {
				_destroy_shape_instance(instance);
			}
			instance.set_shape_id(b3_nullShapeId);
		}
		b3DestroyBody(body_id);
		body_id = b3_nullBodyId;
	}
}

void Box3DShapedObjectImpl3D::_create_shape_instance(Box3DShapeInstance3D& p_instance) {
	if (p_instance.has_shape_id() || !has_body_id()) {
		return;
	}
	Box3DShapeImpl3D* shape = p_instance.get_shape();
	if (shape != nullptr && shape->get_type() == PhysicsServer3D::SHAPE_HEIGHTMAP) {
		if (!p_instance.is_disabled()) {
			_create_heightmap_instance(p_instance);
		}
		return;
	}
	const b3ShapeId shape_id =
		create_box3d_shape(body_id, p_instance, collision_layer, collision_mask, _is_sensor_body(), this,
						   _get_shape_friction(), _get_shape_restitution());
	p_instance.set_shape_id(shape_id);
}

void Box3DShapedObjectImpl3D::_destroy_shape_instance(Box3DShapeInstance3D& p_instance) {
	if (p_instance.has_aux_body()) {
		// Destroying the hidden body destroys its one shape (and any joint on it).
		if (b3Body_IsValid(p_instance.get_aux_body_id())) {
			b3DestroyBody(p_instance.get_aux_body_id());
		}
		p_instance.set_aux_body_id(b3_nullBodyId);
		p_instance.set_shape_id(b3_nullShapeId);
	}
	if (p_instance.get_owned_height_field() != nullptr) {
		b3DestroyHeightField(p_instance.get_owned_height_field());
		p_instance.set_owned_height_field(nullptr);
	}
	if (p_instance.has_shape_id()) {
		b3DestroyShape(p_instance.get_shape_id(), true);
		p_instance.set_shape_id(b3_nullShapeId);
	}
	// Box3D keeps a pointer to mesh data, so free the baked copy only after the shape.
	if (p_instance.get_owned_mesh() != nullptr) {
		b3DestroyMesh(p_instance.get_owned_mesh());
		p_instance.set_owned_mesh(nullptr);
	}
}

void Box3DShapedObjectImpl3D::_create_heightmap_instance(Box3DShapeInstance3D& p_instance) {
	auto* height_shape = static_cast<Box3DHeightMapShapeImpl3D*>(p_instance.get_shape());
	if (height_shape->get_height_field() == nullptr) {
		return; // No valid map data yet.
	}

	// Static and kinematic owners only (areas are kinematic): a hidden body cannot carry a
	// dynamic body's mass or follow its simulated motion inside one step.
	if (b3Body_GetType(body_id) == b3_dynamicBody) {
		ERR_PRINT("Box3D: HeightMapShape3D is only supported on static and kinematic bodies (StaticBody3D, "
				  "AnimatableBody3D, CharacterBody3D, kinematic RigidBody3D) and areas. This one is on a dynamic "
				  "RigidBody3D, so it has no collision.");
		return;
	}

	// Split the attachment's basis into rotation and per-axis scale. Box3D's height field
	// takes a positive scale per axis (b3HeightFieldDef.scale); a shear or a mirror cannot
	// be expressed, so it is refused instead of being silently dropped.
	const Transform3D& local = p_instance.get_transform();
	Vector3 scale(local.basis.get_column(0).length(), local.basis.get_column(1).length(),
				  local.basis.get_column(2).length());
	if (scale.x < CMP_EPSILON || scale.y < CMP_EPSILON || scale.z < CMP_EPSILON) {
		ERR_PRINT("Box3D: a HeightMapShape3D with zero scale on an axis cannot be created; it has no collision.");
		return;
	}
	Basis rotation(local.basis.get_column(0) / scale.x, local.basis.get_column(1) / scale.y,
				   local.basis.get_column(2) / scale.z);
	const real_t sheared = MAX(Math::abs(rotation.get_column(0).dot(rotation.get_column(1))),
							   MAX(Math::abs(rotation.get_column(0).dot(rotation.get_column(2))),
								   Math::abs(rotation.get_column(1).dot(rotation.get_column(2)))));
	if (sheared > 1e-4f || rotation.determinant() < 0.0f) {
		ERR_PRINT("Box3D: a HeightMapShape3D with a negative (mirrored) or sheared scale cannot be expressed by "
				  "Box3D's height field; it has no collision. Use a positive scale per axis.");
		return;
	}

	const bool unit_scale = scale.is_equal_approx(Vector3(1, 1, 1));
	const b3HeightFieldData* field = height_shape->get_height_field();
	if (!unit_scale) {
		b3HeightFieldData* scaled = height_shape->create_scaled_height_field(scale);
		ERR_FAIL_NULL(scaled);
		p_instance.set_owned_height_field(scaled);
		field = scaled;
	} else {
		scale = Vector3(1, 1, 1);
	}

	// Godot centres the grid on the shape origin; Box3D starts it at the body origin.
	const Vector3 half = height_shape->get_centring_offset();
	const Transform3D aux_local =
		Transform3D(rotation, local.origin) * Transform3D(Basis(), Vector3(-half.x * scale.x, 0, -half.z * scale.z));
	p_instance.set_aux_local(aux_local);

	const b3Transform pose = godot_to_b3_transform(b3_to_godot(b3Body_GetTransform(body_id)) * aux_local);
	// Always static: Box3D refuses height shapes on any other body type (src/shape.c).
	b3BodyDef body_def = b3DefaultBodyDef();
	body_def.type = b3_staticBody;
	body_def.position = pose.p;
	body_def.rotation = pose.q;
	// Every query, contact and event resolves its object through the body's user data,
	// so the hidden body reports the owner (its RID, instance id and shape index).
	body_def.userData = box3d_server_user_data(static_cast<Box3DShapedObjectImpl3D*>(this));
	body_def.isAwake = true;
	const b3BodyId aux = b3CreateBody(space->get_world_id(), &body_def);
	ERR_FAIL_COND(!b3Body_IsValid(aux));

	b3ShapeDef def =
		make_shape_def(PhysicsServer3D::SHAPE_HEIGHTMAP, collision_layer, collision_mask, _is_sensor_body(),
					   static_cast<Box3DShapedObjectImpl3D*>(this), _get_shape_friction(), _get_shape_restitution());
	def.invokeContactCreation = true;
	// Collision exceptions are filter joints on the owner's body, which do not reach this
	// hidden body; the space's custom filter applies them (Box3DSpace3D).
	def.enableCustomFiltering = true;
	const b3ShapeId shape_id = b3CreateHeightFieldShape(aux, &def, field);
	p_instance.set_aux_body_id(aux);
	p_instance.set_shape_id(shape_id);
	sync_aux_bodies();
}
