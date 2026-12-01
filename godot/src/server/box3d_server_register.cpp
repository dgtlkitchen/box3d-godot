#include "box3d_server_register.hpp"

#include "misc/box3d_globals.hpp"
#include "objects/box3d_physics_direct_body_state_3d.hpp"
#include "servers/box3d_physics_server_3d.hpp"
#include "spaces/box3d_physics_direct_space_state_3d.hpp"

#include <godot_cpp/classes/physics_server3d_manager.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/defs.hpp>

using namespace godot;

namespace {

Box3DPhysicsServer3D* _create_box3d_physics_server() {
	return memnew(Box3DPhysicsServer3D);
}

} // namespace

void initialize_box3d_physics_server(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SERVERS) {
		return;
	}
	box3d_initialize();

	GDREGISTER_VIRTUAL_CLASS(Box3DPhysicsDirectBodyState3D);
	GDREGISTER_VIRTUAL_CLASS(Box3DPhysicsDirectSpaceState3D);
	GDREGISTER_VIRTUAL_CLASS(Box3DPhysicsServer3D);

	// Selected with physics/3d/physics_engine = "Box3D Physics" (upstream's name).
	PhysicsServer3DManager::get_singleton()->register_server("Box3D Physics",
															 callable_mp_static(&_create_box3d_physics_server));
}

void uninitialize_box3d_physics_server(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SERVERS) {
		return;
	}
	box3d_deinitialize();
}
