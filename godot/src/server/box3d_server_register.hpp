#pragma once

// Registration of the Box3D PhysicsServer3D (ported from godot-box3d's
// src/register_types.cpp, WP-1024). The fork's register_types.cpp calls these
// from initialize_box3d_module()/uninitialize_box3d_module(); they act only at
// MODULE_INITIALIZATION_LEVEL_SERVERS and ignore every other level.

#include <godot_cpp/core/class_db.hpp>

void initialize_box3d_physics_server(godot::ModuleInitializationLevel p_level);
void uninitialize_box3d_physics_server(godot::ModuleInitializationLevel p_level);
