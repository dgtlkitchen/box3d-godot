// SPDX-FileCopyrightText: 2026 box3d-godot contributors
// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>

// Box3D user data in a world shared by the PhysicsServer3D (src/server/) and the
// Box3D* nodes (WP-1025).
//
// A Box3DWorld joins the server's space for its viewport, so one b3World holds
// bodies and shapes of both kinds. Box3D keeps one `void *userData` per body,
// shape and joint, and both sides read it back from event arrays, contacts and
// query results. The two kinds are told apart by bit 0 of the pointer:
//
// - the server stores its objects TAGGED (bit 0 set; every server object is at
//   least 8-byte aligned, so the bit is free);
// - the nodes store theirs UNTAGGED, exactly as before.
//
// Every read on either side goes through one of the two functions below, which
// return null for the other side's objects. The check is one AND per read, has
// no table and no lock, and is safe on Box3D worker threads.

inline void *box3d_server_user_data(const void *p_object) {
	return reinterpret_cast<void *>(reinterpret_cast<uintptr_t>(p_object) | uintptr_t(1));
}

// The server object behind a user-data pointer, or null for a node object (or null).
template <typename T>
inline T *box3d_server_object(void *p_user_data) {
	const uintptr_t bits = reinterpret_cast<uintptr_t>(p_user_data);
	if ((bits & uintptr_t(1)) == 0) {
		return nullptr;
	}
	return static_cast<T *>(reinterpret_cast<void *>(bits & ~uintptr_t(1)));
}

// The node object behind a user-data pointer, or null for a server object (or null).
template <typename T>
inline T *box3d_node_object(void *p_user_data) {
	if ((reinterpret_cast<uintptr_t>(p_user_data) & uintptr_t(1)) != 0) {
		return nullptr;
	}
	return static_cast<T *>(p_user_data);
}
