#pragma once

// Extension-wide lifecycle hooks.

void box3d_initialize();

void box3d_deinitialize();

// The fixed step of every space, in seconds: 1/120 (physics spec §4, TR-10). The server
// steps each active space by exactly this on every Godot physics tick and ignores the
// delta Godot passes, so slow motion (fewer ticks per second) never changes the step.
constexpr float BOX3D_FIXED_STEP = 1.0f / 120.0f;

// physics/box3d/worker_count, read when a space is created. 0 (the default) means physics
// spec §4: max(1, logical cores - 2). Clamped to [1, B3_MAX_WORKERS].
int box3d_worker_count();

// physics/box3d/substep_count, read once (default 2, physics spec §4).
int box3d_substep_count();

// True when physics/3d/run_on_separate_thread is on. The server then refuses to step
// (one error at start-up): the step must run on the main thread, in the tick order of
// the SceneTree (WP-1025).
bool box3d_separate_thread_requested();
