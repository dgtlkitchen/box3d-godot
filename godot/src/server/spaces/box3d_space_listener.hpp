#pragma once

// A Box3DWorld node that joined this space's b3World (WP-1025). The space calls it around
// every step, in the order the worlds joined, so the nodes push their kinematic targets in
// before the step and read their bodies and events out after it.
class Box3DSpaceListener {
  public:
	virtual ~Box3DSpaceListener() = default;

	// Before b3World_Step, after the server's own bodies are prepared.
	virtual void space_pre_step(float p_step) = 0;

	// After b3World_Step and after the server has read its own events.
	virtual void space_post_step(float p_step) = 0;

	// The space (and its b3World) is about to be destroyed.
	virtual void space_destroyed() = 0;
};
