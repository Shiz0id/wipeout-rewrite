/*
	antigrav_jolt: a raycast adapter that lets antigrav (and podracer) query a
	Jolt Physics world for their static geometry.

	antigrav and podracer need exactly one thing from the host's collision
	world: a ray cast against static geometry (see ag_raycast_func_t in
	../antigrav.h and step 3 of ../INTEGRATION.md). This adapter implements
	that callback on top of JPH::NarrowPhaseQuery::CastRay, so a host that
	already runs Jolt doesn't need a second collision mesh (antigrav_mesh).

	C++17, Jolt v5.x. Compile antigrav_jolt.cpp with the same Jolt defines as
	the rest of the host (JPH_DOUBLE_PRECISION, JPH_OBJECT_LAYER_BITS, ...).

	Usage:

		ag_jolt_raycaster_t rc;
		rc.system = &physics_system;
		rc.object_layer_filter = &static_layers_only;  // your static layer
		rc.surface = my_surface_func;                  // optional
		rc.units_per_meter = 1.0f;                     // host units vs Jolt meters

		ag_world_desc_t desc = ...;
		desc.raycast = ag_jolt_raycast;
		desc.user = &rc;                               // must outlive the world

	Filtering: the contract says the ray must only hit static world geometry,
	never the craft, characters, projectiles, pickups or triggers. Point the
	layer filters at your static layer(s). On top of whatever filters you
	pass, the adapter always skips sensor bodies, and skips dynamic bodies
	unless include_dynamic is set. Kinematic bodies (moving track pieces) are
	hit, since they're part of the course.
*/

#ifndef ANTIGRAV_JOLT_H
#define ANTIGRAV_JOLT_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Body/BodyFilter.h>

#include "../antigrav.h"

// Turns a Jolt hit into antigrav surface flags (AG_SURFACE_*, and PR_SURFACE_*
// for podracer) plus the material id that antigrav passes through in its
// events. body is locked for reading while this runs; don't call back into
// the physics system's locking interface from here. material is the shape's
// material at the hit (can be PhysicsMaterial::sDefault).
typedef uint32_t (*ag_jolt_surface_func_t)(
	void *user,
	const JPH::Body &body,
	const JPH::SubShapeID &sub_shape,
	const JPH::PhysicsMaterial *material,
	uint32_t *material_id_out
);

struct ag_jolt_raycaster_t {
	// Required. The adapter only reads from it.
	const JPH::PhysicsSystem *system = nullptr;

	// Optional filters. nullptr means "everything", so set at least
	// object_layer_filter (or broad_phase_layer_filter) to your static layer.
	const JPH::BroadPhaseLayerFilter *broad_phase_layer_filter = nullptr;
	const JPH::ObjectLayerFilter *object_layer_filter = nullptr;
	const JPH::BodyFilter *body_filter = nullptr;

	// Optional. Without it every hit has surface_flags 0 (walls are still
	// detected from the normal) and material = the body's user data, cut to 32
	// bits.
	ag_jolt_surface_func_t surface = nullptr;
	void *surface_user = nullptr;

	// Host world units per Jolt meter. antigrav works in host units, Jolt in
	// meters; positions and distances are converted both ways.
	float units_per_meter = 1.0f;

	// Use the locking body and query interfaces. Leave this on unless you only
	// step antigrav while nothing else touches the physics system and want to
	// skip the locks (about 1,600 rays per craft per second).
	bool use_locks = true;

	// Also hit dynamic bodies. Off by default: dynamic bodies are usually
	// debris, props or vehicles, which the contract says the ray must not hit.
	bool include_dynamic = false;
};

// Matches ag_raycast_func_t. user must point to an ag_jolt_raycaster_t.
bool ag_jolt_raycast(void *user, ag_vec3_t origin, ag_vec3_t dir, float max_distance, ag_hit_t *hit);

#endif // ANTIGRAV_JOLT_H
