#include "antigrav_jolt.h"

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>

namespace {

// Wraps the host's body filter and adds the contract's rules: no sensors
// (triggers, pickups) and, unless asked, no dynamic bodies.
class StaticWorldBodyFilter final : public JPH::BodyFilter {
public:
	StaticWorldBodyFilter(const JPH::BodyFilter *inner, bool include_dynamic)
		: inner(inner), include_dynamic(include_dynamic) {}

	bool ShouldCollide(const JPH::BodyID &id) const override {
		return inner == nullptr || inner->ShouldCollide(id);
	}

	bool ShouldCollideLocked(const JPH::Body &body) const override {
		if (body.IsSensor()) {
			return false;
		}
		if (!include_dynamic && body.GetMotionType() == JPH::EMotionType::Dynamic) {
			return false;
		}
		return inner == nullptr || inner->ShouldCollideLocked(body);
	}

private:
	const JPH::BodyFilter *inner;
	bool include_dynamic;
};

const JPH::BroadPhaseLayerFilter default_broad_phase_layer_filter;
const JPH::ObjectLayerFilter default_object_layer_filter;

} // namespace

bool ag_jolt_raycast(void *user, ag_vec3_t origin, ag_vec3_t dir, float max_distance, ag_hit_t *hit) {
	const ag_jolt_raycaster_t *rc = static_cast<const ag_jolt_raycaster_t *>(user);
	if (rc == nullptr || rc->system == nullptr || hit == nullptr || !(max_distance > 0.0f)) {
		return false;
	}

	const float to_jolt = rc->units_per_meter > 0.0f ? 1.0f / rc->units_per_meter : 1.0f;
	const JPH::Vec3 direction(dir.x, dir.y, dir.z);
	if (direction.IsNearZero()) {
		return false;
	}

	// RRayCast's direction holds the full length of the ray
	const JPH::RRayCast ray(
		JPH::RVec3(JPH::Real(origin.x) * to_jolt, JPH::Real(origin.y) * to_jolt, JPH::Real(origin.z) * to_jolt),
		direction.Normalized() * (max_distance * to_jolt)
	);

	// antigrav treats track triangles as double sided, and a ray that starts
	// inside a convex wall piece must report the face it leaves through, not a
	// zero distance hit with no usable normal.
	JPH::RayCastSettings settings;
	settings.SetBackFaceMode(JPH::EBackFaceMode::CollideWithBackFaces);
	settings.mTreatConvexAsSolid = false;

	const StaticWorldBodyFilter body_filter(rc->body_filter, rc->include_dynamic);
	const JPH::NarrowPhaseQuery &query = rc->use_locks
		? rc->system->GetNarrowPhaseQuery()
		: rc->system->GetNarrowPhaseQueryNoLock();

	JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
	query.CastRay(
		ray, settings, collector,
		rc->broad_phase_layer_filter ? *rc->broad_phase_layer_filter : default_broad_phase_layer_filter,
		rc->object_layer_filter ? *rc->object_layer_filter : default_object_layer_filter,
		body_filter
	);
	if (!collector.HadHit()) {
		return false;
	}

	const JPH::RayCastResult &result = collector.mHit;
	const JPH::RVec3 point = ray.GetPointOnRay(result.mFraction);

	const JPH::BodyLockInterface &locks = rc->use_locks
		? static_cast<const JPH::BodyLockInterface &>(rc->system->GetBodyLockInterface())
		: static_cast<const JPH::BodyLockInterface &>(rc->system->GetBodyLockInterfaceNoLock());
	JPH::BodyLockRead lock(locks, result.mBodyID);
	if (!lock.Succeeded()) {
		return false; // Body was removed between the query and now
	}
	const JPH::Body &body = lock.GetBody();

	// The contract wants a unit normal that faces the ray origin
	JPH::Vec3 normal = body.GetWorldSpaceSurfaceNormal(result.mSubShapeID2, point);
	if (normal.IsNearZero()) {
		normal = -direction.Normalized();
	}
	else {
		normal = normal.Normalized();
		if (normal.Dot(direction) > 0.0f) {
			normal = -normal;
		}
	}

	uint32_t surface_flags = 0;
	uint32_t material_id = uint32_t(body.GetUserData());
	if (rc->surface != nullptr) {
		const JPH::PhysicsMaterial *material = body.GetShape()->GetMaterial(result.mSubShapeID2);
		surface_flags = rc->surface(rc->surface_user, body, result.mSubShapeID2, material, &material_id);
	}

	const float to_host = rc->units_per_meter > 0.0f ? rc->units_per_meter : 1.0f;
	hit->position = ag_vec3_t{
		float(point.GetX()) * to_host,
		float(point.GetY()) * to_host,
		float(point.GetZ()) * to_host,
	};
	hit->normal = ag_vec3_t{normal.GetX(), normal.GetY(), normal.GetZ()};
	hit->distance = result.mFraction * max_distance;
	hit->surface_flags = surface_flags;
	hit->material = material_id;
	return true;
}
