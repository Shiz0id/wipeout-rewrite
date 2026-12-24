// Checks ag_jolt_raycast against the raycast contract in ../../INTEGRATION.md
// on a small Jolt world: a static floor, a static wall, a one-triangle mesh, a
// sensor and a dynamic box.
//
// Build from lib/antigrav/jolt, with Jolt built as a static library and the
// same JPH_* defines Jolt was built with:
//   c++ -std=c++17 -O2 -I<jolt> test/jolt_raycast_test.cpp antigrav_jolt.cpp
//       <jolt-build>/libJolt.a -lpthread -o jolt_raycast_test

#include "../antigrav_jolt.h"

#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>

#include <cmath>
#include <cstdio>

using namespace JPH;

namespace Layers {
	static constexpr ObjectLayer STATIC = 0;
	static constexpr ObjectLayer MOVING = 1;
}

namespace BPLayers {
	static constexpr BroadPhaseLayer STATIC(0);
	static constexpr BroadPhaseLayer MOVING(1);
	static constexpr uint NUM = 2;
}

class BPLayerInterface final : public BroadPhaseLayerInterface {
public:
	uint GetNumBroadPhaseLayers() const override { return BPLayers::NUM; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer layer) const override {
		return layer == Layers::STATIC ? BPLayers::STATIC : BPLayers::MOVING;
	}
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *GetBroadPhaseLayerName(BroadPhaseLayer layer) const override {
		return layer == BPLayers::STATIC ? "STATIC" : "MOVING";
	}
#endif
};

class ObjectVsBPFilter final : public ObjectVsBroadPhaseLayerFilter {
public:
	bool ShouldCollide(ObjectLayer, BroadPhaseLayer) const override { return true; }
};

class ObjectPairFilter final : public ObjectLayerPairFilter {
public:
	bool ShouldCollide(ObjectLayer, ObjectLayer) const override { return true; }
};

// The host side of the setup: only query the static layer
class StaticLayerOnly final : public ObjectLayerFilter {
public:
	bool ShouldCollide(ObjectLayer layer) const override { return layer == Layers::STATIC; }
};

static int failures = 0;

static void check(bool ok, const char *what) {
	std::printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
	if (!ok) {
		failures++;
	}
}

static bool near(float a, float b, float eps = 1e-3f) {
	return std::fabs(a - b) <= eps;
}

static const uint32_t BOOST_MATERIAL = 7;

static uint32_t surface_from_user_data(void *, const Body &body, const SubShapeID &, const PhysicsMaterial *, uint32_t *material_id) {
	*material_id = uint32_t(body.GetUserData());
	return *material_id == BOOST_MATERIAL ? AG_SURFACE_BOOST : 0;
}

int main() {
	RegisterDefaultAllocator();
	Factory::sInstance = new Factory();
	RegisterTypes();

	{
		TempAllocatorImpl temp(1024 * 1024);
		BPLayerInterface bp_layers;
		ObjectVsBPFilter obj_vs_bp;
		ObjectPairFilter obj_pair;

		PhysicsSystem system;
		system.Init(64, 0, 64, 64, bp_layers, obj_vs_bp, obj_pair);
		BodyInterface &bodies = system.GetBodyInterface();

		auto add_box = [&](Vec3 half, RVec3 pos, EMotionType motion, ObjectLayer layer, uint64 user_data, bool sensor) {
			BodyCreationSettings s(new BoxShape(half), pos, Quat::sIdentity(), motion, layer);
			s.mIsSensor = sensor;
			s.mUserData = user_data;
			return bodies.CreateAndAddBody(s, EActivation::DontActivate);
		};

		// Floor: top face at y = 0, x/z in [-50, 50]. Boost material on its user data.
		add_box(Vec3(50, 1, 50), RVec3(0, -1, 0), EMotionType::Static, Layers::STATIC, BOOST_MATERIAL, false);
		// Wall: face toward -x at x = 10
		add_box(Vec3(1, 5, 50), RVec3(11, 5, 0), EMotionType::Static, Layers::STATIC, 2, false);
		// Sensor above the floor at x = -10: must be ignored even on the static layer
		add_box(Vec3(2, 2, 2), RVec3(-10, 3, 0), EMotionType::Static, Layers::STATIC, 3, true);
		// Dynamic box at x = -20, put on the static layer on purpose: still ignored
		add_box(Vec3(1, 1, 1), RVec3(-20, 2, 0), EMotionType::Dynamic, Layers::STATIC, 4, false);
		// Moving-layer box at x = -30: filtered out by the layer filter
		add_box(Vec3(1, 1, 1), RVec3(-30, 2, 0), EMotionType::Kinematic, Layers::MOVING, 5, false);

		// One upward facing triangle at y = 20 over x/z in [20, 30]
		{
			TriangleList tris;
			tris.push_back(Triangle(Float3(20, 20, 20), Float3(20, 20, 30), Float3(30, 20, 20)));
			MeshShapeSettings mesh(tris);
			BodyCreationSettings s(mesh.Create().Get(), RVec3::sZero(), Quat::sIdentity(), EMotionType::Static, Layers::STATIC);
			s.mUserData = 6;
			bodies.CreateAndAddBody(s, EActivation::DontActivate);
		}

		system.OptimizeBroadPhase();

		StaticLayerOnly static_only;
		ag_jolt_raycaster_t rc;
		rc.system = &system;
		rc.object_layer_filter = &static_only;
		rc.surface = surface_from_user_data;

		ag_hit_t hit;
		const ag_vec3_t down = {0, -1, 0};
		const ag_vec3_t up = {0, 1, 0};

		std::printf("== Floor\n");
		check(ag_jolt_raycast(&rc, ag_vec3_t{0, 3, 0}, down, 10, &hit), "hover ray hits the floor");
		check(near(hit.distance, 3) && near(hit.position.y, 0), "distance 3, hit at y 0");
		check(near(hit.normal.y, 1), "normal faces up, toward the ray origin");
		check(hit.surface_flags == AG_SURFACE_BOOST && hit.material == BOOST_MATERIAL, "surface callback sets flags and material");
		check(!ag_jolt_raycast(&rc, ag_vec3_t{0, 3, 0}, down, 2.5f, &hit), "nothing within a shorter max_distance");

		std::printf("== Wall\n");
		check(ag_jolt_raycast(&rc, ag_vec3_t{0, 2, 0}, ag_vec3_t{1, 0, 0}, 15, &hit), "side ray hits the wall");
		check(near(hit.distance, 10) && near(hit.normal.x, -1), "distance 10, normal faces back at the ray");

		std::printf("== Contract filters\n");
		check(ag_jolt_raycast(&rc, ag_vec3_t{-10, 8, 0}, down, 20, &hit) && near(hit.position.y, 0), "sensor is skipped, floor hit below it");
		check(ag_jolt_raycast(&rc, ag_vec3_t{-20, 8, 0}, down, 20, &hit) && near(hit.position.y, 0), "dynamic body is skipped by default");
		rc.include_dynamic = true;
		check(ag_jolt_raycast(&rc, ag_vec3_t{-20, 8, 0}, down, 20, &hit) && near(hit.position.y, 3), "include_dynamic hits it");
		rc.include_dynamic = false;
		check(ag_jolt_raycast(&rc, ag_vec3_t{-30, 8, 0}, down, 20, &hit) && near(hit.position.y, 0), "moving layer is filtered out");

		std::printf("== Mesh triangle, both sides\n");
		check(ag_jolt_raycast(&rc, ag_vec3_t{22, 25, 22}, down, 10, &hit) && near(hit.distance, 5) && near(hit.normal.y, 1), "from above: normal up");
		check(ag_jolt_raycast(&rc, ag_vec3_t{22, 15, 22}, up, 10, &hit) && near(hit.distance, 5) && near(hit.normal.y, -1), "from below: back face hit, normal flipped down");

		std::printf("== Ray starting inside a convex piece\n");
		check(ag_jolt_raycast(&rc, ag_vec3_t{10.5f, 2, 0}, ag_vec3_t{-1, 0, 0}, 5, &hit), "hits the face it leaves through");
		check(near(hit.distance, 0.5f) && near(hit.normal.x, 1), "distance 0.5, normal faces the origin");

		std::printf("== Units\n");
		rc.units_per_meter = 100.0f; // host in centimeters
		check(ag_jolt_raycast(&rc, ag_vec3_t{0, 300, 0}, down, 1000, &hit), "centimeter ray hits the floor");
		check(near(hit.distance, 300, 0.1f) && near(hit.position.y, 0, 0.1f), "distance and position come back in host units");
		rc.units_per_meter = 1.0f;

		std::printf("== Without locks\n");
		rc.use_locks = false;
		check(ag_jolt_raycast(&rc, ag_vec3_t{0, 3, 0}, down, 10, &hit) && near(hit.distance, 3), "no-lock path gives the same hit");
	}

	UnregisterTypes();
	delete Factory::sInstance;
	Factory::sInstance = nullptr;

	std::printf("\n%s (%d failed checks)\n", failures ? "FAILED" : "PASSED", failures);
	return failures ? 1 : 0;
}
