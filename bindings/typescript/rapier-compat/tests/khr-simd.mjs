import assert from "node:assert/strict";
import test from "node:test";
import R from "../builds/3d-simd/pkg/dist/rapier.mjs";

await R.init();
const zero = {x: 0, y: 0, z: 0};

test("rounded and scaled colliders retain their parameters across snapshots", () => {
    const world = new R.World(zero);
    const descriptors = [
        R.ColliderDesc.roundTaperedCylinder(1, 0.5, 0.25, 0.125),
        R.ColliderDesc.scaledTaperedCylinder(1, 0.5, 0.25, 1, 2, 3),
        R.ColliderDesc.scaledTaperedCapsule(1, 0.5, 0.25, 1, 2, 3),
        R.ColliderDesc.ellipsoid(0.5, 1, 1.5),
    ];
    const handles = descriptors.map(d => world.createCollider(d.setStaticFriction(0.75)).handle);
    world.step();
    assert.ok(world.debugRender().vertices.length > 0);
    const restored = R.World.restoreSnapshot(world.takeSnapshot());
    try {
        handles.forEach((handle, i) => {
            const collider = restored.getCollider(handle);
            assert.deepEqual(collider.shape, descriptors[i].shape);
            assert.equal(collider.staticFriction(), 0.75);
            assert.equal(collider.frictionCombineRule(), R.CoefficientCombineRule.Unset);
            collider.setStaticFriction();
            assert.equal(collider.staticFriction(), undefined);
        });
        restored.integrationParameters.lengthUnit = 2;
        assert.ok(Math.abs(restored.integrationParameters.staticFrictionSpeed - 0.02) < 1e-7);
    } finally {
        restored.free();
        world.free();
    }
});

test("a planar limit leaves the third axis free on one joint", () => {
    const world = new R.World(zero);
    try {
        const a = world.createRigidBody(R.RigidBodyDesc.fixed());
        const b = world.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(2, 3, 0));
        world.createCollider(R.ColliderDesc.ball(0.1), b);
        const j = world.createImpulseJoint(R.JointData.generic(zero, zero, {x: 1, y: 0, z: 0}, 0), a, b, true);
        j.setCoupledAxes(5, true);
        j.setAxisLimits(R.JointAxis.LinX, 0.5, 1);
        j.setLimitSpring(R.JointAxis.LinX, 100, 10);
        for (let i = 0; i < 120; ++i) world.step();
        assert.equal(world.impulseJoints.len(), 1);
        assert.ok(Math.abs(b.translation().y - 3) < 1e-5);
        assert.ok(Math.abs(b.translation().x) <= 1.01);
    } finally {
        world.free();
    }
});
