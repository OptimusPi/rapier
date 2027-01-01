//! `KHR_physics_rigid_bodies`: combine-mode priority, and motors without gains.

use rapier3d::prelude::CoefficientCombineRule::*;
use rapier3d::prelude::*;

#[test]
fn combine_priority_is_average_min_max_multiply() {
    let order = [Average, Min, Max, Multiply, Unset];
    let expected = |rule| match rule {
        Average | Unset => 0.5,
        Min => 0.2,
        Max => 0.8,
        _ => 0.16,
    };
    for (i, &strong) in order.iter().enumerate() {
        for &weak in &order[i..] {
            for (a, b) in [(strong, weak), (weak, strong)] {
                let got = CoefficientCombineRule::combine(0.2, 0.8, a, b);
                assert!(
                    (got - expected(strong)).abs() < 1.0e-6,
                    "{a:?} with {b:?}: {got}"
                );
            }
        }
    }
    assert_eq!(ColliderBuilder::ball(1.0).friction_combine_rule, Unset);
    assert_eq!(ColliderBuilder::ball(1.0).restitution_combine_rule, Unset);
}

/// Drops a box hung on a joint with the given motor, and returns its height after one second.
fn fall(axis: JointAxis, stiffness: Real, damping: Real, coupled: JointAxesMask) -> Real {
    let mut world = PhysicsWorld::new();
    let anchor = world.insert_body(RigidBodyBuilder::fixed());
    let body = world.insert_body(RigidBodyBuilder::dynamic());
    world.insert_collider(ColliderBuilder::cuboid(0.1, 0.1, 0.1), Some(body));
    let mut joint = GenericJoint::default();
    joint.coupled_axes = coupled;
    joint.set_motor(axis, 0.0, 0.0, stiffness, damping);
    world.insert_impulse_joint(anchor, body, joint);
    for _ in 0..60 {
        world.step();
    }
    world.bodies[body].translation().y
}

#[test]
fn a_motor_without_gains_applies_no_force() {
    let y = fall(JointAxis::LinY, 0.0, 0.0, JointAxesMask::empty());
    assert!(y < -4.0, "should fall about 4.9 m, is at {y}");
    let y = fall(JointAxis::LinY, 0.0, 0.0, JointAxesMask::LIN_AXES);
    assert!(y < -4.0, "coupled: should fall about 4.9 m, is at {y}");
}

#[test]
fn a_motor_with_either_gain_still_holds() {
    let held = fall(JointAxis::LinY, 1.0e4, 0.0, JointAxesMask::empty());
    assert!(held > -0.1, "stiffness only: {held}");
    let slowed = fall(JointAxis::LinY, 0.0, 1.0e4, JointAxesMask::empty());
    assert!(slowed > -0.1, "damping only: {slowed}");
}
