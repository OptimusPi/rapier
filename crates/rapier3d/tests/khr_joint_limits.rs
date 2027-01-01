use rapier3d::prelude::*;

fn simulate(joint: GenericJoint, builder: RigidBodyBuilder, gravity: Vector) -> (Vector, Vector) {
    let mut world = PhysicsWorld::new();
    world.gravity = gravity;
    let anchor = world.insert_body(RigidBodyBuilder::fixed());
    let body = world.insert_body(builder);
    world.insert_collider(ColliderBuilder::ball(0.1).mass(1.0), Some(body));
    world.insert_impulse_joint(anchor, body, joint);
    for _ in 0..180 {
        world.step();
    }
    assert_eq!(world.impulse_joints.len(), 1);
    let b = &world.bodies[body];
    (b.translation(), b.rotation() * Vector::X)
}

#[test]
fn distance_and_cone_share_a_joint() {
    for radius in [0., 0.1, 2.] {
        let mut j = GenericJoint::default();
        j.coupled_axes = JointAxesMask::LIN_AXES | JointAxesMask::ANG_Y | JointAxesMask::ANG_Z;
        j.set_limits(JointAxis::LinX, [0.5, 1.5]);
        j.set_limits(JointAxis::AngY, [0., 0.4]);
        let (p, axis) = simulate(
            j,
            RigidBodyBuilder::dynamic()
                .translation(Vector::Y * radius)
                .rotation(Vector::Z * 0.8),
            Vector::ZERO,
        );
        assert!(
            (0.499..=1.501).contains(&p.length()),
            "radius {radius}: {p:?}"
        );
        assert!(axis.x >= 0.401f32.cos(), "swing {axis:?}");
    }
}

#[test]
fn planar_distance_excludes_the_third_axis() {
    let mut j = GenericJoint::default();
    j.coupled_axes = JointAxesMask::LIN_X | JointAxesMask::LIN_Z;
    j.set_limits(JointAxis::LinX, [0.5, 1.5]);
    let (p, _) = simulate(
        j,
        RigidBodyBuilder::dynamic().translation(Vector::new(0., 3., 0.1)),
        Vector::ZERO,
    );
    assert!((0.499..=1.501).contains(&p.z), "{p:?}");
    assert!((p.y - 3.).abs() < 1e-4);
}

#[test]
fn spring_limit_and_planar_distance_share_a_joint() {
    let mut j = GenericJoint::default();
    j.coupled_axes = JointAxesMask::LIN_X | JointAxesMask::LIN_Z;
    j.set_limits(JointAxis::LinX, [0.5, 1.5]);
    j.set_limits(JointAxis::LinY, [0., 0.]);
    j.limit_springs[JointAxis::LinY as usize] = Some([100., 10.]);
    let (p, _) = simulate(
        j,
        RigidBodyBuilder::dynamic().translation(Vector::X * 2.),
        -Vector::Y * 9.81,
    );
    assert!((p.y + 0.0981).abs() < 0.005, "expected mg/k sag: {p:?}");
    assert!((0.499..=1.501).contains(&p.x), "{p:?}");
}

#[test]
fn angular_spring_torque_is_independent_of_the_drift_correction_cap() {
    fn speed(cap: Real) -> Real {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::ZERO;
        world
            .integration_parameters
            .normalized_max_corrective_velocity = cap;
        let anchor = world.insert_body(RigidBodyBuilder::fixed());
        let body = world.insert_body(RigidBodyBuilder::dynamic().rotation(Vector::X * 0.2));
        world.insert_collider(ColliderBuilder::ball(0.1).mass(1.0), Some(body));
        let mut joint = GenericJoint::default();
        joint.set_limits(JointAxis::AngX, [-0.01745, 0.01745]);
        joint.limit_springs[JointAxis::AngX as usize] = Some([0.2, 0.0005]);
        world.insert_impulse_joint(anchor, body, joint);
        world.step();
        world.bodies[body].angvel().x
    }
    let uncapped = speed(Real::MAX);
    assert!(uncapped < -0.1, "expected restoring torque, got {uncapped}");
    assert!((speed(3.0) - uncapped).abs() < 1e-5);
}
