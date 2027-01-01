//! `KHR_physics_rigid_bodies` materials: `staticFriction` while the surfaces do not slide on each
//! other, `dynamicFriction` while they do.

use rapier3d::prelude::*;

const TAN: Real = 0.5;

/// A box on a slope of `tan = 0.5`, pushed downhill at `speed`. Returns how far it slid in two
/// seconds, and its final speed.
fn slide(
    slope: ColliderBuilder,
    on_it: ColliderBuilder,
    speed: Real,
    model: FrictionModel,
) -> (Real, Real) {
    let mut world = PhysicsWorld::new();
    world.integration_parameters.friction_model = model;
    let tilt = Vector::Z * TAN.atan();
    let turn = Rotation::from_scaled_axis(tilt);
    world.insert_collider(slope.rotation(tilt), None);
    let start = turn * (Vector::Y * 0.6);
    let body = world.insert_body(
        RigidBodyBuilder::dynamic()
            .translation(start)
            .rotation(tilt)
            .linvel(turn * (-Vector::X * speed)),
    );
    world.insert_collider(on_it, Some(body));
    for _ in 0..120 {
        world.step();
    }
    let body = &world.bodies[body];
    (
        (body.translation() - start).length(),
        body.linvel().length(),
    )
}

fn slope() -> ColliderBuilder {
    ColliderBuilder::cuboid(100.0, 0.5, 2.0)
}

fn cube() -> ColliderBuilder {
    ColliderBuilder::cuboid(0.2, 0.1, 0.2)
}

const MODELS: [FrictionModel; 2] = [FrictionModel::Simplified, FrictionModel::Coulomb];

#[test]
fn a_box_at_rest_holds_by_static_friction() {
    for model in MODELS {
        let (slid, _) = slide(
            slope().friction(0.1).static_friction(0.9),
            cube().friction(0.1).static_friction(0.9),
            0.0,
            model,
        );
        assert!(slid < 0.05, "{model:?}: slid {slid} m");
    }
}

#[test]
fn a_sliding_box_only_feels_dynamic_friction() {
    for model in MODELS {
        let (slid, speed) = slide(
            slope().friction(0.1).static_friction(0.9),
            cube().friction(0.1).static_friction(0.9),
            1.0,
            model,
        );
        // a = g (sin - 0.1 cos), for two seconds from 1 m/s.
        let cos = 1.0 / (1.0 + TAN * TAN).sqrt();
        let accel = 9.81 * cos * (TAN - 0.1);
        assert!(
            (speed - (1.0 + 2.0 * accel)).abs() < 0.2,
            "{model:?}: {speed} m/s"
        );
        assert!(
            (slid - (2.0 + 2.0 * accel)).abs() < 0.4,
            "{model:?}: {slid} m"
        );
    }
}

#[test]
fn a_box_steeper_than_static_friction_breaks_away() {
    for model in MODELS {
        let material = |c: ColliderBuilder| c.friction(0.1).static_friction(0.4);
        let (slid, _) = slide(material(slope()), material(cube()), 0.0, model);
        // Only the first moments are at the static coefficient.
        assert!(slid > 5.0, "{model:?}: slid {slid} m");
    }
}

#[test]
fn static_friction_defaults_to_friction_and_combines() {
    for model in MODELS {
        let (slid, _) = slide(slope().friction(0.1), cube().friction(0.1), 0.0, model);
        assert!(slid > 5.0, "no static coefficient: slid {slid} m");
        let (slid, _) = slide(slope().friction(0.9), cube().friction(0.9), 0.0, model);
        assert!(slid < 0.05, "no static coefficient: slid {slid} m");
        // (0.1 + 1.1) / 2 holds, and min does not.
        let on_it = cube().friction(0.1).static_friction(1.1);
        let (slid, _) = slide(slope().friction(0.1), on_it.clone(), 0.0, model);
        assert!(slid < 0.05, "average: slid {slid} m");
        let on_it = on_it.friction_combine_rule(CoefficientCombineRule::Min);
        let (slid, _) = slide(slope().friction(0.1), on_it, 0.0, model);
        assert!(slid > 5.0, "min: slid {slid} m");
    }
}
