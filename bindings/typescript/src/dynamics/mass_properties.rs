//! Mass-properties values and transforms (backed by Parry).

#[cfg(feature = "dim3")]
use crate::math::{RawRotation, RawVector};
#[cfg(feature = "dim3")]
use rapier::dynamics::MassProperties;
use wasm_bindgen::prelude::*;

/// Mass, center of mass, principal angular inertia and principal inertia frame.
///
/// A zero principal inertia component means infinite inertia (rotation locked) along that axis.
#[cfg(feature = "dim3")]
#[wasm_bindgen]
#[derive(Copy, Clone)]
pub struct RawMassProperties(pub(crate) MassProperties);

#[cfg(feature = "dim3")]
#[wasm_bindgen]
impl RawMassProperties {
    #[wasm_bindgen(constructor)]
    pub fn new(
        mass: f32,
        centerOfMass: &RawVector,
        principalAngularInertia: &RawVector,
        angularInertiaFrame: &RawRotation,
    ) -> Self {
        Self(MassProperties::with_principal_inertia_frame(
            centerOfMass.0,
            mass,
            principalAngularInertia.0,
            angularInertiaFrame.0,
        ))
    }

    pub fn mass(&self) -> f32 {
        self.0.mass()
    }

    pub fn localCom(&self) -> RawVector {
        RawVector(self.0.local_com)
    }

    /// Principal angular inertia; zero for locked (infinite-inertia) axes.
    pub fn principalInertia(&self) -> RawVector {
        RawVector(self.0.principal_inertia())
    }

    pub fn principalInertiaLocalFrame(&self) -> RawRotation {
        RawRotation(self.0.principal_inertia_local_frame)
    }

    /// Maps these mass properties through a per-axis (possibly negative) scale of the local
    /// space, keeping the mass fixed. See parry's `MassProperties::scaled_nonuniformly`.
    pub fn scaledFixedMass(&self, scale: &RawVector) -> RawMassProperties {
        RawMassProperties(self.0.scaled_nonuniformly(scale.0))
    }
}
