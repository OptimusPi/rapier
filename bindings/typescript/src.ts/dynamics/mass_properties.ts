// #if DIM3
import {RawMassProperties} from "../raw";
import {Rotation, RotationOps, Vector, VectorOps} from "../math";

/**
 * Mass, center of mass, principal angular inertia and principal inertia frame of a rigid-body.
 *
 * A principal inertia component of `0` means infinite inertia: rotation about that axis is locked.
 */
export interface MassPropertiesData {
    mass: number;
    centerOfMass: Vector;
    principalAngularInertia: Vector;
    angularInertiaLocalFrame: Rotation;
}

/**
 * Maps mass properties authored in a body's unscaled local space through a per-axis scale
 * (non-uniform and negative/reflected scales included), keeping the mass fixed.
 *
 * Computed in Rust by Parry (`MassProperties::scaled_nonuniformly`): the second-moment tensor
 * `C = tr(I)/2·Id − I` is mapped to `S C Sᵀ`, the inertia tensor is rebuilt and diagonalized with
 * glamx's symmetric eigensolver. The center of mass is scaled. Locked axes (principal inertia `0`)
 * stay locked under uniform absolute scale. For other scales supply the original
 * finite moments before locking. A zero sentinel loses information needed for rescaling.
 * @throws RangeError if scaling locked moments would require inferring missing data.
 */
export function scaleMassProperties(
    props: MassPropertiesData,
    scale: Vector,
): MassPropertiesData {
    const inertia = props.principalAngularInertia;
    const locked = inertia.x === 0 || inertia.y === 0 || inertia.z === 0;
    if (locked && (Math.abs(scale.x) !== Math.abs(scale.y) || Math.abs(scale.x) !== Math.abs(scale.z))) {
        throw new RangeError(
            "Non-uniform scaling of locked inertia requires the original finite moments. Scale before applying locks.",
        );
    }
    const rawCom = VectorOps.intoRaw(props.centerOfMass);
    const rawInertia = VectorOps.intoRaw(props.principalAngularInertia);
    const rawFrame = RotationOps.intoRaw(props.angularInertiaLocalFrame);
    const rawScale = VectorOps.intoRaw(scale);
    const raw = new RawMassProperties(props.mass, rawCom, rawInertia, rawFrame);
    const scaled = raw.scaledFixedMass(rawScale);

    const rawOutCom = scaled.localCom();
    const rawOutInertia = scaled.principalInertia();
    const rawOutFrame = scaled.principalInertiaLocalFrame();
    const result: MassPropertiesData = {
        mass: scaled.mass(),
        centerOfMass: VectorOps.fromRaw(rawOutCom),
        principalAngularInertia: VectorOps.fromRaw(rawOutInertia),
        angularInertiaLocalFrame: RotationOps.fromRaw(rawOutFrame),
    };

    rawCom.free();
    rawInertia.free();
    rawFrame.free();
    rawScale.free();
    raw.free();
    scaled.free();
    return result;
}
// #endif
export {};
