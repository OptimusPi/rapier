import {
    RawContactForceEvent,
    RawEventQueue,
    RawImpulseJointBreakEvent,
    RawSoftBodyTearEvent,
} from "../raw";
import {ImpulseJointHandle, RigidBodyHandle, SoftBodyTearEvent} from "../dynamics";
import {Collider, ColliderHandle} from "../geometry";
import {Vector, VectorOps, scratchBuffer} from "../math";

/**
 * Flags indicating what events are enabled for colliders.
 */
export enum ActiveEvents {
    NONE = 0,
    /**
     * Enable collision events.
     */
    COLLISION_EVENTS = 0b0001,
    /**
     * Enable contact force events.
     */
    CONTACT_FORCE_EVENTS = 0b0010,
}

/**
 * Event occurring when the sum of the magnitudes of the
 * contact forces between two colliders exceed a threshold.
 *
 * This object should **not** be stored anywhere. Its properties can only be
 * read from within the closure given to `EventHandler.drainContactForceEvents`.
 */
export class TempContactForceEvent {
    raw: RawContactForceEvent;

    public free() {
        if (!!this.raw) {
            this.raw.free();
        }
        this.raw = undefined;
    }

    /**
     * The first collider involved in the contact.
     */
    public collider1(): ColliderHandle {
        return this.raw.collider1();
    }

    /**
     * The second collider involved in the contact.
     */
    public collider2(): ColliderHandle {
        return this.raw.collider2();
    }

    /**
     * The sum of all the forces between the two colliders.
     */
    public totalForce(target?: Vector): Vector {
        this.raw.total_force(scratchBuffer);
        return VectorOps.fromBuffer(scratchBuffer, target);
    }

    /**
     * The sum of the magnitudes of each force between the two colliders.
     *
     * Note that this is **not** the same as the magnitude of `self.total_force`.
     * Here we are summing the magnitude of all the forces, instead of taking
     * the magnitude of their sum.
     */
    public totalForceMagnitude(): number {
        return this.raw.total_force_magnitude();
    }

    /**
     * The world-space (unit) direction of the force with strongest magnitude.
     */
    public maxForceDirection(target?: Vector): Vector {
        this.raw.max_force_direction(scratchBuffer);
        return VectorOps.fromBuffer(scratchBuffer, target);
    }

    /**
     * The magnitude of the largest force at a contact point of this contact pair.
     */
    public maxForceMagnitude(): number {
        return this.raw.max_force_magnitude();
    }
}

/**
 * Event emitted when an impulse joint automatically breaks because its linear force or angular
 * torque impulse exceeded its configured threshold during a step.
 *
 * This object should **not** be stored anywhere. Its properties can only be
 * read from within the closure given to `EventQueue.drainImpulseJointBreakEvents`.
 */
export class TempImpulseJointBreakEvent {
    raw: RawImpulseJointBreakEvent;

    public free() {
        if (!!this.raw) {
            this.raw.free();
        }
        this.raw = undefined;
    }

    /**
     * The handle of the joint that broke.
     */
    public handle(): ImpulseJointHandle {
        return this.raw.handle();
    }

    /**
     * The first rigid-body attached to the broken joint.
     */
    public body1(): RigidBodyHandle {
        return this.raw.body1();
    }

    /**
     * The second rigid-body attached to the broken joint.
     */
    public body2(): RigidBodyHandle {
        return this.raw.body2();
    }

    /**
     * Total world-space linear impulse (N*s) applied by the joint on body 1 on the breaking step.
     */
    public forceImpulse(target?: Vector): Vector {
        this.raw.forceImpulse(scratchBuffer);
        return VectorOps.fromBuffer(scratchBuffer, target);
    }

    // #if DIM2
    /**
     * Total angular impulse (N*m*s) applied by the joint on body 1 on the breaking step.
     */
    public torqueImpulse(): number {
        return this.raw.torqueImpulse();
    }
    // #endif

    // #if DIM3
    /**
     * Total world-space angular impulse (N*m*s) applied by the joint on body 1 on the breaking step.
     */
    public torqueImpulse(target?: Vector): Vector {
        this.raw.torqueImpulse(scratchBuffer);
        return VectorOps.fromBuffer(scratchBuffer, target);
    }
    // #endif
}

/**
 * A structure responsible for collecting events generated
 * by the physics engine.
 *
 * To avoid leaking WASM resources, this MUST be freed manually with `eventQueue.free()`
 * once you are done using it.
 */
export class EventQueue {
    raw: RawEventQueue;

    /**
     * Creates a new event collector.
     *
     * @param autoDrain -setting this to `true` is strongly recommended. If true, the collector will
     * be automatically drained before each `world.step(collector)`. If false, the collector will
     * keep all events in memory unless it is manually drained/cleared; this may lead to unbounded use of
     * RAM if no drain is performed.
     */
    constructor(autoDrain: boolean, raw?: RawEventQueue) {
        this.raw = raw || new RawEventQueue(autoDrain);
    }

    /**
     * Release the WASM memory occupied by this event-queue.
     */
    public free() {
        if (!!this.raw) {
            this.raw.free();
        }
        this.raw = undefined;
    }

    /**
     * Applies the given javascript closure on each collision event of this collector, then clear
     * the internal collision event buffer.
     *
     * @param f - JavaScript closure applied to each collision event. The
     * closure must take three arguments: two integers representing the handles of the colliders
     * involved in the collision, and a boolean indicating if the collision started (true) or stopped
     * (false).
     */
    public drainCollisionEvents(
        f: (
            handle1: ColliderHandle,
            handle2: ColliderHandle,
            started: boolean,
        ) => void,
    ) {
        this.raw.drainCollisionEvents(f);
    }

    /**
     * Applies the given javascript closure on each contact force event of this collector, then clear
     * the internal collision event buffer.
     *
     * @param f - JavaScript closure applied to each collision event. The
     *            closure must take one `TempContactForceEvent` argument.
     */
    public drainContactForceEvents(f: (event: TempContactForceEvent) => void) {
        let event = new TempContactForceEvent();
        this.raw.drainContactForceEvents((raw: RawContactForceEvent) => {
            event.raw = raw;
            f(event);
            event.free();
        });
    }

    /**
     * Applies the given javascript closure on each soft-body tear event of this collector,
     * then clears the internal tear event buffer.
     *
     * The pieces a tear split off are only wrapped once `World.mapNewSoftBodies` (called by
     * `World.step` after draining) ran; the event itself is only valid inside the closure.
     *
     * @param f - JavaScript closure applied to each tear event. The closure must take one
     *            `SoftBodyTearEvent` argument.
     */
    public drainSoftBodyTearEvents(f: (event: SoftBodyTearEvent) => void) {
        let event = new SoftBodyTearEvent();
        this.raw.drainSoftBodyTearEvents((raw: RawSoftBodyTearEvent) => {
            event.raw = raw;
            f(event);
            event.free();
        });
    }

    /**
     * Applies the given javascript closure on each impulse-joint break event of this collector,
     * then clears the internal break event buffer.
     *
     * @param f - JavaScript closure applied to each break event. The closure must take one
     *            `TempImpulseJointBreakEvent` argument.
     */
    public drainImpulseJointBreakEvents(
        f: (event: TempImpulseJointBreakEvent) => void,
    ) {
        let event = new TempImpulseJointBreakEvent();
        this.raw.drainImpulseJointBreakEvents(
            (raw: RawImpulseJointBreakEvent) => {
                event.raw = raw;
                f(event);
                event.free();
            },
        );
    }

    /**
     * Removes all events contained by this collector
     */
    public clear() {
        this.raw.clear();
    }
}
