package com.codewalker.bepu.physics;

/** Port of BepuPhysics.AngularIntegrationMode. */
public enum AngularIntegrationMode {
    /** Angular velocity is directly integrated and does not change as the body pose changes. Does not conserve angular momentum. */
    NONCONSERVING,
    /** Approximately conserves angular momentum by updating the angular velocity according to the change in world inertia. */
    CONSERVE_MOMENTUM,
    /** Approximately conserves angular momentum by including an implicit gyroscopic torque. */
    CONSERVE_MOMENTUM_WITH_GYROSCOPIC_TORQUE
}
