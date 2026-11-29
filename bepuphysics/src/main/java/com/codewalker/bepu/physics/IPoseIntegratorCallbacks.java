package com.codewalker.bepu.physics;

import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Callbacks invoked during pose integration. Port of BepuPhysics.IPoseIntegratorCallbacks.
 * The C# version is invoked on bundles of bodies; the Java version is invoked per body.
 */
public interface IPoseIntegratorCallbacks {
    AngularIntegrationMode angularIntegrationMode();

    /** If true, unconstrained bodies are integrated with the substep duration multiple times; if false, with the full step once. */
    boolean allowSubstepsForUnconstrainedBodies();

    /** If true, kinematic bodies are passed to {@link #integrateVelocity}. */
    boolean integrateVelocityForKinematics();

    void initialize(Simulation simulation);

    /** Called before a set of integrateVelocity calls with the timestep duration they will use. */
    void prepareForIntegration(float dt);

    /**
     * Integrates the velocity of a body (gravity, damping, ...). Modify {@code velocity} in place.
     * Position, orientation and inertia are read only views of the body state.
     */
    void integrateVelocity(int bodyIndex, Vector3 position, Quaternion orientation, BodyInertia localInertia, int workerIndex, float dt, BodyVelocity velocity);
}
