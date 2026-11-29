package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collisiondetection.BroadPhase;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Integrates body poses and velocities and predicts bounding boxes. Port of BepuPhysics.PoseIntegrator&lt;TCallbacks&gt;
 * (plus the per-body work of BoundingBoxBatcher for convex shapes).
 */
public final class PoseIntegrator {
    private final Bodies bodies;
    private final Shapes shapes;
    private final BroadPhase broadPhase;
    public final IPoseIntegratorCallbacks callbacks;

    private final BodyVelocity predictedVelocity = new BodyVelocity();
    private final BodyVelocity previousVelocity = new BodyVelocity();
    private final Vector3 min = new Vector3();
    private final Vector3 max = new Vector3();
    private final Quaternion previousOrientation = new Quaternion();
    private final Symmetric3x3 inverseInertiaScratch = new Symmetric3x3();

    public PoseIntegrator(Bodies bodies, Shapes shapes, BroadPhase broadPhase, IPoseIntegratorCallbacks callbacks) {
        this.bodies = bodies;
        this.shapes = shapes;
        this.broadPhase = broadPhase;
        this.callbacks = callbacks;
    }

    private static void updateSleepCandidacy(float velocityHeuristic, BodyActivity activity) {
        if (velocityHeuristic > activity.sleepThreshold) {
            activity.timestepsUnderThresholdCount = 0;
            activity.sleepCandidate = false;
        } else {
            if (activity.timestepsUnderThresholdCount < 255) {
                ++activity.timestepsUnderThresholdCount;
                if (activity.timestepsUnderThresholdCount >= activity.minimumTimestepsUnderThreshold) {
                    activity.sleepCandidate = true;
                }
            }
        }
    }

    /**
     * Predicts the bounding boxes of active bodies by speculatively integrating velocity, and updates sleep candidacy.
     * Bounds are written into the broad phase active tree leaves without refitting.
     */
    public void predictBoundingBoxes(float dt) {
        callbacks.prepareForIntegration(dt);
        BodySet set = bodies.sets[0];
        boolean integrateKinematics = callbacks.integrateVelocityForKinematics();
        for (int i = 0; i < set.count; ++i) {
            BodyVelocity velocity = set.velocities[i];
            BodyInertia localInertia = set.localInertias[i];
            RigidPose pose = set.poses[i];
            float sleepEnergy = velocity.linear.lengthSquared() + velocity.angular.lengthSquared();
            predictedVelocity.set(velocity);
            if (integrateKinematics || !Bodies.isKinematic(localInertia)) {
                callbacks.integrateVelocity(i, pose.position, pose.orientation, localInertia, 0, dt, predictedVelocity);
            }
            updateSleepCandidacy(sleepEnergy, set.activity[i]);
            Collidable collidable = set.collidables[i];
            if (collidable.shape.exists()) {
                computeAndWriteBounds(pose, predictedVelocity, collidable, dt);
            }
        }
    }

    private void computeAndWriteBounds(RigidPose pose, BodyVelocity velocity, Collidable collidable, float dt) {
        IShape shape = shapes.getShape(collidable.shape.type(), collidable.shape.index());
        if (!(shape instanceof IConvexShape convex))
            throw new UnsupportedOperationException("Only convex shapes are supported for bodies so far.");
        convex.computeBounds(pose.orientation, min, max);
        float maximumRadius = convex.maximumRadius();
        float maximumAngularExpansion = convex.maximumAngularExpansion();
        float angularBoundsExpansion = PoseIntegration.getAngularBoundsExpansion(velocity.angular.length(), dt, maximumRadius, maximumAngularExpansion);
        float speculativeMargin = velocity.linear.length() * dt + angularBoundsExpansion;
        speculativeMargin = Math.max(collidable.minimumSpeculativeMargin, Math.min(collidable.maximumSpeculativeMargin, speculativeMargin));
        float maximumBoundsExpansion = collidable.continuity.allowExpansionBeyondSpeculativeMargin() ? Float.MAX_VALUE : speculativeMargin;
        Vector3 v = velocity.linear;
        float dx = v.x * dt, dy = v.y * dt, dz = v.z * dt;
        float minX = Math.max(-maximumBoundsExpansion, Math.min(0, dx) - angularBoundsExpansion);
        float minY = Math.max(-maximumBoundsExpansion, Math.min(0, dy) - angularBoundsExpansion);
        float minZ = Math.max(-maximumBoundsExpansion, Math.min(0, dz) - angularBoundsExpansion);
        float maxX = Math.min(maximumBoundsExpansion, Math.max(0, dx) + angularBoundsExpansion);
        float maxY = Math.min(maximumBoundsExpansion, Math.max(0, dy) + angularBoundsExpansion);
        float maxZ = Math.min(maximumBoundsExpansion, Math.max(0, dz) + angularBoundsExpansion);
        Vector3 p = pose.position;
        min.set(p.x + min.x + minX, p.y + min.y + minY, p.z + min.z + minZ);
        max.set(p.x + max.x + maxX, p.y + max.y + maxY, p.z + max.z + maxZ);
        collidable.speculativeMargin = speculativeMargin;
        broadPhase.setActiveBoundsWithoutRefit(collidable.broadPhaseIndex, min, max);
    }

    /** Integrates pose and velocity for a constrained dynamic body at the start of a substep after the first. Port of TypeProcessor.IntegratePoseAndVelocity. */
    void integratePoseAndVelocity(BodySet set, int bodyIndex, float dt) {
        RigidPose pose = set.poses[bodyIndex];
        BodyVelocity velocity = set.velocities[bodyIndex];
        BodyInertia localInertia = set.localInertias[bodyIndex];
        BodyInertia worldInertia = set.worldInertias[bodyIndex];
        pose.position.addScaled(velocity.linear, dt);
        worldInertia.inverseMass = localInertia.inverseMass;
        AngularIntegrationMode mode = callbacks.angularIntegrationMode();
        if (mode == AngularIntegrationMode.CONSERVE_MOMENTUM) {
            previousOrientation.set(pose.orientation);
            PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, dt * 0.5f, pose.orientation);
            PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, worldInertia.inverseInertiaTensor);
            PoseIntegration.integrateAngularVelocityConserveMomentum(previousOrientation, localInertia.inverseInertiaTensor, worldInertia.inverseInertiaTensor, velocity.angular);
        } else if (mode == AngularIntegrationMode.CONSERVE_MOMENTUM_WITH_GYROSCOPIC_TORQUE) {
            PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, dt * 0.5f, pose.orientation);
            PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, worldInertia.inverseInertiaTensor);
            PoseIntegration.integrateAngularVelocityConserveMomentumWithGyroscopicTorque(pose.orientation, localInertia.inverseInertiaTensor, velocity.angular, dt);
        } else {
            PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, dt * 0.5f, pose.orientation);
            PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, worldInertia.inverseInertiaTensor);
        }
        callbacks.integrateVelocity(bodyIndex, pose.position, pose.orientation, localInertia, 0, dt, velocity);
    }

    /** Integrates velocity only, for a constrained dynamic body in the first substep. Port of TypeProcessor.IntegrateVelocity. */
    void integrateVelocity(BodySet set, int bodyIndex, float dt) {
        RigidPose pose = set.poses[bodyIndex];
        BodyVelocity velocity = set.velocities[bodyIndex];
        BodyInertia localInertia = set.localInertias[bodyIndex];
        BodyInertia worldInertia = set.worldInertias[bodyIndex];
        worldInertia.inverseMass = localInertia.inverseMass;
        PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, worldInertia.inverseInertiaTensor);
        AngularIntegrationMode mode = callbacks.angularIntegrationMode();
        if (mode == AngularIntegrationMode.CONSERVE_MOMENTUM) {
            PoseIntegration.integrate(pose.orientation, velocity.angular, dt * -0.5f, previousOrientation);
            PoseIntegration.integrateAngularVelocityConserveMomentum(previousOrientation, localInertia.inverseInertiaTensor, worldInertia.inverseInertiaTensor, velocity.angular);
        } else if (mode == AngularIntegrationMode.CONSERVE_MOMENTUM_WITH_GYROSCOPIC_TORQUE) {
            PoseIntegration.integrateAngularVelocityConserveMomentumWithGyroscopicTorque(pose.orientation, localInertia.inverseInertiaTensor, velocity.angular, dt);
        }
        callbacks.integrateVelocity(bodyIndex, pose.position, pose.orientation, localInertia, 0, dt, velocity);
    }

    /** Port of PoseIntegrator.IntegrateKinematicVelocities for a single constrained kinematic body. */
    void integrateKinematicVelocity(BodySet set, int bodyIndex, float dt) {
        RigidPose pose = set.poses[bodyIndex];
        callbacks.integrateVelocity(bodyIndex, pose.position, pose.orientation, zeroInertia, 0, dt, set.velocities[bodyIndex]);
    }

    private final BodyInertia zeroInertia = new BodyInertia();

    /** Port of PoseIntegrator.IntegrateKinematicPosesAndVelocities for a single constrained kinematic body. */
    void integrateKinematicPoseAndVelocity(BodySet set, int bodyIndex, float dt) {
        RigidPose pose = set.poses[bodyIndex];
        BodyVelocity velocity = set.velocities[bodyIndex];
        pose.position.addScaled(velocity.linear, dt);
        PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, dt * 0.5f, pose.orientation);
        if (callbacks.integrateVelocityForKinematics()) {
            callbacks.integrateVelocity(bodyIndex, pose.position, pose.orientation, zeroInertia, 0, dt, velocity);
        }
    }

    /**
     * Integrates bodies after the solver's substeps. Constrained bodies only integrate their pose for the final substep;
     * unconstrained bodies get full velocity and pose integration. Port of PoseIntegrator.IntegrateAfterSubstepping.
     */
    public void integrateAfterSubstepping(float dt, int substepCount) {
        float substepDt = dt / substepCount;
        boolean allowSubsteps = callbacks.allowSubstepsForUnconstrainedBodies();
        float velocityIntegrationTimestep = allowSubsteps ? substepDt : dt;
        callbacks.prepareForIntegration(velocityIntegrationTimestep);
        boolean integrateKinematics = callbacks.integrateVelocityForKinematics();
        AngularIntegrationMode mode = callbacks.angularIntegrationMode();
        BodySet set = bodies.sets[0];
        for (int i = 0; i < set.count; ++i) {
            RigidPose pose = set.poses[i];
            BodyVelocity velocity = set.velocities[i];
            boolean constrained = set.constraints[i].count > 0;
            if (constrained) {
                PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, substepDt * 0.5f, pose.orientation);
                pose.position.addScaled(velocity.linear, substepDt);
                continue;
            }
            BodyInertia localInertia = set.localInertias[i];
            boolean kinematic = Bodies.isKinematic(localInertia);
            boolean needsVelocityIntegration = integrateKinematics || !kinematic;
            float effectiveDt = allowSubsteps ? substepDt : dt;
            float halfDt = effectiveDt * 0.5f;
            int integrationStepCount = allowSubsteps ? substepCount : 1;
            for (int stepIndex = 0; stepIndex < integrationStepCount; ++stepIndex) {
                previousVelocity.set(velocity);
                if (needsVelocityIntegration) {
                    callbacks.integrateVelocity(i, pose.position, pose.orientation, localInertia, 0, effectiveDt, velocity);
                }
                pose.position.addScaled(velocity.linear, effectiveDt);
                if (mode == AngularIntegrationMode.CONSERVE_MOMENTUM) {
                    previousOrientation.set(pose.orientation);
                    PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, halfDt, pose.orientation);
                    PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, inverseInertiaScratch);
                    if (needsVelocityIntegration)
                        PoseIntegration.integrateAngularVelocityConserveMomentum(previousOrientation, localInertia.inverseInertiaTensor, inverseInertiaScratch, velocity.angular);
                } else if (mode == AngularIntegrationMode.CONSERVE_MOMENTUM_WITH_GYROSCOPIC_TORQUE) {
                    PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, halfDt, pose.orientation);
                    if (needsVelocityIntegration)
                        PoseIntegration.integrateAngularVelocityConserveMomentumWithGyroscopicTorque(pose.orientation, localInertia.inverseInertiaTensor, velocity.angular, effectiveDt);
                } else {
                    PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, halfDt, pose.orientation);
                }
            }
        }
    }
}
