package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collisiondetection.BroadPhase;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.threading.IThreadDispatcher;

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
    private final com.codewalker.bepu.utilities.Matrix3x3 rotationScratch = new com.codewalker.bepu.utilities.Matrix3x3();

    /** Worker index passed to the callbacks; each worker thread uses its own integrator (see {@link #forWorker}). */
    private final int workerIndex;
    private PoseIntegrator[] workers = new PoseIntegrator[0];

    public PoseIntegrator(Bodies bodies, Shapes shapes, BroadPhase broadPhase, IPoseIntegratorCallbacks callbacks) {
        this(bodies, shapes, broadPhase, callbacks, 0);
    }

    private PoseIntegrator(Bodies bodies, Shapes shapes, BroadPhase broadPhase, IPoseIntegratorCallbacks callbacks, int workerIndex) {
        this.bodies = bodies;
        this.shapes = shapes;
        this.broadPhase = broadPhase;
        this.callbacks = callbacks;
        this.workerIndex = workerIndex;
    }

    /**
     * The integrator used by a worker thread: it shares this integrator's state but has its own scratch, and passes
     * {@code workerIndex} to the callbacks. Worker 0 is this integrator. Create workers before dispatching (not thread safe).
     */
    PoseIntegrator forWorker(int workerIndex) {
        if (workerIndex == 0)
            return this;
        if (workerIndex >= workers.length)
            workers = java.util.Arrays.copyOf(workers, workerIndex + 1);
        if (workers[workerIndex] == null)
            workers[workerIndex] = new PoseIntegrator(bodies, shapes, broadPhase, callbacks, workerIndex);
        return workers[workerIndex];
    }

    /** Creates the worker integrators for {@code workerCount} workers ahead of a dispatch. */
    void ensureWorkers(int workerCount) {
        for (int i = 1; i < workerCount; ++i)
            forWorker(i);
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
        predictBoundingBoxes(dt, null);
    }

    /** {@link #predictBoundingBoxes(float)}, spread over the dispatcher's workers if it isn't null. */
    public void predictBoundingBoxes(float dt, IThreadDispatcher dispatcher) {
        callbacks.prepareForIntegration(dt);
        int count = bodies.sets[0].count;
        if (dispatcher == null || dispatcher.threadCount() == 1 || count < 2 * BODY_BLOCK_SIZE) {
            predictBoundingBoxes(dt, 0, count);
            return;
        }
        dispatchBodyBlocks(dispatcher, count, (integrator, start, end) -> integrator.predictBoundingBoxes(dt, start, end));
    }

    private void predictBoundingBoxes(float dt, int start, int end) {
        BodySet set = bodies.sets[0];
        boolean integrateKinematics = callbacks.integrateVelocityForKinematics();
        for (int i = start; i < end; ++i) {
            BodyVelocity velocity = set.velocities[i];
            BodyInertia localInertia = set.localInertias[i];
            RigidPose pose = set.poses[i];
            float sleepEnergy = velocity.linear.lengthSquared() + velocity.angular.lengthSquared();
            predictedVelocity.set(velocity);
            if (integrateKinematics || !Bodies.isKinematic(localInertia)) {
                callbacks.integrateVelocity(i, pose.position, pose.orientation, localInertia, workerIndex, dt, predictedVelocity);
            }
            updateSleepCandidacy(sleepEnergy, set.activity[i]);
            Collidable collidable = set.collidables[i];
            if (collidable.shape.exists()) {
                computeAndWriteBounds(pose, predictedVelocity, collidable, dt);
            }
        }
    }

    static final int BODY_BLOCK_SIZE = 64;

    interface BodyRangeWork {
        void execute(PoseIntegrator worker, int start, int end);
    }

    /** Runs {@code work} over blocks of the active bodies on the dispatcher's workers, each with its own integrator. */
    private void dispatchBodyBlocks(IThreadDispatcher dispatcher, int count, BodyRangeWork work) {
        int blockCount = (count + BODY_BLOCK_SIZE - 1) / BODY_BLOCK_SIZE;
        int workerCount = Math.min(dispatcher.threadCount(), blockCount);
        ensureWorkers(workerCount);
        java.util.concurrent.atomic.AtomicInteger nextBlock = new java.util.concurrent.atomic.AtomicInteger();
        dispatcher.dispatchWorkers(worker -> {
            PoseIntegrator integrator = forWorker(worker);
            int block;
            while ((block = nextBlock.getAndIncrement()) < blockCount) {
                int start = block * BODY_BLOCK_SIZE;
                work.execute(integrator, start, Math.min(count, start + BODY_BLOCK_SIZE));
            }
        }, workerCount);
    }

    private final Vector3 childMin = new Vector3(), childMax = new Vector3();
    private final Vector3 childPosition = new Vector3(), childLinearVelocity = new Vector3(), angularContribution = new Vector3();
    private final com.codewalker.bepu.utilities.Quaternion childOrientation = new com.codewalker.bepu.utilities.Quaternion();

    private void computeAndWriteBounds(RigidPose pose, BodyVelocity velocity, Collidable collidable, float dt) {
        IShape shape = shapes.getShape(collidable.shape.type(), collidable.shape.index());
        if (shape instanceof IConvexShape convex) {
            convex.computeBounds(pose.orientation, min, max);
            collidable.speculativeMargin = expandBounds(pose.position, velocity.linear, velocity.angular, convex.maximumRadius(), convex.maximumAngularExpansion(), collidable, dt, min, max);
        } else if (shape instanceof com.codewalker.bepu.physics.collidables.ICompoundShape compound) {
            // Port of BoundingBoxBatcher.ExecuteCompoundBatch / Compound.AddChildBoundsToBatcher: every child is bounded
            // with its own velocity (the angular contribution clamped to the child's offset) and the bounds are merged.
            collidable.speculativeMargin = 0;
            min.set(Float.MAX_VALUE);
            max.set(-Float.MAX_VALUE);
            for (int i = 0; i < compound.childCount(); ++i) {
                com.codewalker.bepu.physics.collidables.CompoundChild child = compound.getChild(i);
                com.codewalker.bepu.physics.collidables.CompoundChild.getRotatedChildPose(child.localPosition, child.localOrientation, pose.orientation, childPosition, childOrientation);
                angularContribution.cross(velocity.angular, childPosition);
                float contributionLengthSquared = angularContribution.lengthSquared();
                float localPoseRadiusSquared = childPosition.lengthSquared();
                if (contributionLengthSquared > localPoseRadiusSquared)
                    angularContribution.scale((float) (Math.sqrt(localPoseRadiusSquared) / Math.sqrt(contributionLengthSquared)));
                childLinearVelocity.set(velocity.linear).add(angularContribution);
                childPosition.add(pose.position);
                IConvexShape childShape = (IConvexShape) shapes.getShape(child.shapeIndex.type(), child.shapeIndex.index());
                childShape.computeBounds(childOrientation, childMin, childMax);
                float childMargin = expandBounds(childPosition, childLinearVelocity, velocity.angular, childShape.maximumRadius(), childShape.maximumAngularExpansion(), collidable, dt, childMin, childMax);
                collidable.speculativeMargin = Math.max(collidable.speculativeMargin, childMargin);
                min.min(childMin);
                max.max(childMax);
            }
        } else if (shape instanceof com.codewalker.bepu.physics.collidables.Mesh mesh) {
            // Port of BoundingBoxBatcher.ExecuteHomogeneousCompoundBatch: radii estimated from the bounds.
            mesh.computeBounds(pose.orientation, min, max);
            float absMinX = Math.abs(min.x), absMinY = Math.abs(min.y), absMinZ = Math.abs(min.z);
            float absMaxX = Math.abs(max.x), absMaxY = Math.abs(max.y), absMaxZ = Math.abs(max.z);
            float mx = Math.max(absMinX, absMaxX), my = Math.max(absMinY, absMaxY), mz = Math.max(absMinZ, absMaxZ);
            float maximumRadius = (float) Math.sqrt(mx * mx + my * my + mz * mz);
            float minimumRadius = Math.min(Math.min(absMinX, absMaxX), Math.min(Math.min(absMinY, absMaxY), Math.min(absMinZ, absMaxZ)));
            collidable.speculativeMargin = expandBounds(pose.position, velocity.linear, velocity.angular, maximumRadius, maximumRadius - minimumRadius, collidable, dt, min, max);
        } else {
            throw new UnsupportedOperationException("Bounds for shape type " + shape.getClass().getSimpleName() + " are not supported.");
        }
        broadPhase.setActiveBoundsWithoutRefit(collidable.broadPhaseIndex, min, max);
    }

    /**
     * Expands local bounds (relative to {@code position}) by the motion over dt, clamped by the collidable's margins, and
     * moves them to world space. Returns the speculative margin. Port of the per-shape part of BoundingBoxBatcher.
     */
    private static float expandBounds(Vector3 position, Vector3 linearVelocity, Vector3 angularVelocity, float maximumRadius, float maximumAngularExpansion,
                                      Collidable collidable, float dt, Vector3 min, Vector3 max) {
        float angularBoundsExpansion = PoseIntegration.getAngularBoundsExpansion(angularVelocity.length(), dt, maximumRadius, maximumAngularExpansion);
        float speculativeMargin = linearVelocity.length() * dt + angularBoundsExpansion;
        speculativeMargin = Math.max(collidable.minimumSpeculativeMargin, Math.min(collidable.maximumSpeculativeMargin, speculativeMargin));
        float maximumBoundsExpansion = collidable.continuity.allowExpansionBeyondSpeculativeMargin() ? Float.MAX_VALUE : speculativeMargin;
        float dx = linearVelocity.x * dt, dy = linearVelocity.y * dt, dz = linearVelocity.z * dt;
        float minX = Math.max(-maximumBoundsExpansion, Math.min(0, dx) - angularBoundsExpansion);
        float minY = Math.max(-maximumBoundsExpansion, Math.min(0, dy) - angularBoundsExpansion);
        float minZ = Math.max(-maximumBoundsExpansion, Math.min(0, dz) - angularBoundsExpansion);
        float maxX = Math.min(maximumBoundsExpansion, Math.max(0, dx) + angularBoundsExpansion);
        float maxY = Math.min(maximumBoundsExpansion, Math.max(0, dy) + angularBoundsExpansion);
        float maxZ = Math.min(maximumBoundsExpansion, Math.max(0, dz) + angularBoundsExpansion);
        Vector3 p = position;
        min.set(p.x + min.x + minX, p.y + min.y + minY, p.z + min.z + minZ);
        max.set(p.x + max.x + maxX, p.y + max.y + maxY, p.z + max.z + maxZ);
        return speculativeMargin;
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
            PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, rotationScratch, worldInertia.inverseInertiaTensor);
            PoseIntegration.integrateAngularVelocityConserveMomentum(previousOrientation, localInertia.inverseInertiaTensor, worldInertia.inverseInertiaTensor, velocity.angular);
        } else if (mode == AngularIntegrationMode.CONSERVE_MOMENTUM_WITH_GYROSCOPIC_TORQUE) {
            PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, dt * 0.5f, pose.orientation);
            PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, rotationScratch, worldInertia.inverseInertiaTensor);
            PoseIntegration.integrateAngularVelocityConserveMomentumWithGyroscopicTorque(pose.orientation, localInertia.inverseInertiaTensor, velocity.angular, dt);
        } else {
            PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, dt * 0.5f, pose.orientation);
            PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, rotationScratch, worldInertia.inverseInertiaTensor);
        }
        callbacks.integrateVelocity(bodyIndex, pose.position, pose.orientation, localInertia, workerIndex, dt, velocity);
    }

    /** Integrates velocity only, for a constrained dynamic body in the first substep. Port of TypeProcessor.IntegrateVelocity. */
    void integrateVelocity(BodySet set, int bodyIndex, float dt) {
        RigidPose pose = set.poses[bodyIndex];
        BodyVelocity velocity = set.velocities[bodyIndex];
        BodyInertia localInertia = set.localInertias[bodyIndex];
        BodyInertia worldInertia = set.worldInertias[bodyIndex];
        worldInertia.inverseMass = localInertia.inverseMass;
        PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, rotationScratch, worldInertia.inverseInertiaTensor);
        AngularIntegrationMode mode = callbacks.angularIntegrationMode();
        if (mode == AngularIntegrationMode.CONSERVE_MOMENTUM) {
            PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, dt * -0.5f, previousOrientation);
            PoseIntegration.integrateAngularVelocityConserveMomentum(previousOrientation, localInertia.inverseInertiaTensor, worldInertia.inverseInertiaTensor, velocity.angular);
        } else if (mode == AngularIntegrationMode.CONSERVE_MOMENTUM_WITH_GYROSCOPIC_TORQUE) {
            PoseIntegration.integrateAngularVelocityConserveMomentumWithGyroscopicTorque(pose.orientation, localInertia.inverseInertiaTensor, velocity.angular, dt);
        }
        callbacks.integrateVelocity(bodyIndex, pose.position, pose.orientation, localInertia, workerIndex, dt, velocity);
    }

    /** Port of PoseIntegrator.IntegrateKinematicVelocities for a single constrained kinematic body. */
    void integrateKinematicVelocity(BodySet set, int bodyIndex, float dt) {
        RigidPose pose = set.poses[bodyIndex];
        callbacks.integrateVelocity(bodyIndex, pose.position, pose.orientation, zeroInertia, workerIndex, dt, set.velocities[bodyIndex]);
    }

    private final BodyInertia zeroInertia = new BodyInertia();

    /** Port of PoseIntegrator.IntegrateKinematicPosesAndVelocities for a single constrained kinematic body. */
    void integrateKinematicPoseAndVelocity(BodySet set, int bodyIndex, float dt) {
        RigidPose pose = set.poses[bodyIndex];
        BodyVelocity velocity = set.velocities[bodyIndex];
        pose.position.addScaled(velocity.linear, dt);
        PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, dt * 0.5f, pose.orientation);
        if (callbacks.integrateVelocityForKinematics()) {
            callbacks.integrateVelocity(bodyIndex, pose.position, pose.orientation, zeroInertia, workerIndex, dt, velocity);
        }
    }

    /**
     * Integrates bodies after the solver's substeps. Constrained bodies only integrate their pose for the final substep;
     * unconstrained bodies get full velocity and pose integration. Port of PoseIntegrator.IntegrateAfterSubstepping.
     */
    public void integrateAfterSubstepping(float dt, int substepCount) {
        integrateAfterSubstepping(dt, substepCount, null);
    }

    /** {@link #integrateAfterSubstepping(float, int)}, spread over the dispatcher's workers if it isn't null. */
    public void integrateAfterSubstepping(float dt, int substepCount, IThreadDispatcher dispatcher) {
        float substepDt = dt / substepCount;
        boolean allowSubsteps = callbacks.allowSubstepsForUnconstrainedBodies();
        float velocityIntegrationTimestep = allowSubsteps ? substepDt : dt;
        callbacks.prepareForIntegration(velocityIntegrationTimestep);
        int count = bodies.sets[0].count;
        if (dispatcher == null || dispatcher.threadCount() == 1 || count < 2 * BODY_BLOCK_SIZE) {
            integrateAfterSubstepping(dt, substepCount, 0, count);
            return;
        }
        dispatchBodyBlocks(dispatcher, count, (integrator, start, end) -> integrator.integrateAfterSubstepping(dt, substepCount, start, end));
    }

    private void integrateAfterSubstepping(float dt, int substepCount, int start, int end) {
        float substepDt = dt / substepCount;
        boolean allowSubsteps = callbacks.allowSubstepsForUnconstrainedBodies();
        boolean integrateKinematics = callbacks.integrateVelocityForKinematics();
        AngularIntegrationMode mode = callbacks.angularIntegrationMode();
        BodySet set = bodies.sets[0];
        for (int i = start; i < end; ++i) {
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
                    callbacks.integrateVelocity(i, pose.position, pose.orientation, localInertia, workerIndex, effectiveDt, velocity);
                }
                pose.position.addScaled(velocity.linear, effectiveDt);
                if (mode == AngularIntegrationMode.CONSERVE_MOMENTUM) {
                    previousOrientation.set(pose.orientation);
                    PoseIntegration.integrateHalfDt(pose.orientation, velocity.angular, halfDt, pose.orientation);
                    PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, rotationScratch, inverseInertiaScratch);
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
