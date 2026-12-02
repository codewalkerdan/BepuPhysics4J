package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodySet;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;

/**
 * Shared loop for two body constraints. Port of BepuPhysics.Constraints.TwoBodyTypeProcessor: gathers each
 * constraint's body poses, world inertias and velocities and calls the constraint functions. Velocities are modified
 * in place (the solver integrates constrained bodies before warm starting, so poses are current).
 * <p>
 * Subclasses implement the scalar equivalents of bepu's {@code ITwoBodyConstraintFunctions.WarmStart/Solve}; the
 * prestep data starts at {@code p[pi]} and the accumulated impulses at {@code a[ai]}.
 */
public abstract class TwoBodyTypeProcessor extends TypeProcessor {
    protected TwoBodyTypeProcessor(int typeId, int prestepStride, int impulseStride) {
        super(typeId, 2, prestepStride, impulseStride);
    }

    protected abstract void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                                      BodyVelocity wsvA, BodyVelocity wsvB);

    protected abstract void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                                  float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB);

    /** Override together with {@link #requiresIncrementalSubstepUpdates()} for constraints that track velocities between substeps. */
    protected void incrementallyUpdateForSubstep(float dt, BodyVelocity wsvA, BodyVelocity wsvB, float[] p, int pi) {
    }

    @Override
    public void incrementallyUpdateForSubstep(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
        int[] refs = typeBatch.bodyReferences;
        for (int i = start; i < end; ++i)
            incrementallyUpdateForSubstep(dt, bodies.velocities[refs[i * 2]], bodies.velocities[refs[i * 2 + 1]], typeBatch.prestep, i * prestepStride);
    }

    @Override
    public void warmStart(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
        int[] refs = typeBatch.bodyReferences;
        float[] p = typeBatch.prestep;
        float[] a = typeBatch.accumulatedImpulses;
        for (int i = start; i < end; ++i) {
            int bodyA = refs[i * 2], bodyB = refs[i * 2 + 1];
            warmStart(p, i * prestepStride, a, i * impulseStride, bodies.poses[bodyA], bodies.worldInertias[bodyA], bodies.poses[bodyB], bodies.worldInertias[bodyB],
                    bodies.velocities[bodyA], bodies.velocities[bodyB]);
        }
    }

    @Override
    public void solve(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
        int[] refs = typeBatch.bodyReferences;
        float[] p = typeBatch.prestep;
        float[] a = typeBatch.accumulatedImpulses;
        for (int i = start; i < end; ++i) {
            int bodyA = refs[i * 2], bodyB = refs[i * 2 + 1];
            solve(p, i * prestepStride, a, i * impulseStride, bodies.poses[bodyA], bodies.worldInertias[bodyA], bodies.poses[bodyB], bodies.worldInertias[bodyB],
                    dt, inverseDt, bodies.velocities[bodyA], bodies.velocities[bodyB]);
        }
    }
}
