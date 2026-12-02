package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodySet;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;

/** Shared loop for one body constraints. Port of BepuPhysics.Constraints.OneBodyTypeProcessor. See {@link TwoBodyTypeProcessor}. */
public abstract class OneBodyTypeProcessor extends TypeProcessor {
    protected OneBodyTypeProcessor(int typeId, int prestepStride, int impulseStride) {
        super(typeId, 1, prestepStride, impulseStride);
    }

    protected abstract void warmStart(float[] p, int pi, float[] a, int ai, RigidPose pose, BodyInertia inertia, BodyVelocity wsv);

    protected abstract void solve(float[] p, int pi, float[] a, int ai, RigidPose pose, BodyInertia inertia, float dt, float inverseDt, BodyVelocity wsv);

    @Override
    public void warmStart(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
        int[] refs = typeBatch.bodyReferences;
        for (int i = start; i < end; ++i) {
            int body = refs[i];
            warmStart(typeBatch.prestep, i * prestepStride, typeBatch.accumulatedImpulses, i * impulseStride, bodies.poses[body], bodies.worldInertias[body], bodies.velocities[body]);
        }
    }

    @Override
    public void solve(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
        int[] refs = typeBatch.bodyReferences;
        for (int i = start; i < end; ++i) {
            int body = refs[i];
            solve(typeBatch.prestep, i * prestepStride, typeBatch.accumulatedImpulses, i * impulseStride, bodies.poses[body], bodies.worldInertias[body], dt, inverseDt, bodies.velocities[body]);
        }
    }
}
