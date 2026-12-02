package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodySet;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;

/**
 * Shared loop for constraints with three or more bodies. Port of BepuPhysics.Constraints.ThreeBodyTypeProcessor and
 * FourBodyTypeProcessor: the body states of each constraint are gathered into arrays (index 0 = A, 1 = B, ...).
 */
public abstract class MultiBodyTypeProcessor extends TypeProcessor {
    private final RigidPose[] poses;
    private final BodyInertia[] inertias;
    private final BodyVelocity[] velocities;

    protected MultiBodyTypeProcessor(int typeId, int bodiesPerConstraint, int prestepStride, int impulseStride) {
        super(typeId, bodiesPerConstraint, prestepStride, impulseStride);
        poses = new RigidPose[bodiesPerConstraint];
        inertias = new BodyInertia[bodiesPerConstraint];
        velocities = new BodyVelocity[bodiesPerConstraint];
    }

    protected abstract void warmStart(float[] p, int pi, float[] a, int ai, RigidPose[] poses, BodyInertia[] inertias, BodyVelocity[] velocities);

    protected abstract void solve(float[] p, int pi, float[] a, int ai, RigidPose[] poses, BodyInertia[] inertias, float dt, float inverseDt, BodyVelocity[] velocities);

    private void gather(TypeBatch typeBatch, BodySet bodies, int constraint) {
        int base = constraint * bodiesPerConstraint;
        for (int k = 0; k < bodiesPerConstraint; ++k) {
            int body = typeBatch.bodyReferences[base + k];
            poses[k] = bodies.poses[body];
            inertias[k] = bodies.worldInertias[body];
            velocities[k] = bodies.velocities[body];
        }
    }

    @Override
    public void warmStart(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
        for (int i = start; i < end; ++i) {
            gather(typeBatch, bodies, i);
            warmStart(typeBatch.prestep, i * prestepStride, typeBatch.accumulatedImpulses, i * impulseStride, poses, inertias, velocities);
        }
    }

    @Override
    public void solve(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
        for (int i = start; i < end; ++i) {
            gather(typeBatch, bodies, i);
            solve(typeBatch.prestep, i * prestepStride, typeBatch.accumulatedImpulses, i * impulseStride, poses, inertias, dt, inverseDt, velocities);
        }
    }
}
