package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Point on body A that tries to stay at a point on body B (3 linear degrees of freedom). Port of BepuPhysics.Constraints.BallSocket. */
public final class BallSocket implements IConstraintDescription {
    public static final int TYPE_ID = 22;
    static final int PRESTEP_STRIDE = 8;

    /** Offset from the center of body A to its attachment point, in A's local space. */
    public final Vector3 localOffsetA = new Vector3();
    /** Offset from the center of body B to its attachment point, in B's local space. */
    public final Vector3 localOffsetB = new Vector3();
    public final SpringSettings springSettings = new SpringSettings();

    public BallSocket() {
    }

    public BallSocket(Vector3 localOffsetA, Vector3 localOffsetB, SpringSettings springSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localOffsetB.set(localOffsetB);
        this.springSettings.set(springSettings);
    }

    @Override
    public int constraintTypeId() {
        return TYPE_ID;
    }

    @Override
    public TypeProcessor createTypeProcessor() {
        return new Processor();
    }

    @Override
    public void applyDescription(TypeBatch batch, int index) {
        Prestep.checkType(batch, TYPE_ID);
        int o = index * PRESTEP_STRIDE;
        o = Prestep.put(batch.prestep, o, localOffsetA);
        o = Prestep.put(batch.prestep, o, localOffsetB);
        Prestep.put(batch.prestep, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localOffsetA);
        Prestep.get(batch.prestep, o + 3, localOffsetB);
        Prestep.get(batch.prestep, o + 6, springSettings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 localOffset = new Vector3(), offsetA = new Vector3(), offsetB = new Vector3();
        private final Vector3 bias = new Vector3(), csi = new Vector3(), scratch = new Vector3();
        private final Symmetric3x3 effectiveMass = new Symmetric3x3(), scratchMatrix = new Symmetric3x3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 3);
        }

        private void offsets(float[] p, int pi, Quaternion orientationA, Quaternion orientationB) {
            Quaternion.transform(Prestep.get(p, pi, localOffset), orientationA, offsetA);
            Quaternion.transform(Prestep.get(p, pi + 3, localOffset), orientationB, offsetB);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            offsets(p, pi, poseA.orientation, poseB.orientation);
            ConstraintMath.ballSocketApplyImpulse(wsvA, wsvB, offsetA, offsetB, inertiaA, inertiaB, a[ai], a[ai + 1], a[ai + 2], scratch);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            offsets(p, pi, poseA.orientation, poseB.orientation);
            softness.spring(p[pi + 6], p[pi + 7], dt);
            ConstraintMath.ballSocketEffectiveMass(inertiaA, inertiaB, offsetA, offsetB, softness.effectiveMassCFMScale, scratchMatrix, effectiveMass);
            bias.sub(poseB.position, poseA.position).add(offsetB).sub(offsetA).scale(softness.positionErrorToVelocity);
            ConstraintMath.ballSocketSolve(wsvA, wsvB, offsetA, offsetB, bias, effectiveMass, softness.softnessImpulseScale, 0, false, a, ai, inertiaA, inertiaB, csi, scratch);
        }
    }
}
