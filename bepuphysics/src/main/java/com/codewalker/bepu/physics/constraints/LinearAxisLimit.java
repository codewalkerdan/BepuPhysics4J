package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Keeps the offset of B's anchor along an axis attached to A within a range (a prismatic limit).
 * Port of BepuPhysics.Constraints.LinearAxisLimit.
 */
public final class LinearAxisLimit implements IConstraintDescription {
    public static final int TYPE_ID = 40;
    static final int PRESTEP_STRIDE = 13;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    public final Vector3 localAxis = new Vector3();
    public float minimumOffset;
    public float maximumOffset;
    public final SpringSettings springSettings = new SpringSettings();

    public LinearAxisLimit() {
    }

    public LinearAxisLimit(Vector3 localOffsetA, Vector3 localOffsetB, Vector3 localAxis, float minimumOffset, float maximumOffset, SpringSettings springSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localOffsetB.set(localOffsetB);
        this.localAxis.set(localAxis);
        this.minimumOffset = minimumOffset;
        this.maximumOffset = maximumOffset;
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
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        o = Prestep.put(p, o, localOffsetA);
        o = Prestep.put(p, o, localOffsetB);
        o = Prestep.put(p, o, localAxis);
        p[o++] = minimumOffset;
        p[o++] = maximumOffset;
        Prestep.put(p, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        Prestep.get(p, o, localOffsetA);
        Prestep.get(p, o + 3, localOffsetB);
        Prestep.get(p, o + 6, localAxis);
        minimumOffset = p[o + 9];
        maximumOffset = p[o + 10];
        Prestep.get(p, o + 11, springSettings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final LinearAxisServo.AxisJacobian j = new LinearAxisServo.AxisJacobian();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();
        private float error;

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        private void compute(float[] p, int pi, RigidPose poseA, RigidPose poseB, BodyInertia inertiaA, BodyInertia inertiaB) {
            j.computeAnchors(p, pi, poseA, poseB);
            float minimumError = p[pi + 9] - j.planeNormalDot;
            float maximumError = j.planeNormalDot - p[pi + 10];
            boolean useMinimum = Math.abs(minimumError) < Math.abs(maximumError);
            error = useMinimum ? minimumError : maximumError;
            if (useMinimum)
                j.normal.negate();
            // As in bepu, the closest point on the plane uses the (possibly flipped) normal with the unflipped offset.
            j.computeAngular(inertiaA, inertiaB);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            compute(p, pi, poseA, poseB, inertiaA, inertiaB);
            j.apply(a[ai], inertiaA, inertiaB, wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            compute(p, pi, poseA, poseB, inertiaA, inertiaB);
            softness.spring(p[pi + 11], p[pi + 12], dt);
            float effectiveMass = j.effectiveMass(softness.effectiveMassCFMScale, inertiaA, inertiaB);
            float bias = ConstraintMath.inequalityBiasVelocity(error, softness.positionErrorToVelocity, inverseDt);
            float csi = effectiveMass * (bias - j.velocity(wsvA, wsvB)) - a[ai] * softness.softnessImpulseScale;
            csi = ConstraintMath.clampPositive(a, ai, csi);
            j.apply(csi, inertiaA, inertiaB, wsvA, wsvB);
        }
    }
}
