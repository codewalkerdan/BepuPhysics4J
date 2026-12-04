package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.MathHelper;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Keeps the twist angle between two bodies around their basis Z axes within a range.
 * Port of BepuPhysics.Constraints.TwistLimit.
 */
public final class TwistLimit implements IConstraintDescription {
    public static final int TYPE_ID = 27;
    static final int PRESTEP_STRIDE = 12;

    public final Quaternion localBasisA = Quaternion.identity();
    public final Quaternion localBasisB = Quaternion.identity();
    public float minimumAngle;
    public float maximumAngle;
    public final SpringSettings springSettings = new SpringSettings();

    public TwistLimit() {
    }

    public TwistLimit(Quaternion localBasisA, Quaternion localBasisB, float minimumAngle, float maximumAngle, SpringSettings springSettings) {
        this.localBasisA.set(localBasisA);
        this.localBasisB.set(localBasisB);
        this.minimumAngle = minimumAngle;
        this.maximumAngle = maximumAngle;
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
        int o = Prestep.put(p, index * PRESTEP_STRIDE, localBasisA);
        o = Prestep.put(p, o, localBasisB);
        p[o++] = minimumAngle;
        p[o++] = maximumAngle;
        Prestep.put(p, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        Prestep.get(p, o, localBasisA);
        Prestep.get(p, o + 4, localBasisB);
        minimumAngle = p[o + 8];
        maximumAngle = p[o + 9];
        Prestep.get(p, o + 10, springSettings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final TwistServo.TwistJacobian j = new TwistServo.TwistJacobian();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();
        private float error;

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        private void compute(float[] p, int pi, RigidPose poseA, RigidPose poseB) {
            j.compute(p, pi, poseA, poseB);
            float angle = j.currentAngle();
            float minError = MathHelper.getSignedAngleDifference(p[pi + 8], angle);
            float maxError = MathHelper.getSignedAngleDifference(p[pi + 9], angle);
            boolean useMin = Math.abs(minError) < Math.abs(maxError);
            error = useMin ? -minError : maxError;
            if (useMin)
                j.jacobianA.negate();
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            compute(p, pi, poseA, poseB);
            j.computeContributions(inertiaA, inertiaB);
            j.apply(a[ai], wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            compute(p, pi, poseA, poseB);
            float inverseEffectiveMass = j.computeContributions(inertiaA, inertiaB);
            softness.spring(p[pi + 10], p[pi + 11], dt);
            float effectiveMass = softness.effectiveMassCFMScale / inverseEffectiveMass;
            float bias = error < 0 ? error * inverseDt : error * softness.positionErrorToVelocity;
            float csi = bias * effectiveMass - a[ai] * softness.softnessImpulseScale - j.velocity(wsvA, wsvB) * effectiveMass;
            csi = ConstraintMath.clampPositive(a, ai, csi);
            j.apply(csi, wsvA, wsvB);
        }
    }
}
