package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Vector3;

/** Keeps the distance between anchors on two bodies within a range. Port of BepuPhysics.Constraints.DistanceLimit. */
public final class DistanceLimit implements IConstraintDescription {
    public static final int TYPE_ID = 34;
    static final int PRESTEP_STRIDE = 10;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    public float minimumDistance;
    public float maximumDistance;
    public final SpringSettings springSettings = new SpringSettings();

    public DistanceLimit() {
    }

    public DistanceLimit(Vector3 localOffsetA, Vector3 localOffsetB, float minimumDistance, float maximumDistance, SpringSettings springSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localOffsetB.set(localOffsetB);
        this.minimumDistance = minimumDistance;
        this.maximumDistance = maximumDistance;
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
        p[o++] = minimumDistance;
        p[o++] = maximumDistance;
        Prestep.put(p, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        Prestep.get(p, o, localOffsetA);
        Prestep.get(p, o + 3, localOffsetB);
        minimumDistance = p[o + 6];
        maximumDistance = p[o + 7];
        Prestep.get(p, o + 8, springSettings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final DistanceServo.AnchorJacobian j = new DistanceServo.AnchorJacobian();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();
        private boolean useMinimum;

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        private void compute(float[] p, int pi, RigidPose poseA, RigidPose poseB, BodyInertia inertiaA, BodyInertia inertiaB) {
            j.computeOffsets(p, pi, poseA, poseB);
            useMinimum = Math.abs(j.distance - p[pi + 6]) < Math.abs(j.distance - p[pi + 7]);
            j.finish((useMinimum ? -1f : 1f) / j.distance, inertiaA, inertiaB);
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
            float csv = j.velocity(wsvA, wsvB);
            softness.spring(p[pi + 8], p[pi + 9], dt);
            float effectiveMass = softness.effectiveMassCFMScale / j.inverseEffectiveMass(inertiaA, inertiaB);
            float error = useMinimum ? p[pi + 6] - j.distance : j.distance - p[pi + 7];
            float bias = ConstraintMath.inequalityBiasVelocity(error, softness.positionErrorToVelocity, inverseDt);
            float csi = -a[ai] * softness.softnessImpulseScale - effectiveMass * (csv - bias);
            csi = ConstraintMath.clampPositive(a, ai, csi);
            j.apply(csi, inertiaA, inertiaB, wsvA, wsvB);
        }
    }
}
