package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.MathHelper;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Limits the angle between an axis attached to A and an axis attached to B (a cone limit).
 * Port of BepuPhysics.Constraints.SwingLimit.
 */
public final class SwingLimit implements IConstraintDescription {
    public static final int TYPE_ID = 25;
    static final int PRESTEP_STRIDE = 9;

    public final Vector3 axisLocalA = new Vector3();
    public final Vector3 axisLocalB = new Vector3();
    /** Minimum dot product between the world axes; cos(maximum swing angle). */
    public float minimumDot;
    public final SpringSettings springSettings = new SpringSettings();

    public SwingLimit() {
    }

    public SwingLimit(Vector3 axisLocalA, Vector3 axisLocalB, float maximumSwingAngle, SpringSettings springSettings) {
        this.axisLocalA.set(axisLocalA);
        this.axisLocalB.set(axisLocalB);
        setMaximumSwingAngle(maximumSwingAngle);
        this.springSettings.set(springSettings);
    }

    public float getMaximumSwingAngle() {
        return MathHelper.acos(minimumDot);
    }

    public void setMaximumSwingAngle(float angle) {
        minimumDot = (float) StrictMath.cos(angle);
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
        int o = Prestep.put(batch.prestep, index * PRESTEP_STRIDE, axisLocalA);
        o = Prestep.put(batch.prestep, o, axisLocalB);
        batch.prestep[o++] = minimumDot;
        Prestep.put(batch.prestep, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, axisLocalA);
        Prestep.get(batch.prestep, o + 3, axisLocalB);
        minimumDot = batch.prestep[o + 6];
        Prestep.get(batch.prestep, o + 7, springSettings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 local = new Vector3(), axisA = new Vector3(), axisB = new Vector3(), jacobianA = new Vector3();
        private final Vector3 impulseToVelocityA = new Vector3(), negatedImpulseToVelocityB = new Vector3(), difference = new Vector3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        private void compute(float[] p, int pi, RigidPose poseA, RigidPose poseB, BodyInertia inertiaA, BodyInertia inertiaB) {
            Quaternion.transform(Prestep.get(p, pi, local), poseA.orientation, axisA);
            Quaternion.transform(Prestep.get(p, pi + 3, local), poseB.orientation, axisB);
            jacobianA.cross(axisA, axisB);
            if (jacobianA.lengthSquared() < 1e-7f)
                Helpers.findPerpendicular(axisA, jacobianA);
            Symmetric3x3.transform(jacobianA, inertiaA.inverseInertiaTensor, impulseToVelocityA);
            Symmetric3x3.transform(jacobianA, inertiaB.inverseInertiaTensor, negatedImpulseToVelocityB);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            compute(p, pi, poseA, poseB, inertiaA, inertiaB);
            wsvA.angular.addScaled(impulseToVelocityA, a[ai]);
            wsvB.angular.addScaled(negatedImpulseToVelocityB, -a[ai]);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            compute(p, pi, poseA, poseB, inertiaA, inertiaB);
            softness.spring(p[pi + 7], p[pi + 8], dt);
            float effectiveMass = softness.effectiveMassCFMScale / (impulseToVelocityA.dot(jacobianA) + negatedImpulseToVelocityB.dot(jacobianA));
            float error = axisA.dot(axisB) - p[pi + 6];
            float bias = -Math.min(error * inverseDt, error * softness.positionErrorToVelocity);
            float csv = difference.sub(wsvA.angular, wsvB.angular).dot(jacobianA);
            float csi = effectiveMass * (bias - csv) - a[ai] * softness.softnessImpulseScale;
            csi = ConstraintMath.clampPositive(a, ai, csi);
            wsvA.angular.addScaled(impulseToVelocityA, csi);
            wsvB.angular.addScaled(negatedImpulseToVelocityB, -csi);
        }
    }
}
