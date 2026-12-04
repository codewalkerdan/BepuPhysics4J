package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Drives the relative orientation of two bodies toward a target. Port of BepuPhysics.Constraints.AngularServo. */
public final class AngularServo implements IConstraintDescription {
    public static final int TYPE_ID = 29;
    static final int PRESTEP_STRIDE = 9;

    /** Target rotation of B relative to A, in A's local space: target orientation of B = targetRelativeRotationLocalA * orientationA. */
    public final Quaternion targetRelativeRotationLocalA = Quaternion.identity();
    public final SpringSettings springSettings = new SpringSettings();
    public final ServoSettings servoSettings = new ServoSettings();

    public AngularServo() {
    }

    public AngularServo(Quaternion targetRelativeRotationLocalA, SpringSettings springSettings, ServoSettings servoSettings) {
        this.targetRelativeRotationLocalA.set(targetRelativeRotationLocalA);
        this.springSettings.set(springSettings);
        this.servoSettings.set(servoSettings);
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
        o = Prestep.put(batch.prestep, o, targetRelativeRotationLocalA);
        o = Prestep.put(batch.prestep, o, springSettings);
        Prestep.put(batch.prestep, o, servoSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, targetRelativeRotationLocalA);
        Prestep.get(batch.prestep, o + 4, springSettings);
        Prestep.get(batch.prestep, o + 6, servoSettings);
    }

    /** Port of AngularServoFunctions.ApplyImpulse. */
    static void applyImpulse(BodyVelocity a, BodyVelocity b, BodyInertia inertiaA, BodyInertia inertiaB, Vector3 csi) {
        ConstraintMath.addTransformed(a.angular, csi, 1, inertiaA.inverseInertiaTensor);
        ConstraintMath.addTransformed(b.angular, csi, -1, inertiaB.inverseInertiaTensor);
    }

    /** Unsoftened effective mass of a 3 DOF angular constraint: (I_A^-1 + I_B^-1)^-1. */
    static Symmetric3x3 angularEffectiveMass(BodyInertia inertiaA, BodyInertia inertiaB, Symmetric3x3 result) {
        Symmetric3x3.add(inertiaA.inverseInertiaTensor, inertiaB.inverseInertiaTensor, result);
        return Symmetric3x3.invert(result, result);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Quaternion target = new Quaternion(), targetOrientationB = new Quaternion(), inverseTarget = new Quaternion(), error = new Quaternion();
        private final Vector3 axis = new Vector3(), csi = new Vector3();
        private final Symmetric3x3 effectiveMass = new Symmetric3x3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 3);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            applyImpulse(wsvA, wsvB, inertiaA, inertiaB, csi.set(a[ai], a[ai + 1], a[ai + 2]));
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            Quaternion.concatenate(Prestep.get(p, pi, target), poseA.orientation, targetOrientationB);
            Quaternion.conjugate(targetOrientationB, inverseTarget);
            Quaternion.concatenate(inverseTarget, poseB.orientation, error);
            float errorLength = Quaternion.getAxisAngleFromQuaternionWide(error, axis);
            softness.spring(p[pi + 4], p[pi + 5], dt);
            angularEffectiveMass(inertiaA, inertiaB, effectiveMass);
            ConstraintMath.servoBiasVelocity(axis, errorLength, softness.positionErrorToVelocity, p[pi + 6], p[pi + 7], inverseDt, csi);
            float maximumImpulse = p[pi + 8] * dt;
            csi.sub(wsvA.angular).add(wsvB.angular);
            Symmetric3x3.transform(csi, effectiveMass, csi);
            csi.scale(softness.effectiveMassCFMScale).add(-a[ai] * softness.softnessImpulseScale, -a[ai + 1] * softness.softnessImpulseScale, -a[ai + 2] * softness.softnessImpulseScale);
            ConstraintMath.clampImpulse(maximumImpulse, a, ai, csi);
            applyImpulse(wsvA, wsvB, inertiaA, inertiaB, csi);
        }
    }
}
