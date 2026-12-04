package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.MathHelper;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Drives the twist angle between two bodies around their basis Z axes toward a target.
 * Port of BepuPhysics.Constraints.TwistServo.
 */
public final class TwistServo implements IConstraintDescription {
    public static final int TYPE_ID = 26;
    static final int PRESTEP_STRIDE = 14;

    /** Local basis of A; its Z axis is the twist axis and X is the zero-angle reference. */
    public final Quaternion localBasisA = Quaternion.identity();
    /** Local basis of B; its Z axis is the twist axis and X is the measured direction. */
    public final Quaternion localBasisB = Quaternion.identity();
    public float targetAngle;
    public final SpringSettings springSettings = new SpringSettings();
    public final ServoSettings servoSettings = new ServoSettings();

    public TwistServo() {
    }

    public TwistServo(Quaternion localBasisA, Quaternion localBasisB, float targetAngle, SpringSettings springSettings, ServoSettings servoSettings) {
        this.localBasisA.set(localBasisA);
        this.localBasisB.set(localBasisB);
        this.targetAngle = targetAngle;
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
        float[] p = batch.prestep;
        int o = Prestep.put(p, index * PRESTEP_STRIDE, localBasisA);
        o = Prestep.put(p, o, localBasisB);
        p[o++] = targetAngle;
        o = Prestep.put(p, o, springSettings);
        Prestep.put(p, o, servoSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        Prestep.get(p, o, localBasisA);
        Prestep.get(p, o + 4, localBasisB);
        targetAngle = p[o + 8];
        Prestep.get(p, o + 9, springSettings);
        Prestep.get(p, o + 11, servoSettings);
    }

    /** Twist jacobian and angle measurement shared by the twist servo and limit. Port of TwistServoFunctions. */
    static final class TwistJacobian {
        private final Quaternion local = new Quaternion(), basisQuaternionA = new Quaternion(), basisQuaternionB = new Quaternion(), aligning = new Quaternion();
        final Vector3 basisAX = new Vector3(), basisAY = new Vector3(), basisAZ = new Vector3(), basisBX = new Vector3(), basisBZ = new Vector3();
        final Vector3 jacobianA = new Vector3(), impulseToVelocityA = new Vector3(), negatedImpulseToVelocityB = new Vector3();
        private final Vector3 aligned = new Vector3(), netVelocity = new Vector3();

        /** Computes the bases and the twist jacobian; the first eight prestep floats must be the two local bases. */
        void compute(float[] p, int pi, RigidPose poseA, RigidPose poseB) {
            Quaternion.concatenate(Prestep.get(p, pi, local), poseA.orientation, basisQuaternionA);
            Quaternion.concatenate(Prestep.get(p, pi + 4, local), poseB.orientation, basisQuaternionB);
            Quaternion.transformUnitX(basisQuaternionB, basisBX);
            Quaternion.transformUnitZ(basisQuaternionB, basisBZ);
            Quaternion.transformUnitX(basisQuaternionA, basisAX);
            Quaternion.transformUnitY(basisQuaternionA, basisAY);
            Quaternion.transformUnitZ(basisQuaternionA, basisAZ);
            jacobianA.add(basisAZ, basisBZ);
            float length = jacobianA.length();
            if (length < 1e-10f)
                jacobianA.set(basisAZ);
            else
                jacobianA.scale(1f / length);
        }

        /** Current twist angle of B relative to A. */
        float currentAngle() {
            Quaternion.getQuaternionBetweenNormalizedVectors(basisBZ, basisAZ, aligning);
            Quaternion.transform(basisBX, aligning, aligned);
            float x = aligned.dot(basisAX);
            float y = aligned.dot(basisAY);
            float absAngle = MathHelper.acos(x);
            return y < 0 ? -absAngle : absAngle;
        }

        /** Returns the unsoftened inverse effective mass. */
        float computeContributions(BodyInertia inertiaA, BodyInertia inertiaB) {
            Symmetric3x3.transform(jacobianA, inertiaA.inverseInertiaTensor, impulseToVelocityA);
            Symmetric3x3.transform(jacobianA, inertiaB.inverseInertiaTensor, negatedImpulseToVelocityB);
            return impulseToVelocityA.dot(jacobianA) + negatedImpulseToVelocityB.dot(jacobianA);
        }

        float velocity(BodyVelocity a, BodyVelocity b) {
            return netVelocity.sub(a.angular, b.angular).dot(jacobianA);
        }

        void apply(float csi, BodyVelocity a, BodyVelocity b) {
            a.angular.addScaled(impulseToVelocityA, csi);
            b.angular.addScaled(negatedImpulseToVelocityB, -csi);
        }
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final TwistJacobian j = new TwistJacobian();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            j.compute(p, pi, poseA, poseB);
            j.computeContributions(inertiaA, inertiaB);
            j.apply(a[ai], wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            j.compute(p, pi, poseA, poseB);
            float inverseEffectiveMass = j.computeContributions(inertiaA, inertiaB);
            softness.spring(p[pi + 9], p[pi + 10], dt);
            float effectiveMass = softness.effectiveMassCFMScale / inverseEffectiveMass;
            float error = MathHelper.getSignedAngleDifference(p[pi + 8], j.currentAngle());
            float bias = ConstraintMath.servoBiasVelocity(error, softness.positionErrorToVelocity, p[pi + 11], p[pi + 12], inverseDt);
            float maximumImpulse = p[pi + 13] * dt;
            float csi = bias * effectiveMass - a[ai] * softness.softnessImpulseScale - j.velocity(wsvA, wsvB) * effectiveMass;
            csi = ConstraintMath.clampImpulse(maximumImpulse, a, ai, csi);
            j.apply(csi, wsvA, wsvB);
        }
    }
}
