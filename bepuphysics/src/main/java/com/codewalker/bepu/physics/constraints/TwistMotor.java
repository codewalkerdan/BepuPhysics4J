package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.MathHelper;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Drives the relative twist velocity of two bodies around the average of their axes toward a target.
 * Port of BepuPhysics.Constraints.TwistMotor.
 */
public final class TwistMotor implements IConstraintDescription {
    public static final int TYPE_ID = 28;
    static final int PRESTEP_STRIDE = 9;

    public final Vector3 localAxisA = new Vector3();
    public final Vector3 localAxisB = new Vector3();
    /** Target of dot(angularVelocityA - angularVelocityB, twistAxis). */
    public float targetVelocity;
    public final MotorSettings settings = new MotorSettings();

    public TwistMotor() {
    }

    public TwistMotor(Vector3 localAxisA, Vector3 localAxisB, float targetVelocity, MotorSettings settings) {
        this.localAxisA.set(localAxisA);
        this.localAxisB.set(localAxisB);
        this.targetVelocity = targetVelocity;
        this.settings.set(settings);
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
        int o = Prestep.put(p, index * PRESTEP_STRIDE, localAxisA);
        o = Prestep.put(p, o, localAxisB);
        p[o++] = targetVelocity;
        Prestep.put(p, o, settings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        Prestep.get(p, o, localAxisA);
        Prestep.get(p, o + 3, localAxisB);
        targetVelocity = p[o + 6];
        Prestep.get(p, o + 7, settings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 local = new Vector3(), axisA = new Vector3(), axisB = new Vector3(), jacobianA = new Vector3();
        private final Vector3 impulseToVelocityA = new Vector3(), negatedImpulseToVelocityB = new Vector3(), netVelocity = new Vector3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        private float compute(float[] p, int pi, RigidPose poseA, RigidPose poseB, BodyInertia inertiaA, BodyInertia inertiaB) {
            Quaternion.transform(Prestep.get(p, pi, local), poseA.orientation, axisA);
            Quaternion.transform(Prestep.get(p, pi + 3, local), poseB.orientation, axisB);
            jacobianA.add(axisA, axisB);
            float length = jacobianA.length();
            if (length < 1e-10f)
                jacobianA.set(axisA);
            else
                jacobianA.scale(1f / length);
            Symmetric3x3.transform(jacobianA, inertiaA.inverseInertiaTensor, impulseToVelocityA);
            Symmetric3x3.transform(jacobianA, inertiaB.inverseInertiaTensor, negatedImpulseToVelocityB);
            return impulseToVelocityA.dot(jacobianA) + negatedImpulseToVelocityB.dot(jacobianA);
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
            float inverseEffectiveMass = compute(p, pi, poseA, poseB, inertiaA, inertiaB);
            softness.motor(p[pi + 7], p[pi + 8], dt);
            float effectiveMass = softness.effectiveMassCFMScale / inverseEffectiveMass;
            float csv = netVelocity.sub(wsvA.angular, wsvB.angular).dot(jacobianA);
            float csi = p[pi + 6] * effectiveMass - a[ai] * softness.softnessImpulseScale - csv * effectiveMass;
            csi = ConstraintMath.clampImpulse(softness.maximumImpulse, a, ai, csi);
            wsvA.angular.addScaled(impulseToVelocityA, csi);
            wsvB.angular.addScaled(negatedImpulseToVelocityB, -csi);
        }
    }
}
