package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.MathHelper;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Couples the angular velocity of B around an axis attached to A to A's angular velocity around the same axis:
 * dot(wB, axis) = velocityScale * dot(wA, axis). Port of BepuPhysics.Constraints.AngularAxisGearMotor.
 * <p>
 * Deviation from bepu: bepu's solve applies the accumulated impulse instead of the corrective impulse; this port applies
 * the corrective impulse, as every other constraint does.
 */
public final class AngularAxisGearMotor implements IConstraintDescription {
    public static final int TYPE_ID = 54;
    static final int PRESTEP_STRIDE = 6;

    public final Vector3 localAxisA = new Vector3();
    /** Scale applied to A's velocity around the axis to get B's target velocity. */
    public float velocityScale;
    public final MotorSettings settings = new MotorSettings();

    public AngularAxisGearMotor() {
    }

    public AngularAxisGearMotor(Vector3 localAxisA, float velocityScale, MotorSettings settings) {
        this.localAxisA.set(localAxisA);
        this.velocityScale = velocityScale;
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
        int o = Prestep.put(batch.prestep, index * PRESTEP_STRIDE, localAxisA);
        batch.prestep[o++] = velocityScale;
        Prestep.put(batch.prestep, o, settings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localAxisA);
        velocityScale = batch.prestep[o + 3];
        Prestep.get(batch.prestep, o + 4, settings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 local = new Vector3(), axis = new Vector3(), jA = new Vector3(), impulseToVelocityA = new Vector3(), negatedImpulseToVelocityB = new Vector3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        private void compute(float[] p, int pi, RigidPose poseA, BodyInertia inertiaA, BodyInertia inertiaB) {
            Quaternion.transform(Prestep.get(p, pi, local), poseA.orientation, axis);
            jA.scale(axis, p[pi + 3]);
            Symmetric3x3.transform(jA, inertiaA.inverseInertiaTensor, impulseToVelocityA);
            Symmetric3x3.transform(axis, inertiaB.inverseInertiaTensor, negatedImpulseToVelocityB);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            compute(p, pi, poseA, inertiaA, inertiaB);
            wsvA.angular.addScaled(impulseToVelocityA, a[ai]);
            wsvB.angular.addScaled(negatedImpulseToVelocityB, -a[ai]);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            compute(p, pi, poseA, inertiaA, inertiaB);
            softness.motor(p[pi + 4], p[pi + 5], dt);
            float effectiveMass = softness.effectiveMassCFMScale / (jA.dot(impulseToVelocityA) + axis.dot(negatedImpulseToVelocityB));
            float csi = (wsvB.angular.dot(axis) - wsvA.angular.dot(jA)) * effectiveMass - a[ai] * softness.softnessImpulseScale;
            csi = ConstraintMath.clampImpulse(softness.maximumImpulse, a, ai, csi);
            wsvA.angular.addScaled(impulseToVelocityA, csi);
            wsvB.angular.addScaled(negatedImpulseToVelocityB, -csi);
        }
    }
}
