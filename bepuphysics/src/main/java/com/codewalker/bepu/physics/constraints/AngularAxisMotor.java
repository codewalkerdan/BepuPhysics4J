package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.MathHelper;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Drives the relative angular velocity of two bodies along an axis attached to A toward a target.
 * Port of BepuPhysics.Constraints.AngularAxisMotor.
 */
public final class AngularAxisMotor implements IConstraintDescription {
    public static final int TYPE_ID = 41;
    static final int PRESTEP_STRIDE = 6;

    public final Vector3 localAxisA = new Vector3();
    /** Target of dot(angularVelocityA - angularVelocityB, axis); with A static, B spins at -targetVelocity. */
    public float targetVelocity;
    public final MotorSettings settings = new MotorSettings();

    public AngularAxisMotor() {
    }

    public AngularAxisMotor(Vector3 localAxisA, float targetVelocity, MotorSettings settings) {
        this.localAxisA.set(localAxisA);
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
        int o = Prestep.put(batch.prestep, index * PRESTEP_STRIDE, localAxisA);
        batch.prestep[o++] = targetVelocity;
        Prestep.put(batch.prestep, o, settings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localAxisA);
        targetVelocity = batch.prestep[o + 3];
        Prestep.get(batch.prestep, o + 4, settings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 local = new Vector3(), axis = new Vector3(), jIA = new Vector3(), jIB = new Vector3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        private void compute(float[] p, int pi, RigidPose poseA, BodyInertia inertiaA, BodyInertia inertiaB) {
            Quaternion.transform(Prestep.get(p, pi, local), poseA.orientation, axis);
            Symmetric3x3.transform(axis, inertiaA.inverseInertiaTensor, jIA);
            Symmetric3x3.transform(axis, inertiaB.inverseInertiaTensor, jIB);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            compute(p, pi, poseA, inertiaA, inertiaB);
            wsvA.angular.addScaled(jIA, a[ai]);
            wsvB.angular.addScaled(jIB, -a[ai]);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            compute(p, pi, poseA, inertiaA, inertiaB);
            softness.motor(p[pi + 4], p[pi + 5], dt);
            float csi = (p[pi + 3] + wsvB.angular.dot(axis) - wsvA.angular.dot(axis)) * softness.effectiveMassCFMScale / (axis.dot(jIA) + axis.dot(jIB))
                    - a[ai] * softness.softnessImpulseScale;
            csi = ConstraintMath.clampImpulse(softness.maximumImpulse, a, ai, csi);
            wsvA.angular.addScaled(jIA, csi);
            wsvB.angular.addScaled(jIB, -csi);
        }
    }
}
