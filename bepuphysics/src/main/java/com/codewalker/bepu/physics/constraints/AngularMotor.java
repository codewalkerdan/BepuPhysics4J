package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Drives the relative angular velocity of two bodies toward a target. Port of BepuPhysics.Constraints.AngularMotor. */
public final class AngularMotor implements IConstraintDescription {
    public static final int TYPE_ID = 30;
    static final int PRESTEP_STRIDE = 5;

    /** Target angular velocity of A relative to B (wA - wB), in A's local space. */
    public final Vector3 targetVelocityLocalA = new Vector3();
    public final MotorSettings settings = new MotorSettings();

    public AngularMotor() {
    }

    public AngularMotor(Vector3 targetVelocityLocalA, MotorSettings settings) {
        this.targetVelocityLocalA.set(targetVelocityLocalA);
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
        int o = index * PRESTEP_STRIDE;
        o = Prestep.put(batch.prestep, o, targetVelocityLocalA);
        Prestep.put(batch.prestep, o, settings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, targetVelocityLocalA);
        Prestep.get(batch.prestep, o + 3, settings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 local = new Vector3(), csi = new Vector3();
        private final Symmetric3x3 effectiveMass = new Symmetric3x3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 3);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            AngularServo.applyImpulse(wsvA, wsvB, inertiaA, inertiaB, csi.set(a[ai], a[ai + 1], a[ai + 2]));
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            softness.motor(p[pi + 3], p[pi + 4], dt);
            AngularServo.angularEffectiveMass(inertiaA, inertiaB, effectiveMass);
            Quaternion.transform(Prestep.get(p, pi, local), poseA.orientation, csi);
            csi.sub(wsvA.angular).add(wsvB.angular);
            Symmetric3x3.transform(csi, effectiveMass, csi);
            csi.scale(softness.effectiveMassCFMScale).add(-a[ai] * softness.softnessImpulseScale, -a[ai + 1] * softness.softnessImpulseScale, -a[ai + 2] * softness.softnessImpulseScale);
            ConstraintMath.clampImpulse(softness.maximumImpulse, a, ai, csi);
            AngularServo.applyImpulse(wsvA, wsvB, inertiaA, inertiaB, csi);
        }
    }
}
