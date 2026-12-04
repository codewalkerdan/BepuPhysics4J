package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Drives the relative velocity of B's anchor along an axis attached to A toward a target (a prismatic motor).
 * Port of BepuPhysics.Constraints.LinearAxisMotor.
 */
public final class LinearAxisMotor implements IConstraintDescription {
    public static final int TYPE_ID = 39;
    static final int PRESTEP_STRIDE = 12;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    public final Vector3 localAxis = new Vector3();
    /** Target velocity of B's anchor along the axis, relative to A. */
    public float targetVelocity;
    public final MotorSettings settings = new MotorSettings();

    public LinearAxisMotor() {
    }

    public LinearAxisMotor(Vector3 localOffsetA, Vector3 localOffsetB, Vector3 localAxis, float targetVelocity, MotorSettings settings) {
        this.localOffsetA.set(localOffsetA);
        this.localOffsetB.set(localOffsetB);
        this.localAxis.set(localAxis);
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
        int o = index * PRESTEP_STRIDE;
        o = Prestep.put(p, o, localOffsetA);
        o = Prestep.put(p, o, localOffsetB);
        o = Prestep.put(p, o, localAxis);
        p[o++] = targetVelocity;
        Prestep.put(p, o, settings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        Prestep.get(p, o, localOffsetA);
        Prestep.get(p, o + 3, localOffsetB);
        Prestep.get(p, o + 6, localAxis);
        targetVelocity = p[o + 9];
        Prestep.get(p, o + 10, settings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final LinearAxisServo.AxisJacobian j = new LinearAxisServo.AxisJacobian();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            j.computeAnchors(p, pi, poseA, poseB);
            j.computeAngular(inertiaA, inertiaB);
            j.apply(a[ai], inertiaA, inertiaB, wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            j.computeAnchors(p, pi, poseA, poseB);
            j.computeAngular(inertiaA, inertiaB);
            softness.motor(p[pi + 10], p[pi + 11], dt);
            float effectiveMass = j.effectiveMass(softness.effectiveMassCFMScale, inertiaA, inertiaB);
            float csi = effectiveMass * (-p[pi + 9] - j.velocity(wsvA, wsvB)) - a[ai] * softness.softnessImpulseScale;
            csi = ConstraintMath.clampImpulse(softness.maximumImpulse, a, ai, csi);
            j.apply(csi, inertiaA, inertiaB, wsvA, wsvB);
        }
    }
}
