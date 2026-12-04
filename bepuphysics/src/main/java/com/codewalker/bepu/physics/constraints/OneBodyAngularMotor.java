package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Drives a body's world angular velocity toward a target. Port of BepuPhysics.Constraints.OneBodyAngularMotor. */
public final class OneBodyAngularMotor implements IConstraintDescription {
    public static final int TYPE_ID = 43;
    static final int PRESTEP_STRIDE = 5;

    public final Vector3 targetVelocity = new Vector3();
    public final MotorSettings settings = new MotorSettings();

    public OneBodyAngularMotor() {
    }

    public OneBodyAngularMotor(Vector3 targetVelocity, MotorSettings settings) {
        this.targetVelocity.set(targetVelocity);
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
        o = Prestep.put(batch.prestep, o, targetVelocity);
        Prestep.put(batch.prestep, o, settings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, targetVelocity);
        Prestep.get(batch.prestep, o + 3, settings);
    }

    public static final class Processor extends OneBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 csi = new Vector3();
        private final Symmetric3x3 effectiveMass = new Symmetric3x3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 3);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose pose, BodyInertia inertia, BodyVelocity wsv) {
            csi.set(a[ai], a[ai + 1], a[ai + 2]);
            ConstraintMath.addTransformed(wsv.angular, csi, 1, inertia.inverseInertiaTensor);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose pose, BodyInertia inertia, float dt, float inverseDt, BodyVelocity wsv) {
            softness.motor(p[pi + 3], p[pi + 4], dt);
            Symmetric3x3.invert(inertia.inverseInertiaTensor, effectiveMass);
            Prestep.get(p, pi, csi).sub(wsv.angular);
            Symmetric3x3.transform(csi, effectiveMass, csi);
            csi.scale(softness.effectiveMassCFMScale).add(-a[ai] * softness.softnessImpulseScale, -a[ai + 1] * softness.softnessImpulseScale, -a[ai + 2] * softness.softnessImpulseScale);
            ConstraintMath.clampImpulse(softness.maximumImpulse, a, ai, csi);
            ConstraintMath.addTransformed(wsv.angular, csi, 1, inertia.inverseInertiaTensor);
        }
    }
}
