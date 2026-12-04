package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Pulls a body's orientation toward a world space target orientation. Port of BepuPhysics.Constraints.OneBodyAngularServo. */
public final class OneBodyAngularServo implements IConstraintDescription {
    public static final int TYPE_ID = 42;
    static final int PRESTEP_STRIDE = 9;

    public final Quaternion targetOrientation = Quaternion.identity();
    public final SpringSettings springSettings = new SpringSettings();
    public final ServoSettings servoSettings = new ServoSettings();

    public OneBodyAngularServo() {
    }

    public OneBodyAngularServo(Quaternion targetOrientation, SpringSettings springSettings, ServoSettings servoSettings) {
        this.targetOrientation.set(targetOrientation);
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
        o = Prestep.put(batch.prestep, o, targetOrientation);
        o = Prestep.put(batch.prestep, o, springSettings);
        Prestep.put(batch.prestep, o, servoSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, targetOrientation);
        Prestep.get(batch.prestep, o + 4, springSettings);
        Prestep.get(batch.prestep, o + 6, servoSettings);
    }

    public static final class Processor extends OneBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Quaternion target = new Quaternion(), inverse = new Quaternion(), error = new Quaternion();
        private final Vector3 axis = new Vector3(), csi = new Vector3();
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
            Quaternion.conjugate(pose.orientation, inverse);
            Quaternion.concatenate(inverse, Prestep.get(p, pi, target), error);
            float errorLength = Quaternion.getAxisAngleFromQuaternionWide(error, axis);
            softness.spring(p[pi + 4], p[pi + 5], dt);
            Symmetric3x3.invert(inertia.inverseInertiaTensor, effectiveMass);
            ConstraintMath.servoBiasVelocity(axis, errorLength, softness.positionErrorToVelocity, p[pi + 6], p[pi + 7], inverseDt, csi);
            float maximumImpulse = p[pi + 8] * dt;
            csi.sub(wsv.angular);
            Symmetric3x3.transform(csi, effectiveMass, csi);
            csi.scale(softness.effectiveMassCFMScale).add(-a[ai] * softness.softnessImpulseScale, -a[ai + 1] * softness.softnessImpulseScale, -a[ai + 2] * softness.softnessImpulseScale);
            ConstraintMath.clampImpulse(maximumImpulse, a, ai, csi);
            ConstraintMath.addTransformed(wsv.angular, csi, 1, inertia.inverseInertiaTensor);
        }
    }
}
