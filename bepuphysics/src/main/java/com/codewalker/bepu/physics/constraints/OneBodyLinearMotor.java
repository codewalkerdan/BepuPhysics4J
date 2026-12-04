package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Drives the world velocity of a point on a body toward a target. Port of BepuPhysics.Constraints.OneBodyLinearMotor. */
public final class OneBodyLinearMotor implements IConstraintDescription {
    public static final int TYPE_ID = 45;
    static final int PRESTEP_STRIDE = 8;

    public final Vector3 localOffset = new Vector3();
    public final Vector3 targetVelocity = new Vector3();
    public final MotorSettings settings = new MotorSettings();

    public OneBodyLinearMotor() {
    }

    public OneBodyLinearMotor(Vector3 localOffset, Vector3 targetVelocity, MotorSettings settings) {
        this.localOffset.set(localOffset);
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
        o = Prestep.put(batch.prestep, o, localOffset);
        o = Prestep.put(batch.prestep, o, targetVelocity);
        Prestep.put(batch.prestep, o, settings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localOffset);
        Prestep.get(batch.prestep, o + 3, targetVelocity);
        Prestep.get(batch.prestep, o + 6, settings);
    }

    public static final class Processor extends OneBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 local = new Vector3(), offset = new Vector3();
        private final Vector3 csv = new Vector3(), csi = new Vector3(), scratch = new Vector3();
        private final Symmetric3x3 effectiveMass = new Symmetric3x3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 3);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose pose, BodyInertia inertia, BodyVelocity wsv) {
            Quaternion.transform(Prestep.get(p, pi, local), pose.orientation, offset);
            OneBodyLinearServo.applyImpulse(offset, inertia, wsv, a[ai], a[ai + 1], a[ai + 2], scratch);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose pose, BodyInertia inertia, float dt, float inverseDt, BodyVelocity wsv) {
            Quaternion.transform(Prestep.get(p, pi, local), pose.orientation, offset);
            softness.motor(p[pi + 6], p[pi + 7], dt);
            Prestep.get(p, pi + 3, csv).sub(scratch.cross(wsv.angular, offset)).sub(wsv.linear);
            OneBodyLinearServo.pointEffectiveMass(offset, inertia, effectiveMass);
            Symmetric3x3.transform(csv, effectiveMass, csi);
            csi.scale(softness.effectiveMassCFMScale).add(-a[ai] * softness.softnessImpulseScale, -a[ai + 1] * softness.softnessImpulseScale, -a[ai + 2] * softness.softnessImpulseScale);
            ConstraintMath.clampImpulse(softness.maximumImpulse, a, ai, csi);
            OneBodyLinearServo.applyImpulse(offset, inertia, wsv, csi.x, csi.y, csi.z, scratch);
        }
    }
}
