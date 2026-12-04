package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Ball socket with speed and force limits. Port of BepuPhysics.Constraints.BallSocketServo. */
public final class BallSocketServo implements IConstraintDescription {
    public static final int TYPE_ID = 53;
    static final int PRESTEP_STRIDE = 11;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    public final SpringSettings springSettings = new SpringSettings();
    public final ServoSettings servoSettings = new ServoSettings();

    public BallSocketServo() {
    }

    public BallSocketServo(Vector3 localOffsetA, Vector3 localOffsetB, SpringSettings springSettings, ServoSettings servoSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localOffsetB.set(localOffsetB);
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
        o = Prestep.put(batch.prestep, o, localOffsetA);
        o = Prestep.put(batch.prestep, o, localOffsetB);
        o = Prestep.put(batch.prestep, o, springSettings);
        Prestep.put(batch.prestep, o, servoSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localOffsetA);
        Prestep.get(batch.prestep, o + 3, localOffsetB);
        Prestep.get(batch.prestep, o + 6, springSettings);
        Prestep.get(batch.prestep, o + 8, servoSettings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 localOffset = new Vector3(), offsetA = new Vector3(), offsetB = new Vector3();
        private final Vector3 bias = new Vector3(), csi = new Vector3(), scratch = new Vector3();
        private final Symmetric3x3 effectiveMass = new Symmetric3x3(), scratchMatrix = new Symmetric3x3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 3);
        }

        private void offsets(float[] p, int pi, Quaternion orientationA, Quaternion orientationB) {
            Quaternion.transform(Prestep.get(p, pi, localOffset), orientationA, offsetA);
            Quaternion.transform(Prestep.get(p, pi + 3, localOffset), orientationB, offsetB);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            offsets(p, pi, poseA.orientation, poseB.orientation);
            ConstraintMath.ballSocketApplyImpulse(wsvA, wsvB, offsetA, offsetB, inertiaA, inertiaB, a[ai], a[ai + 1], a[ai + 2], scratch);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            offsets(p, pi, poseA.orientation, poseB.orientation);
            softness.spring(p[pi + 6], p[pi + 7], dt);
            ConstraintMath.ballSocketEffectiveMass(inertiaA, inertiaB, offsetA, offsetB, softness.effectiveMassCFMScale, scratchMatrix, effectiveMass);
            bias.sub(poseB.position, poseA.position).add(offsetB).sub(offsetA);
            ConstraintMath.servoBiasVelocity(bias, softness.positionErrorToVelocity, p[pi + 8], p[pi + 9], inverseDt, bias);
            float maximumImpulse = p[pi + 10] * dt;
            ConstraintMath.ballSocketSolve(wsvA, wsvB, offsetA, offsetB, bias, effectiveMass, softness.softnessImpulseScale, maximumImpulse, true, a, ai, inertiaA, inertiaB, csi, scratch);
        }
    }
}
