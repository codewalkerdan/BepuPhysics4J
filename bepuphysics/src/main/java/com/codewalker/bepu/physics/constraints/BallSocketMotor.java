package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Drives the relative linear velocity of an anchor on body B relative to body A toward a target.
 * Port of BepuPhysics.Constraints.BallSocketMotor.
 */
public final class BallSocketMotor implements IConstraintDescription {
    public static final int TYPE_ID = 52;
    static final int PRESTEP_STRIDE = 8;

    /** Offset from body B's center to the driven point, in B's local space. */
    public final Vector3 localOffsetB = new Vector3();
    /** Target velocity of B's anchor relative to A, in A's local space. */
    public final Vector3 targetVelocityLocalA = new Vector3();
    public final MotorSettings settings = new MotorSettings();

    public BallSocketMotor() {
    }

    public BallSocketMotor(Vector3 localOffsetB, Vector3 targetVelocityLocalA, MotorSettings settings) {
        this.localOffsetB.set(localOffsetB);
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
        o = Prestep.put(batch.prestep, o, localOffsetB);
        o = Prestep.put(batch.prestep, o, targetVelocityLocalA);
        Prestep.put(batch.prestep, o, settings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localOffsetB);
        Prestep.get(batch.prestep, o + 3, targetVelocityLocalA);
        Prestep.get(batch.prestep, o + 6, settings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 local = new Vector3(), offsetA = new Vector3(), offsetB = new Vector3();
        private final Vector3 bias = new Vector3(), csi = new Vector3(), scratch = new Vector3();
        private final Symmetric3x3 effectiveMass = new Symmetric3x3(), scratchMatrix = new Symmetric3x3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 3);
        }

        private void offsets(float[] p, int pi, RigidPose poseA, RigidPose poseB) {
            Quaternion.transform(Prestep.get(p, pi, local), poseB.orientation, offsetB);
            offsetA.sub(poseB.position, poseA.position).add(offsetB);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            offsets(p, pi, poseA, poseB);
            ConstraintMath.ballSocketApplyImpulse(wsvA, wsvB, offsetA, offsetB, inertiaA, inertiaB, a[ai], a[ai + 1], a[ai + 2], scratch);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            offsets(p, pi, poseA, poseB);
            softness.motor(p[pi + 6], p[pi + 7], dt);
            ConstraintMath.ballSocketEffectiveMass(inertiaA, inertiaB, offsetA, offsetB, softness.effectiveMassCFMScale, scratchMatrix, effectiveMass);
            Quaternion.transform(Prestep.get(p, pi + 3, local), poseA.orientation, bias).negate();
            ConstraintMath.ballSocketSolve(wsvA, wsvB, offsetA, offsetB, bias, effectiveMass, softness.softnessImpulseScale, softness.maximumImpulse, true, a, ai, inertiaA, inertiaB, csi, scratch);
        }
    }
}
