package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Ball socket plus angular hinge solved together (5 degrees of freedom), leaving rotation around the hinge axis free.
 * Port of BepuPhysics.Constraints.Hinge.
 */
public final class Hinge implements IConstraintDescription {
    public static final int TYPE_ID = 47;
    static final int PRESTEP_STRIDE = 14;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localHingeAxisA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    public final Vector3 localHingeAxisB = new Vector3();
    public final SpringSettings springSettings = new SpringSettings();

    public Hinge() {
    }

    public Hinge(Vector3 localOffsetA, Vector3 localHingeAxisA, Vector3 localOffsetB, Vector3 localHingeAxisB, SpringSettings springSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localHingeAxisA.set(localHingeAxisA);
        this.localOffsetB.set(localOffsetB);
        this.localHingeAxisB.set(localHingeAxisB);
        this.springSettings.set(springSettings);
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
        o = Prestep.put(batch.prestep, o, localHingeAxisA);
        o = Prestep.put(batch.prestep, o, localOffsetB);
        o = Prestep.put(batch.prestep, o, localHingeAxisB);
        Prestep.put(batch.prestep, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localOffsetA);
        Prestep.get(batch.prestep, o + 3, localHingeAxisA);
        Prestep.get(batch.prestep, o + 6, localOffsetB);
        Prestep.get(batch.prestep, o + 9, localHingeAxisB);
        Prestep.get(batch.prestep, o + 12, springSettings);
    }

    /** Accumulated impulse layout: ball socket xyz (0-2), hinge xy (3-4). */
    public static final class Processor extends TwoBodyTypeProcessor {
        private final JacobianRows rows = new JacobianRows(5);
        private final AngularHinge.HingeJacobian hinge = new AngularHinge.HingeJacobian();
        private final Vector3 local = new Vector3(), offsetA = new Vector3(), offsetB = new Vector3(), hingeAxisB = new Vector3();
        private final Vector3 scratchX = new Vector3(), scratchY = new Vector3(), error = new Vector3();
        private final float[] errorAngles = new float[2];
        private final float[] bias = new float[5];
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 5);
        }

        private void setRows(float[] p, int pi, RigidPose poseA, RigidPose poseB) {
            Quaternion.transform(Prestep.get(p, pi, local), poseA.orientation, offsetA);
            Quaternion.transform(Prestep.get(p, pi + 6, local), poseB.orientation, offsetB);
            hinge.compute(Prestep.get(p, pi + 3, hinge.local), poseA.orientation);
            rows.reset(5);
            rows.setBallSocketRows(0, offsetA, offsetB);
            rows.setAngularRow(3, hinge.jacobianX);
            rows.setAngularRow(4, hinge.jacobianY);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            setRows(p, pi, poseA, poseB);
            rows.warmStart(a, ai, inertiaA, inertiaB, wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            setRows(p, pi, poseA, poseB);
            rows.computeEffectiveMass(inertiaA, inertiaB);
            softness.spring(p[pi + 12], p[pi + 13], dt);
            error.sub(poseB.position, poseA.position).add(offsetB).sub(offsetA);
            Quaternion.transform(Prestep.get(p, pi + 9, hingeAxisB), poseB.orientation, hingeAxisB);
            AngularHinge.getErrorAngles(hinge.hingeAxisA, hingeAxisB, hinge.jacobianX, hinge.jacobianY, scratchX, scratchY, errorAngles);
            float erp = softness.positionErrorToVelocity;
            bias[0] = error.x * erp;
            bias[1] = error.y * erp;
            bias[2] = error.z * erp;
            bias[3] = -errorAngles[0] * erp;
            bias[4] = -errorAngles[1] * erp;
            rows.solveSoft(bias, softness.effectiveMassCFMScale, softness.softnessImpulseScale, a, ai, inertiaA, inertiaB, wsvA, wsvB);
        }
    }
}
