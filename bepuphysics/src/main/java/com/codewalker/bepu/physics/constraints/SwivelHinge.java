package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Ball socket plus angular swivel hinge solved together (4 degrees of freedom), like a wheel's suspension hinge.
 * Port of BepuPhysics.Constraints.SwivelHinge.
 */
public final class SwivelHinge implements IConstraintDescription {
    public static final int TYPE_ID = 46;
    static final int PRESTEP_STRIDE = 14;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localSwivelAxisA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    public final Vector3 localHingeAxisB = new Vector3();
    public final SpringSettings springSettings = new SpringSettings();

    public SwivelHinge() {
    }

    public SwivelHinge(Vector3 localOffsetA, Vector3 localSwivelAxisA, Vector3 localOffsetB, Vector3 localHingeAxisB, SpringSettings springSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localSwivelAxisA.set(localSwivelAxisA);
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
        o = Prestep.put(batch.prestep, o, localSwivelAxisA);
        o = Prestep.put(batch.prestep, o, localOffsetB);
        o = Prestep.put(batch.prestep, o, localHingeAxisB);
        Prestep.put(batch.prestep, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localOffsetA);
        Prestep.get(batch.prestep, o + 3, localSwivelAxisA);
        Prestep.get(batch.prestep, o + 6, localOffsetB);
        Prestep.get(batch.prestep, o + 9, localHingeAxisB);
        Prestep.get(batch.prestep, o + 12, springSettings);
    }

    /** Accumulated impulse layout: ball socket xyz (0-2), swivel hinge (3). */
    public static final class Processor extends TwoBodyTypeProcessor {
        private final JacobianRows rows = new JacobianRows(4);
        private final Vector3 local = new Vector3(), offsetA = new Vector3(), offsetB = new Vector3();
        private final Vector3 swivelAxis = new Vector3(), hingeAxis = new Vector3(), jacobian = new Vector3(), error = new Vector3();
        private final float[] bias = new float[4];
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 4);
        }

        private void setRows(float[] p, int pi, RigidPose poseA, RigidPose poseB) {
            Quaternion.transform(Prestep.get(p, pi, local), poseA.orientation, offsetA);
            Quaternion.transform(Prestep.get(p, pi + 3, local), poseA.orientation, swivelAxis);
            Quaternion.transform(Prestep.get(p, pi + 6, local), poseB.orientation, offsetB);
            Quaternion.transform(Prestep.get(p, pi + 9, local), poseB.orientation, hingeAxis);
            jacobian.cross(swivelAxis, hingeAxis);
            if (jacobian.lengthSquared() < 1e-3f)
                jacobian.set(hingeAxis);
            rows.reset(4);
            rows.setBallSocketRows(0, offsetA, offsetB);
            rows.setAngularRow(3, jacobian);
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
            float erp = softness.positionErrorToVelocity;
            bias[0] = error.x * erp;
            bias[1] = error.y * erp;
            bias[2] = error.z * erp;
            bias[3] = erp * -hingeAxis.dot(swivelAxis);
            rows.solveSoft(bias, softness.effectiveMassCFMScale, softness.softnessImpulseScale, a, ai, inertiaA, inertiaB, wsvA, wsvB);
        }
    }
}
