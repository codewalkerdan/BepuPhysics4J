package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Vector3;

/** Keeps the distance between two body centers at a target. Port of BepuPhysics.Constraints.CenterDistanceConstraint. */
public final class CenterDistanceConstraint implements IConstraintDescription {
    public static final int TYPE_ID = 35;
    static final int PRESTEP_STRIDE = 3;

    public float targetDistance;
    public final SpringSettings springSettings = new SpringSettings();

    public CenterDistanceConstraint() {
    }

    public CenterDistanceConstraint(float targetDistance, SpringSettings springSettings) {
        this.targetDistance = targetDistance;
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
        batch.prestep[o] = targetDistance;
        Prestep.put(batch.prestep, o + 1, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        targetDistance = batch.prestep[o];
        Prestep.get(batch.prestep, o + 1, springSettings);
    }

    /** Port of CenterDistanceConstraintFunctions.ApplyImpulse. */
    static void applyImpulse(Vector3 jacobianA, float inverseMassA, float inverseMassB, float impulse, BodyVelocity a, BodyVelocity b) {
        a.linear.addScaled(jacobianA, impulse * inverseMassA);
        b.linear.addScaled(jacobianA, -impulse * inverseMassB);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 jacobian = new Vector3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            jacobian.sub(poseB.position, poseA.position);
            float lengthSquared = jacobian.lengthSquared();
            if (lengthSquared < 1e-10f)
                jacobian.set(1, 0, 0);
            else
                jacobian.scale(1f / (float) Math.sqrt(lengthSquared));
            applyImpulse(jacobian, inertiaA.inverseMass, inertiaB.inverseMass, a[ai], wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            jacobian.sub(poseB.position, poseA.position);
            float distance = jacobian.length();
            if (distance < 1e-5f)
                jacobian.set(1, 0, 0);
            else
                jacobian.scale(1f / distance);
            softness.spring(p[pi + 1], p[pi + 2], dt);
            float effectiveMass = softness.effectiveMassCFMScale / (inertiaA.inverseMass + inertiaB.inverseMass);
            float bias = (distance - p[pi]) * softness.positionErrorToVelocity;
            float csv = wsvA.linear.dot(jacobian) - wsvB.linear.dot(jacobian);
            float csi = (bias - csv) * effectiveMass - a[ai] * softness.softnessImpulseScale;
            a[ai] += csi;
            applyImpulse(jacobian, inertiaA.inverseMass, inertiaB.inverseMass, csi, wsvA, wsvB);
        }
    }
}
