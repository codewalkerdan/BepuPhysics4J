package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Vector3;

/** Keeps the distance between two body centers within a range. Port of BepuPhysics.Constraints.CenterDistanceLimit. */
public final class CenterDistanceLimit implements IConstraintDescription {
    public static final int TYPE_ID = 55;
    static final int PRESTEP_STRIDE = 4;

    public float minimumDistance;
    public float maximumDistance;
    public final SpringSettings springSettings = new SpringSettings();

    public CenterDistanceLimit() {
    }

    public CenterDistanceLimit(float minimumDistance, float maximumDistance, SpringSettings springSettings) {
        this.minimumDistance = minimumDistance;
        this.maximumDistance = maximumDistance;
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
        batch.prestep[o] = minimumDistance;
        batch.prestep[o + 1] = maximumDistance;
        Prestep.put(batch.prestep, o + 2, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        minimumDistance = batch.prestep[o];
        maximumDistance = batch.prestep[o + 1];
        Prestep.get(batch.prestep, o + 2, springSettings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 jacobian = new Vector3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();
        private float distance;
        private boolean useMinimum;

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        private void computeJacobian(float minimum, float maximum, RigidPose poseA, RigidPose poseB) {
            jacobian.sub(poseB.position, poseA.position);
            distance = jacobian.length();
            if (distance < 1e-5f)
                jacobian.set(1, 0, 0);
            else
                jacobian.scale(1f / distance);
            useMinimum = Math.abs(distance - minimum) < Math.abs(distance - maximum);
            if (useMinimum)
                jacobian.negate();
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            computeJacobian(p[pi], p[pi + 1], poseA, poseB);
            CenterDistanceConstraint.applyImpulse(jacobian, inertiaA.inverseMass, inertiaB.inverseMass, a[ai], wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            computeJacobian(p[pi], p[pi + 1], poseA, poseB);
            softness.spring(p[pi + 2], p[pi + 3], dt);
            float effectiveMass = softness.effectiveMassCFMScale / (inertiaA.inverseMass + inertiaB.inverseMass);
            float error = useMinimum ? p[pi] - distance : distance - p[pi + 1];
            float bias = ConstraintMath.inequalityBiasVelocity(error, softness.positionErrorToVelocity, inverseDt);
            float csv = wsvA.linear.dot(jacobian) - wsvB.linear.dot(jacobian);
            float csi = -a[ai] * softness.softnessImpulseScale - effectiveMass * (csv - bias);
            csi = ConstraintMath.clampPositive(a, ai, csi);
            CenterDistanceConstraint.applyImpulse(jacobian, inertiaA.inverseMass, inertiaB.inverseMass, csi, wsvA, wsvB);
        }
    }
}
