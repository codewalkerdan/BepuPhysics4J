package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Keeps the area of the triangle formed by three body centers at a target (useful for cloth/soft bodies).
 * Port of BepuPhysics.Constraints.AreaConstraint.
 */
public final class AreaConstraint implements IConstraintDescription {
    public static final int TYPE_ID = 36;
    static final int PRESTEP_STRIDE = 3;

    /** Twice the target area (the length of the cross product of the triangle edges). */
    public float targetScaledArea;
    public final SpringSettings springSettings = new SpringSettings();

    public AreaConstraint() {
    }

    /** Creates a constraint whose target is the area of the triangle a, b, c. */
    public AreaConstraint(Vector3 a, Vector3 b, Vector3 c, SpringSettings springSettings) {
        Vector3 ab = new Vector3().sub(b, a), ac = new Vector3().sub(c, a);
        targetScaledArea = new Vector3().cross(ab, ac).length();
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
        batch.prestep[o] = targetScaledArea;
        Prestep.put(batch.prestep, o + 1, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        targetScaledArea = batch.prestep[o];
        Prestep.get(batch.prestep, o + 1, springSettings);
    }

    public static final class Processor extends MultiBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 ab = new Vector3(), ac = new Vector3(), normal = new Vector3();
        private final Vector3 negatedJacobianA = new Vector3(), jacobianB = new Vector3(), jacobianC = new Vector3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();
        private float normalLength;

        public Processor() {
            super(TYPE_ID, 3, PRESTEP_STRIDE, 1);
        }

        private void computeJacobian(RigidPose[] poses) {
            ab.sub(poses[1].position, poses[0].position);
            ac.sub(poses[2].position, poses[0].position);
            normal.cross(ab, ac);
            normalLength = normal.length();
            normal.scale(normalLength > 1e-10f ? 1f / normalLength : 0);
            jacobianB.cross(ac, normal);
            jacobianC.cross(normal, ab);
            negatedJacobianA.add(jacobianB, jacobianC);
        }

        private void apply(BodyInertia[] inertias, BodyVelocity[] v, float impulse) {
            v[0].linear.addScaled(negatedJacobianA, -inertias[0].inverseMass * impulse);
            v[1].linear.addScaled(jacobianB, inertias[1].inverseMass * impulse);
            v[2].linear.addScaled(jacobianC, inertias[2].inverseMass * impulse);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose[] poses, BodyInertia[] inertias, BodyVelocity[] velocities) {
            computeJacobian(poses);
            apply(inertias, velocities, a[ai]);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose[] poses, BodyInertia[] inertias, float dt, float inverseDt, BodyVelocity[] v) {
            computeJacobian(poses);
            float epsilon = 5e-4f * p[pi];
            float contributionA = Math.max(epsilon, negatedJacobianA.lengthSquared());
            float contributionB = Math.max(epsilon, jacobianB.lengthSquared());
            float contributionC = Math.max(epsilon, jacobianC.lengthSquared());
            float inverseEffectiveMass = contributionA * inertias[0].inverseMass + contributionB * inertias[1].inverseMass + contributionC * inertias[2].inverseMass;
            softness.spring(p[pi + 1], p[pi + 2], dt);
            float effectiveMass = softness.effectiveMassCFMScale / inverseEffectiveMass;
            float bias = (p[pi] - normalLength) * softness.positionErrorToVelocity;
            float csv = jacobianB.dot(v[1].linear) + jacobianC.dot(v[2].linear) - negatedJacobianA.dot(v[0].linear);
            float csi = (bias - csv) * effectiveMass - a[ai] * softness.softnessImpulseScale;
            a[ai] += csi;
            apply(inertias, v, csi);
        }
    }
}
