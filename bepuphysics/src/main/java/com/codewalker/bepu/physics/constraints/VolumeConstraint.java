package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Keeps the volume of the tetrahedron formed by four body centers at a target (useful for soft bodies).
 * Port of BepuPhysics.Constraints.VolumeConstraint.
 */
public final class VolumeConstraint implements IConstraintDescription {
    public static final int TYPE_ID = 32;
    static final int PRESTEP_STRIDE = 3;

    /** Six times the target volume: dot(cross(b - a, c - a), d - a). */
    public float targetScaledVolume;
    public final SpringSettings springSettings = new SpringSettings();

    public VolumeConstraint() {
    }

    /** Creates a constraint whose target is the volume of the tetrahedron a, b, c, d. */
    public VolumeConstraint(Vector3 a, Vector3 b, Vector3 c, Vector3 d, SpringSettings springSettings) {
        Vector3 ab = new Vector3().sub(b, a), ac = new Vector3().sub(c, a), ad = new Vector3().sub(d, a);
        targetScaledVolume = new Vector3().cross(ab, ac).dot(ad);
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
        batch.prestep[o] = targetScaledVolume;
        Prestep.put(batch.prestep, o + 1, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        targetScaledVolume = batch.prestep[o];
        Prestep.get(batch.prestep, o + 1, springSettings);
    }

    public static final class Processor extends MultiBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 ab = new Vector3(), ac = new Vector3(), ad = new Vector3();
        private final Vector3 negatedJacobianA = new Vector3(), jacobianB = new Vector3(), jacobianC = new Vector3(), jacobianD = new Vector3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, 4, PRESTEP_STRIDE, 1);
        }

        private void computeJacobian(RigidPose[] poses) {
            ab.sub(poses[1].position, poses[0].position);
            ac.sub(poses[2].position, poses[0].position);
            ad.sub(poses[3].position, poses[0].position);
            jacobianB.cross(ac, ad);
            jacobianC.cross(ad, ab);
            jacobianD.cross(ab, ac);
            negatedJacobianA.add(jacobianB, jacobianC).add(jacobianD);
        }

        private void apply(BodyInertia[] inertias, BodyVelocity[] v, float impulse) {
            v[0].linear.addScaled(negatedJacobianA, -inertias[0].inverseMass * impulse);
            v[1].linear.addScaled(jacobianB, inertias[1].inverseMass * impulse);
            v[2].linear.addScaled(jacobianC, inertias[2].inverseMass * impulse);
            v[3].linear.addScaled(jacobianD, inertias[3].inverseMass * impulse);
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
            float inverseEffectiveMass = Math.max(epsilon, negatedJacobianA.lengthSquared()) * inertias[0].inverseMass
                    + Math.max(epsilon, jacobianB.lengthSquared()) * inertias[1].inverseMass
                    + Math.max(epsilon, jacobianC.lengthSquared()) * inertias[2].inverseMass
                    + Math.max(epsilon, jacobianD.lengthSquared()) * inertias[3].inverseMass;
            softness.spring(p[pi + 1], p[pi + 2], dt);
            float effectiveMass = softness.effectiveMassCFMScale / inverseEffectiveMass;
            float bias = (p[pi] - jacobianD.dot(ad)) * softness.positionErrorToVelocity;
            float csv = jacobianB.dot(v[1].linear) + jacobianC.dot(v[2].linear) + jacobianD.dot(v[3].linear) - negatedJacobianA.dot(v[0].linear);
            float csi = (bias - csv) * effectiveMass - a[ai] * softness.softnessImpulseScale;
            a[ai] += csi;
            apply(inertias, v, csi);
        }
    }
}
