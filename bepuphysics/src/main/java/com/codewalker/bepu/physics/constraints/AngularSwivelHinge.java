package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Keeps a swivel axis on A perpendicular to a hinge axis on B (1 angular degree of freedom).
 * Port of BepuPhysics.Constraints.AngularSwivelHinge.
 */
public final class AngularSwivelHinge implements IConstraintDescription {
    public static final int TYPE_ID = 24;
    static final int PRESTEP_STRIDE = 8;

    public final Vector3 localSwivelAxisA = new Vector3();
    public final Vector3 localHingeAxisB = new Vector3();
    public final SpringSettings springSettings = new SpringSettings();

    public AngularSwivelHinge() {
    }

    public AngularSwivelHinge(Vector3 localSwivelAxisA, Vector3 localHingeAxisB, SpringSettings springSettings) {
        this.localSwivelAxisA.set(localSwivelAxisA);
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
        o = Prestep.put(batch.prestep, o, localSwivelAxisA);
        o = Prestep.put(batch.prestep, o, localHingeAxisB);
        Prestep.put(batch.prestep, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localSwivelAxisA);
        Prestep.get(batch.prestep, o + 3, localHingeAxisB);
        Prestep.get(batch.prestep, o + 6, springSettings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 local = new Vector3(), swivelAxis = new Vector3(), hingeAxis = new Vector3(), jacobian = new Vector3(), fallback = new Vector3();
        private final Vector3 toVelocityA = new Vector3(), toVelocityB = new Vector3(), difference = new Vector3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        private void computeJacobian(float[] p, int pi, Quaternion orientationA, Quaternion orientationB, BodyInertia inertiaA, BodyInertia inertiaB) {
            Quaternion.transform(Prestep.get(p, pi, local), orientationA, swivelAxis);
            Quaternion.transform(Prestep.get(p, pi + 3, local), orientationB, hingeAxis);
            jacobian.cross(swivelAxis, hingeAxis);
            if (jacobian.lengthSquared() < 1e-3f) {
                Helpers.findPerpendicular(swivelAxis, fallback);
                jacobian.set(fallback);
            }
            Symmetric3x3.transform(jacobian, inertiaA.inverseInertiaTensor, toVelocityA);
            Symmetric3x3.transform(jacobian, inertiaB.inverseInertiaTensor, toVelocityB);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            computeJacobian(p, pi, poseA.orientation, poseB.orientation, inertiaA, inertiaB);
            wsvA.angular.addScaled(toVelocityA, a[ai]);
            wsvB.angular.addScaled(toVelocityB, -a[ai]);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            computeJacobian(p, pi, poseA.orientation, poseB.orientation, inertiaA, inertiaB);
            softness.spring(p[pi + 6], p[pi + 7], dt);
            float effectiveMass = softness.effectiveMassCFMScale / (toVelocityA.dot(jacobian) + toVelocityB.dot(jacobian));
            float biasVelocity = -(softness.positionErrorToVelocity * hingeAxis.dot(swivelAxis));
            float csv = difference.sub(wsvA.angular, wsvB.angular).dot(jacobian);
            float csi = effectiveMass * (biasVelocity - csv) - a[ai] * softness.softnessImpulseScale;
            a[ai] += csi;
            wsvA.angular.addScaled(toVelocityA, csi);
            wsvB.angular.addScaled(toVelocityB, -csi);
        }
    }
}
