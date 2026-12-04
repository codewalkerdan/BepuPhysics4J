package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Drives the offset of B's anchor along a plane normal attached to A toward a target (a prismatic position servo).
 * Port of BepuPhysics.Constraints.LinearAxisServo.
 */
public final class LinearAxisServo implements IConstraintDescription {
    public static final int TYPE_ID = 38;
    static final int PRESTEP_STRIDE = 15;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    /** Axis in A's local space along which the offset is measured. */
    public final Vector3 localPlaneNormal = new Vector3();
    public float targetOffset;
    public final ServoSettings servoSettings = new ServoSettings();
    public final SpringSettings springSettings = new SpringSettings();

    public LinearAxisServo() {
    }

    public LinearAxisServo(Vector3 localOffsetA, Vector3 localOffsetB, Vector3 localPlaneNormal, float targetOffset, SpringSettings springSettings, ServoSettings servoSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localOffsetB.set(localOffsetB);
        this.localPlaneNormal.set(localPlaneNormal);
        this.targetOffset = targetOffset;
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
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        o = Prestep.put(p, o, localOffsetA);
        o = Prestep.put(p, o, localOffsetB);
        o = Prestep.put(p, o, localPlaneNormal);
        p[o++] = targetOffset;
        o = Prestep.put(p, o, servoSettings);
        Prestep.put(p, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        Prestep.get(p, o, localOffsetA);
        Prestep.get(p, o + 3, localOffsetB);
        Prestep.get(p, o + 6, localPlaneNormal);
        targetOffset = p[o + 9];
        Prestep.get(p, o + 10, servoSettings);
        Prestep.get(p, o + 13, springSettings);
    }

    /**
     * Jacobians shared by the linear axis constraints (servo, motor, limit). Port of LinearAxisServoFunctions.ComputeJacobians,
     * ComputeEffectiveMass and ApplyImpulse. The first nine prestep floats must be offsetA, offsetB, axis.
     */
    static final class AxisJacobian {
        final Vector3 local = new Vector3(), normal = new Vector3(), anchorA = new Vector3(), offsetB = new Vector3(), anchorB = new Vector3();
        final Vector3 closest = new Vector3(), angularA = new Vector3(), angularB = new Vector3(), toVelocityA = new Vector3(), toVelocityB = new Vector3();
        float planeNormalDot;

        /** Computes the anchors, normal and plane offset (before any normal flip). */
        void computeAnchors(float[] p, int pi, RigidPose poseA, RigidPose poseB) {
            Quaternion.transform(Prestep.get(p, pi + 6, local), poseA.orientation, normal);
            Quaternion.transform(Prestep.get(p, pi, local), poseA.orientation, anchorA);
            Quaternion.transform(Prestep.get(p, pi + 3, local), poseB.orientation, offsetB);
            anchorB.sub(poseB.position, poseA.position).add(offsetB);
            planeNormalDot = closest.sub(anchorB, anchorA).dot(normal);
        }

        /** Computes the angular jacobians for the current (possibly flipped) normal. */
        void computeAngular(BodyInertia inertiaA, BodyInertia inertiaB) {
            closest.set(anchorB).addScaled(normal, -planeNormalDot);
            angularA.cross(closest, normal);
            angularB.cross(normal, offsetB);
            Symmetric3x3.transform(angularA, inertiaA.inverseInertiaTensor, toVelocityA);
            Symmetric3x3.transform(angularB, inertiaB.inverseInertiaTensor, toVelocityB);
        }

        float effectiveMass(float effectiveMassCFMScale, BodyInertia inertiaA, BodyInertia inertiaB) {
            return effectiveMassCFMScale / (inertiaA.inverseMass + inertiaB.inverseMass + angularA.dot(toVelocityA) + angularB.dot(toVelocityB));
        }

        float velocity(BodyVelocity a, BodyVelocity b) {
            return a.linear.dot(normal) - b.linear.dot(normal) + a.angular.dot(angularA) + b.angular.dot(angularB);
        }

        void apply(float csi, BodyInertia inertiaA, BodyInertia inertiaB, BodyVelocity a, BodyVelocity b) {
            a.linear.addScaled(normal, csi * inertiaA.inverseMass);
            b.linear.addScaled(normal, -csi * inertiaB.inverseMass);
            a.angular.addScaled(toVelocityA, csi);
            b.angular.addScaled(toVelocityB, csi);
        }
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final AxisJacobian j = new AxisJacobian();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            j.computeAnchors(p, pi, poseA, poseB);
            j.computeAngular(inertiaA, inertiaB);
            j.apply(a[ai], inertiaA, inertiaB, wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            j.computeAnchors(p, pi, poseA, poseB);
            j.computeAngular(inertiaA, inertiaB);
            softness.spring(p[pi + 13], p[pi + 14], dt);
            float effectiveMass = j.effectiveMass(softness.effectiveMassCFMScale, inertiaA, inertiaB);
            float bias = ConstraintMath.servoBiasVelocity(j.planeNormalDot - p[pi + 9], softness.positionErrorToVelocity, p[pi + 10], p[pi + 11], inverseDt);
            float maximumImpulse = p[pi + 12] * dt;
            float csi = effectiveMass * (bias - j.velocity(wsvA, wsvB)) - a[ai] * softness.softnessImpulseScale;
            csi = ConstraintMath.clampImpulse(maximumImpulse, a, ai, csi);
            j.apply(csi, inertiaA, inertiaB, wsvA, wsvB);
        }
    }
}
