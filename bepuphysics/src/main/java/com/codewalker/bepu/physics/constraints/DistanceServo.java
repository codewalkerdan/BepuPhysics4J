package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Keeps the distance between anchors on two bodies at a target. Port of BepuPhysics.Constraints.DistanceServo. */
public final class DistanceServo implements IConstraintDescription {
    public static final int TYPE_ID = 33;
    static final int PRESTEP_STRIDE = 12;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    public float targetDistance;
    public final ServoSettings servoSettings = new ServoSettings();
    public final SpringSettings springSettings = new SpringSettings();

    public DistanceServo() {
    }

    public DistanceServo(Vector3 localOffsetA, Vector3 localOffsetB, float targetDistance, SpringSettings springSettings, ServoSettings servoSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localOffsetB.set(localOffsetB);
        this.targetDistance = targetDistance;
        this.springSettings.set(springSettings);
        this.servoSettings.set(servoSettings);
    }

    public DistanceServo(Vector3 localOffsetA, Vector3 localOffsetB, float targetDistance, SpringSettings springSettings) {
        this(localOffsetA, localOffsetB, targetDistance, springSettings, ServoSettings.createDefault());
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
        p[o++] = targetDistance;
        o = Prestep.put(p, o, servoSettings);
        Prestep.put(p, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        Prestep.get(p, o, localOffsetA);
        Prestep.get(p, o + 3, localOffsetB);
        targetDistance = p[o + 6];
        Prestep.get(p, o + 7, servoSettings);
        Prestep.get(p, o + 10, springSettings);
    }

    /** Shared jacobian state for anchor distance constraints (DistanceServo and DistanceLimit). */
    static final class AnchorJacobian {
        final Vector3 local = new Vector3(), offsetA = new Vector3(), offsetB = new Vector3(), direction = new Vector3();
        final Vector3 angularA = new Vector3(), angularB = new Vector3(), toVelocityA = new Vector3(), toVelocityB = new Vector3();
        float distance;

        /** Computes offsets, anchor separation and distance; direction is the unnormalized anchor offset afterwards. */
        void computeOffsets(float[] p, int pi, RigidPose poseA, RigidPose poseB) {
            Quaternion.transform(Prestep.get(p, pi, local), poseA.orientation, offsetA);
            Quaternion.transform(Prestep.get(p, pi + 3, local), poseB.orientation, offsetB);
            direction.sub(poseB.position, poseA.position).add(offsetB).sub(offsetA);
            distance = direction.length();
        }

        /** Scales direction by {@code scale}, applies the 1e-9 fallback and computes the angular jacobians. */
        void finish(float scale, BodyInertia inertiaA, BodyInertia inertiaB) {
            if (distance < 1e-9f)
                direction.set(1, 0, 0);
            else
                direction.scale(scale);
            angularA.cross(offsetA, direction);
            angularB.cross(direction, offsetB);
            Symmetric3x3.transform(angularA, inertiaA.inverseInertiaTensor, toVelocityA);
            Symmetric3x3.transform(angularB, inertiaB.inverseInertiaTensor, toVelocityB);
        }

        float inverseEffectiveMass(BodyInertia inertiaA, BodyInertia inertiaB) {
            return inertiaA.inverseMass + inertiaB.inverseMass + angularA.dot(toVelocityA) + angularB.dot(toVelocityB);
        }

        float velocity(BodyVelocity a, BodyVelocity b) {
            return a.linear.dot(direction) - b.linear.dot(direction) + a.angular.dot(angularA) + b.angular.dot(angularB);
        }

        void apply(float csi, BodyInertia inertiaA, BodyInertia inertiaB, BodyVelocity a, BodyVelocity b) {
            a.linear.addScaled(direction, csi * inertiaA.inverseMass);
            a.angular.addScaled(toVelocityA, csi);
            b.linear.addScaled(direction, -csi * inertiaB.inverseMass);
            b.angular.addScaled(toVelocityB, csi);
        }
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final AnchorJacobian j = new AnchorJacobian();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 1);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            j.computeOffsets(p, pi, poseA, poseB);
            j.finish(1f / j.distance, inertiaA, inertiaB);
            j.apply(a[ai], inertiaA, inertiaB, wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            j.computeOffsets(p, pi, poseA, poseB);
            j.finish(1f / j.distance, inertiaA, inertiaB);
            softness.spring(p[pi + 10], p[pi + 11], dt);
            float effectiveMass = softness.effectiveMassCFMScale / j.inverseEffectiveMass(inertiaA, inertiaB);
            float error = j.distance - p[pi + 6];
            float bias = ConstraintMath.servoBiasVelocity(error, softness.positionErrorToVelocity, p[pi + 7], p[pi + 8], inverseDt);
            float maximumImpulse = p[pi + 9] * dt;
            float csi = (bias - j.velocity(wsvA, wsvB)) * effectiveMass - a[ai] * softness.softnessImpulseScale;
            csi = ConstraintMath.clampImpulse(maximumImpulse, a, ai, csi);
            j.apply(csi, inertiaA, inertiaB, wsvA, wsvB);
        }
    }
}
