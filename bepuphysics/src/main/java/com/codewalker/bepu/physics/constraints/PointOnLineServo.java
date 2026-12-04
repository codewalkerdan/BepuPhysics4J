package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.MathHelper;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Pulls B's anchor onto a line attached to A (two linear degrees of freedom).
 * Port of BepuPhysics.Constraints.PointOnLineServo.
 */
public final class PointOnLineServo implements IConstraintDescription {
    public static final int TYPE_ID = 37;
    static final int PRESTEP_STRIDE = 14;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    /** Line direction in A's local space. */
    public final Vector3 localDirection = new Vector3();
    public final ServoSettings servoSettings = new ServoSettings();
    public final SpringSettings springSettings = new SpringSettings();

    public PointOnLineServo() {
    }

    public PointOnLineServo(Vector3 localOffsetA, Vector3 localOffsetB, Vector3 localDirection, SpringSettings springSettings, ServoSettings servoSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localOffsetB.set(localOffsetB);
        this.localDirection.set(localDirection);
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
        int o = Prestep.put(p, index * PRESTEP_STRIDE, localOffsetA);
        o = Prestep.put(p, o, localOffsetB);
        o = Prestep.put(p, o, localDirection);
        o = Prestep.put(p, o, servoSettings);
        Prestep.put(p, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * PRESTEP_STRIDE;
        Prestep.get(p, o, localOffsetA);
        Prestep.get(p, o + 3, localOffsetB);
        Prestep.get(p, o + 6, localDirection);
        Prestep.get(p, o + 9, servoSettings);
        Prestep.get(p, o + 12, springSettings);
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 local = new Vector3(), localTangentX = new Vector3(), localTangentY = new Vector3();
        private final Vector3 anchorA = new Vector3(), offsetB = new Vector3(), direction = new Vector3(), anchorOffset = new Vector3(), offsetA = new Vector3();
        private final Vector3 linearX = new Vector3(), linearY = new Vector3(), angularAX = new Vector3(), angularAY = new Vector3(), angularBX = new Vector3(), angularBY = new Vector3();
        private final Vector3 impulse = new Vector3(), change = new Vector3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();
        private final float[] csi = new float[2];

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 2);
        }

        private void computeJacobians(float[] p, int pi, RigidPose poseA, RigidPose poseB) {
            Prestep.get(p, pi + 6, local);
            Helpers.buildOrthonormalBasis(local, localTangentX, localTangentY);
            Quaternion orientationA = poseA.orientation;
            Quaternion.transform(Prestep.get(p, pi, local), orientationA, anchorA);
            Quaternion.transform(Prestep.get(p, pi + 3, local), poseB.orientation, offsetB);
            Quaternion.transform(Prestep.get(p, pi + 6, local), orientationA, direction);
            anchorOffset.sub(poseB.position, poseA.position).add(offsetB).sub(anchorA);
            float d = anchorOffset.dot(direction);
            offsetA.scale(direction, d).add(anchorA);
            Quaternion.transform(localTangentX, orientationA, linearX);
            Quaternion.transform(localTangentY, orientationA, linearY);
            angularAX.cross(offsetA, linearX);
            angularAY.cross(offsetA, linearY);
            angularBX.cross(linearX, offsetB);
            angularBY.cross(linearY, offsetB);
        }

        private void apply(float ix, float iy, BodyInertia inertiaA, BodyInertia inertiaB, BodyVelocity a, BodyVelocity b) {
            impulse.scale(linearX, ix).addScaled(linearY, iy);
            a.linear.addScaled(impulse, inertiaA.inverseMass);
            b.linear.addScaled(impulse, -inertiaB.inverseMass);
            impulse.scale(angularAX, ix).addScaled(angularAY, iy);
            a.angular.add(Symmetric3x3.transform(impulse, inertiaA.inverseInertiaTensor, change));
            impulse.scale(angularBX, ix).addScaled(angularBY, iy);
            b.angular.add(Symmetric3x3.transform(impulse, inertiaB.inverseInertiaTensor, change));
        }

        private float sandwich(Vector3 u, Symmetric3x3 m, Vector3 v) {
            return u.dot(Symmetric3x3.transform(v, m, change));
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            computeJacobians(p, pi, poseA, poseB);
            apply(a[ai], a[ai + 1], inertiaA, inertiaB, wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            computeJacobians(p, pi, poseA, poseB);
            float inverseMassSum = inertiaA.inverseMass + inertiaB.inverseMass;
            Symmetric3x3 iA = inertiaA.inverseInertiaTensor, iB = inertiaB.inverseInertiaTensor;
            float m00 = linearX.lengthSquared() * inverseMassSum + sandwich(angularAX, iA, angularAX) + sandwich(angularBX, iB, angularBX);
            float m10 = linearX.dot(linearY) * inverseMassSum + sandwich(angularAY, iA, angularAX) + sandwich(angularBY, iB, angularBX);
            float m11 = linearY.lengthSquared() * inverseMassSum + sandwich(angularAY, iA, angularAY) + sandwich(angularBY, iB, angularBY);
            float inverseDeterminant = 1f / (m00 * m11 - m10 * m10);
            softness.spring(p[pi + 12], p[pi + 13], dt);
            float scale = inverseDeterminant * softness.effectiveMassCFMScale;
            float e00 = m11 * scale, e10 = -m10 * scale, e11 = m00 * scale;

            float csvX = wsvA.linear.dot(linearX) - wsvB.linear.dot(linearX) + wsvA.angular.dot(angularAX) + wsvB.angular.dot(angularBX);
            float csvY = wsvA.linear.dot(linearY) - wsvB.linear.dot(linearY) + wsvA.angular.dot(angularAY) + wsvB.angular.dot(angularBY);
            float errorX = anchorOffset.dot(linearX), errorY = anchorOffset.dot(linearY);
            // ServoSettingsWide.ComputeClampedBiasVelocity (2D): clamp the bias speed along the error direction.
            float errorLength = (float) Math.sqrt(errorX * errorX + errorY * errorY);
            float inverseLength = errorLength < 1e-10f ? 0 : 1f / errorLength;
            float baseSpeed = Math.min(p[pi + 10], errorLength * inverseDt);
            float unclampedBiasSpeed = errorLength * softness.positionErrorToVelocity;
            float targetSpeed = Math.max(baseSpeed, unclampedBiasSpeed);
            float speedScale = targetSpeed < 1e-10f ? 1 : Math.min(1, p[pi + 9] / targetSpeed);
            float biasScale = inverseLength * speedScale * unclampedBiasSpeed;
            float vx = errorX * biasScale - csvX, vy = errorY * biasScale - csvY;
            csi[0] = e00 * vx + e10 * vy - a[ai] * softness.softnessImpulseScale;
            csi[1] = e10 * vx + e11 * vy - a[ai + 1] * softness.softnessImpulseScale;
            ConstraintMath.clampImpulse2(p[pi + 11] * dt, a, ai, csi);
            apply(csi[0], csi[1], inertiaA, inertiaB, wsvA, wsvB);
        }
    }
}
