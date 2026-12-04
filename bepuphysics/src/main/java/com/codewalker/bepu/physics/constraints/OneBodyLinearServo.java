package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Pulls a point on a body toward a world space target (e.g. mouse grabbing). Port of BepuPhysics.Constraints.OneBodyLinearServo.
 */
public final class OneBodyLinearServo implements IConstraintDescription {
    public static final int TYPE_ID = 44;
    static final int PRESTEP_STRIDE = 11;

    /** Offset from the body's center to the grabbed point, in the body's local space. */
    public final Vector3 localOffset = new Vector3();
    /** World space target of the grabbed point. */
    public final Vector3 target = new Vector3();
    public final SpringSettings springSettings = new SpringSettings();
    public final ServoSettings servoSettings = new ServoSettings();

    public OneBodyLinearServo() {
    }

    public OneBodyLinearServo(Vector3 localOffset, Vector3 target, SpringSettings springSettings, ServoSettings servoSettings) {
        this.localOffset.set(localOffset);
        this.target.set(target);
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
        int o = index * PRESTEP_STRIDE;
        o = Prestep.put(batch.prestep, o, localOffset);
        o = Prestep.put(batch.prestep, o, target);
        o = Prestep.put(batch.prestep, o, springSettings);
        Prestep.put(batch.prestep, o, servoSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localOffset);
        Prestep.get(batch.prestep, o + 3, target);
        Prestep.get(batch.prestep, o + 6, springSettings);
        Prestep.get(batch.prestep, o + 8, servoSettings);
    }

    /** Port of OneBodyLinearServoFunctions.ApplyImpulse. */
    static void applyImpulse(Vector3 offset, BodyInertia inertia, BodyVelocity velocity, float ix, float iy, float iz, Vector3 scratch) {
        scratch.set(offset.y * iz - offset.z * iy, offset.z * ix - offset.x * iz, offset.x * iy - offset.y * ix);
        ConstraintMath.addTransformed(velocity.angular, scratch, 1, inertia.inverseInertiaTensor);
        velocity.linear.add(ix * inertia.inverseMass, iy * inertia.inverseMass, iz * inertia.inverseMass);
    }

    /** Effective mass of a point on a single body (unsoftened). */
    static Symmetric3x3 pointEffectiveMass(Vector3 offset, BodyInertia inertia, Symmetric3x3 result) {
        Symmetric3x3.skewSandwich(offset, inertia.inverseInertiaTensor, result);
        result.xx += inertia.inverseMass;
        result.yy += inertia.inverseMass;
        result.zz += inertia.inverseMass;
        return Symmetric3x3.invert(result, result);
    }

    public static final class Processor extends OneBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 local = new Vector3(), offset = new Vector3(), error = new Vector3();
        private final Vector3 csv = new Vector3(), csi = new Vector3(), scratch = new Vector3();
        private final Symmetric3x3 effectiveMass = new Symmetric3x3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 3);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose pose, BodyInertia inertia, BodyVelocity wsv) {
            Quaternion.transform(Prestep.get(p, pi, local), pose.orientation, offset);
            applyImpulse(offset, inertia, wsv, a[ai], a[ai + 1], a[ai + 2], scratch);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose pose, BodyInertia inertia, float dt, float inverseDt, BodyVelocity wsv) {
            Quaternion.transform(Prestep.get(p, pi, local), pose.orientation, offset);
            softness.spring(p[pi + 6], p[pi + 7], dt);
            // error = target - (position + offset)
            error.set(p[pi + 3] - pose.position.x - offset.x, p[pi + 4] - pose.position.y - offset.y, p[pi + 5] - pose.position.z - offset.z);
            ConstraintMath.servoBiasVelocity(error, softness.positionErrorToVelocity, p[pi + 8], p[pi + 9], inverseDt, csv);
            float maximumImpulse = p[pi + 10] * dt;
            // csv = bias - (angular x offset) - linear
            csv.sub(scratch.cross(wsv.angular, offset)).sub(wsv.linear);
            pointEffectiveMass(offset, inertia, effectiveMass);
            Symmetric3x3.transform(csv, effectiveMass, csi);
            csi.scale(softness.effectiveMassCFMScale).add(-a[ai] * softness.softnessImpulseScale, -a[ai + 1] * softness.softnessImpulseScale, -a[ai + 2] * softness.softnessImpulseScale);
            ConstraintMath.clampImpulse(maximumImpulse, a, ai, csi);
            applyImpulse(offset, inertia, wsv, csi.x, csi.y, csi.z, scratch);
        }
    }
}
