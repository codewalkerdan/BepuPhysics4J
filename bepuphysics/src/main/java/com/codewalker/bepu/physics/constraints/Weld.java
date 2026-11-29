package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Holds body B at a fixed pose relative to body A (all 6 degrees of freedom). Port of BepuPhysics.Constraints.Weld. */
public final class Weld implements IConstraintDescription {
    public static final int TYPE_ID = 31;
    static final int PRESTEP_STRIDE = 9;

    /** Target offset from A's center to B's center, in A's local space. */
    public final Vector3 localOffset = new Vector3();
    /** Target orientation of B in A's local space: orientationB = localOrientation * orientationA. */
    public final Quaternion localOrientation = Quaternion.identity();
    public final SpringSettings springSettings = new SpringSettings();

    public Weld() {
    }

    public Weld(Vector3 localOffset, Quaternion localOrientation, SpringSettings springSettings) {
        this.localOffset.set(localOffset);
        this.localOrientation.set(localOrientation);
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
        o = Prestep.put(batch.prestep, o, localOffset);
        o = Prestep.put(batch.prestep, o, localOrientation);
        Prestep.put(batch.prestep, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localOffset);
        Prestep.get(batch.prestep, o + 3, localOrientation);
        Prestep.get(batch.prestep, o + 7, springSettings);
    }

    /** Accumulated impulse layout: orientation.xyz (0-2), offset.xyz (3-5). */
    public static final class Processor extends TwoBodyTypeProcessor {
        private final JacobianRows rows = new JacobianRows(6);
        private final Vector3 local = new Vector3(), offset = new Vector3(), axis = new Vector3(), positionError = new Vector3();
        private final Quaternion localOrientation = new Quaternion(), target = new Quaternion(), error = new Quaternion();
        private final float[] bias = new float[6];
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 6);
        }

        private void setRows(float[] p, int pi, RigidPose poseA) {
            Quaternion.transform(Prestep.get(p, pi, local), poseA.orientation, offset);
            rows.reset(6);
            for (int i = 0; i < 3; ++i) {
                // Orientation: J v = wA - wB.
                rows.angularA[i].set(i, 1);
                rows.angularB[i].set(i, -1);
                // Offset: J v = vA - vB + wA x offset.
                rows.linearA[3 + i].set(i, 1);
                rows.linearB[3 + i].set(i, -1);
            }
            rows.angularA[3].set(0, offset.z, -offset.y);
            rows.angularA[4].set(-offset.z, 0, offset.x);
            rows.angularA[5].set(offset.y, -offset.x, 0);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            setRows(p, pi, poseA);
            rows.warmStart(a, ai, inertiaA, inertiaB, wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            setRows(p, pi, poseA);
            rows.computeEffectiveMass(inertiaA, inertiaB);
            softness.spring(p[pi + 7], p[pi + 8], dt);
            positionError.sub(poseB.position, poseA.position).sub(offset);
            Quaternion.concatenate(Prestep.get(p, pi + 3, localOrientation), poseA.orientation, target);
            Quaternion.conjugate(target, target);
            Quaternion.concatenate(target, poseB.orientation, error);
            float errorLength = Quaternion.getAxisAngleFromQuaternion(error, axis);
            float orientationScale = errorLength * softness.positionErrorToVelocity;
            bias[0] = axis.x * orientationScale;
            bias[1] = axis.y * orientationScale;
            bias[2] = axis.z * orientationScale;
            bias[3] = positionError.x * softness.positionErrorToVelocity;
            bias[4] = positionError.y * softness.positionErrorToVelocity;
            bias[5] = positionError.z * softness.positionErrorToVelocity;
            rows.solveSoft(bias, softness.effectiveMassCFMScale, softness.softnessImpulseScale, a, ai, inertiaA, inertiaB, wsvA, wsvB);
        }
    }
}
