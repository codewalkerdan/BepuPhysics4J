package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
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

    /**
     * Accumulated impulse layout: orientation.xyz (0-2), offset.xyz (3-5). The solve is bepu's WeldFunctions with the
     * effective mass blocks and the 6x6 LDL^T solve (Symmetric6x6Wide.LDLTSolve) written out in scalars.
     */
    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Vector3 offset = new Vector3(), axis = new Vector3();
        private final Quaternion localOrientation = new Quaternion(), target = new Quaternion(), error = new Quaternion();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 6);
        }

        /** Port of WeldFunctions.ApplyImpulse: the offset rows' angular jacobian for A is skew(offset). */
        private static void applyImpulse(BodyInertia inertiaA, BodyInertia inertiaB, Vector3 offset, float orientationX, float orientationY, float orientationZ,
                                         float offsetX, float offsetY, float offsetZ, BodyVelocity velocityA, BodyVelocity velocityB) {
            float inverseMassA = inertiaA.inverseMass, inverseMassB = inertiaB.inverseMass;
            velocityA.linear.add(offsetX * inverseMassA, offsetY * inverseMassA, offsetZ * inverseMassA);
            // angularImpulseA = offset x offsetCSI + orientationCSI.
            float ax = offset.y * offsetZ - offset.z * offsetY + orientationX;
            float ay = offset.z * offsetX - offset.x * offsetZ + orientationY;
            float az = offset.x * offsetY - offset.y * offsetX + orientationZ;
            Symmetric3x3 ia = inertiaA.inverseInertiaTensor;
            velocityA.angular.add(ax * ia.xx + ay * ia.yx + az * ia.zx, ax * ia.yx + ay * ia.yy + az * ia.zy, ax * ia.zx + ay * ia.zy + az * ia.zz);
            velocityB.linear.add(-offsetX * inverseMassB, -offsetY * inverseMassB, -offsetZ * inverseMassB);
            Symmetric3x3 ib = inertiaB.inverseInertiaTensor;
            velocityB.angular.add(-(orientationX * ib.xx + orientationY * ib.yx + orientationZ * ib.zx),
                    -(orientationX * ib.yx + orientationY * ib.yy + orientationZ * ib.zy),
                    -(orientationX * ib.zx + orientationY * ib.zy + orientationZ * ib.zz));
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            Quaternion.transform(Prestep.get(p, pi, offset), poseA.orientation, offset);
            applyImpulse(inertiaA, inertiaB, offset, a[ai], a[ai + 1], a[ai + 2], a[ai + 3], a[ai + 4], a[ai + 5], wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            Quaternion.transform(Prestep.get(p, pi, offset), poseA.orientation, offset);
            float ox = offset.x, oy = offset.y, oz = offset.z;
            Symmetric3x3 ia = inertiaA.inverseInertiaTensor, ib = inertiaB.inverseInertiaTensor;
            // jmjtA = IA + IB.
            float aXX = ia.xx + ib.xx, aYX = ia.yx + ib.yx, aYY = ia.yy + ib.yy, aZX = ia.zx + ib.zx, aZY = ia.zy + ib.zy, aZZ = ia.zz + ib.zz;
            // xAB = skew(offset) (Matrix3x3Wide.CreateCrossProduct), rows X = (0, -oz, oy), Y = (oz, 0, -ox), Z = (-oy, ox, 0).
            // jmjtB = IA * xAB (Symmetric3x3Wide.Multiply).
            float bXX = ia.yx * oz + ia.zx * -oy, bXY = ia.xx * -oz + ia.zx * ox, bXZ = ia.xx * oy + ia.yx * -ox;
            float bYX = ia.yy * oz + ia.zy * -oy, bYY = ia.yx * -oz + ia.zy * ox, bYZ = ia.yx * oy + ia.yy * -ox;
            float bZX = ia.zy * oz + ia.zz * -oy, bZY = ia.zx * -oz + ia.zz * ox, bZZ = ia.zx * oy + ia.zy * -ox;
            // jmjtD = xAB^T * jmjtB (Symmetric3x3Wide.CompleteMatrixSandwichTranspose) plus the inverse masses.
            float diagonalAdd = inertiaA.inverseMass + inertiaB.inverseMass;
            float dXX = oz * bYX + -oy * bZX + diagonalAdd;
            float dYX = -oz * bXX + ox * bZX;
            float dYY = -oz * bXY + ox * bZY + diagonalAdd;
            float dZX = oy * bXX + -ox * bYX;
            float dZY = oy * bXY + -ox * bYY;
            float dZZ = oy * bXZ + -ox * bYZ + diagonalAdd;

            float positionErrorX = poseB.position.x - poseA.position.x - ox;
            float positionErrorY = poseB.position.y - poseA.position.y - oy;
            float positionErrorZ = poseB.position.z - poseA.position.z - oz;
            Quaternion.concatenate(Prestep.get(p, pi + 3, localOrientation), poseA.orientation, target);
            Quaternion.conjugate(target, target);
            Quaternion.concatenate(target, poseB.orientation, error);
            float rotationErrorLength = Quaternion.getAxisAngleFromQuaternionWide(error, axis);
            softness.spring(p[pi + 7], p[pi + 8], dt);
            float positionErrorToVelocity = softness.positionErrorToVelocity;
            float orientationScale = rotationErrorLength * positionErrorToVelocity;
            Vector3 angularA = wsvA.angular, angularB = wsvB.angular, linearA = wsvA.linear, linearB = wsvB.linear;
            float v0x = axis.x * orientationScale - angularA.x + angularB.x;
            float v0y = axis.y * orientationScale - angularA.y + angularB.y;
            float v0z = axis.z * orientationScale - angularA.z + angularB.z;
            float v1x = positionErrorX * positionErrorToVelocity - linearA.x + linearB.x - (angularA.y * oz - angularA.z * oy);
            float v1y = positionErrorY * positionErrorToVelocity - linearA.y + linearB.y - (angularA.z * ox - angularA.x * oz);
            float v1z = positionErrorZ * positionErrorToVelocity - linearA.z + linearB.z - (angularA.x * oy - angularA.y * ox);

            // Symmetric6x6Wide.LDLTSolve with blocks a (top left), b (bottom left, rows of b are the bottom rows), d.
            float d1 = aXX;
            float inverseD1 = 1f / d1;
            float l21 = inverseD1 * aYX;
            float l31 = inverseD1 * aZX;
            float l41 = inverseD1 * bXX;
            float l51 = inverseD1 * bXY;
            float l61 = inverseD1 * bXZ;
            float d2 = aYY - l21 * l21 * d1;
            float inverseD2 = 1f / d2;
            float l32 = inverseD2 * (aZY - l31 * l21 * d1);
            float l42 = inverseD2 * (bYX - l41 * l21 * d1);
            float l52 = inverseD2 * (bYY - l51 * l21 * d1);
            float l62 = inverseD2 * (bYZ - l61 * l21 * d1);
            float d3 = aZZ - l31 * l31 * d1 - l32 * l32 * d2;
            float inverseD3 = 1f / d3;
            float l43 = inverseD3 * (bZX - l41 * l31 * d1 - l42 * l32 * d2);
            float l53 = inverseD3 * (bZY - l51 * l31 * d1 - l52 * l32 * d2);
            float l63 = inverseD3 * (bZZ - l61 * l31 * d1 - l62 * l32 * d2);
            float d4 = dXX - l41 * l41 * d1 - l42 * l42 * d2 - l43 * l43 * d3;
            float inverseD4 = 1f / d4;
            float l54 = inverseD4 * (dYX - l51 * l41 * d1 - l52 * l42 * d2 - l53 * l43 * d3);
            float l64 = inverseD4 * (dZX - l61 * l41 * d1 - l62 * l42 * d2 - l63 * l43 * d3);
            float d5 = dYY - l51 * l51 * d1 - l52 * l52 * d2 - l53 * l53 * d3 - l54 * l54 * d4;
            float inverseD5 = 1f / d5;
            float l65 = inverseD5 * (dZY - l61 * l51 * d1 - l62 * l52 * d2 - l63 * l53 * d3 - l64 * l54 * d4);
            float d6 = dZZ - l61 * l61 * d1 - l62 * l62 * d2 - l63 * l63 * d3 - l64 * l64 * d4 - l65 * l65 * d5;
            float inverseD6 = 1f / d6;

            float r0x = v0x;
            float r0y = v0y - l21 * r0x;
            float r0z = v0z - l31 * r0x - l32 * r0y;
            float r1x = v1x - l41 * r0x - l42 * r0y - l43 * r0z;
            float r1y = v1y - l51 * r0x - l52 * r0y - l53 * r0z - l54 * r1x;
            float r1z = v1z - l61 * r0x - l62 * r0y - l63 * r0z - l64 * r1x - l65 * r1y;
            r1z = r1z * inverseD6;
            r1y = r1y * inverseD5 - l65 * r1z;
            r1x = r1x * inverseD4 - l64 * r1z - l54 * r1y;
            r0z = r0z * inverseD3 - l63 * r1z - l53 * r1y - l43 * r1x;
            r0y = r0y * inverseD2 - l62 * r1z - l52 * r1y - l42 * r1x - l32 * r0z;
            r0x = r0x * inverseD1 - l61 * r1z - l51 * r1y - l41 * r1x - l31 * r0z - l21 * r0y;

            float effectiveMassCFMScale = softness.effectiveMassCFMScale, softnessImpulseScale = softness.softnessImpulseScale;
            r0x = r0x * effectiveMassCFMScale - a[ai] * softnessImpulseScale;
            r0y = r0y * effectiveMassCFMScale - a[ai + 1] * softnessImpulseScale;
            r0z = r0z * effectiveMassCFMScale - a[ai + 2] * softnessImpulseScale;
            r1x = r1x * effectiveMassCFMScale - a[ai + 3] * softnessImpulseScale;
            r1y = r1y * effectiveMassCFMScale - a[ai + 4] * softnessImpulseScale;
            r1z = r1z * effectiveMassCFMScale - a[ai + 5] * softnessImpulseScale;
            a[ai] += r0x;
            a[ai + 1] += r0y;
            a[ai + 2] += r0z;
            a[ai + 3] += r1x;
            a[ai + 4] += r1y;
            a[ai + 5] += r1z;
            applyImpulse(inertiaA, inertiaB, offset, r0x, r0y, r0z, r1x, r1y, r1z, wsvA, wsvB);
        }
    }
}
