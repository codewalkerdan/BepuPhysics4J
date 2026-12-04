package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Ball socket plus angular hinge solved together (5 degrees of freedom), leaving rotation around the hinge axis free.
 * Port of BepuPhysics.Constraints.Hinge.
 */
public final class Hinge implements IConstraintDescription {
    public static final int TYPE_ID = 47;
    static final int PRESTEP_STRIDE = 14;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localHingeAxisA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    public final Vector3 localHingeAxisB = new Vector3();
    public final SpringSettings springSettings = new SpringSettings();

    public Hinge() {
    }

    public Hinge(Vector3 localOffsetA, Vector3 localHingeAxisA, Vector3 localOffsetB, Vector3 localHingeAxisB, SpringSettings springSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localHingeAxisA.set(localHingeAxisA);
        this.localOffsetB.set(localOffsetB);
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
        o = Prestep.put(batch.prestep, o, localOffsetA);
        o = Prestep.put(batch.prestep, o, localHingeAxisA);
        o = Prestep.put(batch.prestep, o, localOffsetB);
        o = Prestep.put(batch.prestep, o, localHingeAxisB);
        Prestep.put(batch.prestep, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localOffsetA);
        Prestep.get(batch.prestep, o + 3, localHingeAxisA);
        Prestep.get(batch.prestep, o + 6, localOffsetB);
        Prestep.get(batch.prestep, o + 9, localHingeAxisB);
        Prestep.get(batch.prestep, o + 12, springSettings);
    }

    /** Accumulated impulse layout: ball socket xyz (0-2), hinge xy (3-4). */
    /**
     * Accumulated impulse layout: ball socket xyz (0-2), hinge xy (3-4). Bepu's HingeFunctions as written: the 5x5
     * inverse effective mass in blocks (A: 3x3 ball socket, B: 2x3 off diagonal, D: 2x2 hinge), inverted with
     * Symmetric5x5Wide.Invert (D^-1 and the Schur complement of A) in scalars.
     */
    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Matrix3x3 orientationMatrixA = new Matrix3x3(), orientationMatrixB = new Matrix3x3();
        private final Vector3 local = new Vector3(), localAX = new Vector3(), localAY = new Vector3();
        private final Vector3 offsetA = new Vector3(), offsetB = new Vector3(), hingeAxisA = new Vector3(), hingeAxisB = new Vector3();
        // The hinge jacobian rows (Matrix2x3Wide X and Y).
        private final Vector3 jacobianX = new Vector3(), jacobianY = new Vector3();
        private final Vector3 hingeInertiaAX = new Vector3(), hingeInertiaAY = new Vector3(), hingeInertiaBX = new Vector3(), hingeInertiaBY = new Vector3();
        private final Vector3 crossA = new Vector3(), crossB = new Vector3(), angularImpulse = new Vector3(), scratch = new Vector3(), scratchY = new Vector3();
        private final Symmetric3x3 ballSocketA = new Symmetric3x3(), ballSocketB = new Symmetric3x3(), schur = new Symmetric3x3(), resultA = new Symmetric3x3();
        private final float[] errorAngles = new float[2];
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 5);
        }

        private void computeHingeJacobian(float[] p, int pi) {
            Helpers.buildOrthonormalBasis(Prestep.get(p, pi + 3, local), localAX, localAY);
            Matrix3x3.transform(localAX, orientationMatrixA, jacobianX);
            Matrix3x3.transform(localAY, orientationMatrixA, jacobianY);
        }

        /** Port of HingeFunctions.ApplyImpulse. */
        private void applyImpulse(BodyInertia inertiaA, BodyInertia inertiaB, float x, float y, float z, float hingeX, float hingeY, BodyVelocity velocityA,
                                  BodyVelocity velocityB) {
            velocityA.linear.add(x * inertiaA.inverseMass, y * inertiaA.inverseMass, z * inertiaA.inverseMass);
            // Hinge angular impulse for A: Matrix2x3Wide.Transform(hinge, jacobian).
            float hingeImpulseX = hingeX * jacobianX.x + hingeY * jacobianY.x;
            float hingeImpulseY = hingeX * jacobianX.y + hingeY * jacobianY.y;
            float hingeImpulseZ = hingeX * jacobianX.z + hingeY * jacobianY.z;
            angularImpulse.set(offsetA.y * z - offsetA.z * y + hingeImpulseX, offsetA.z * x - offsetA.x * z + hingeImpulseY, offsetA.x * y - offsetA.y * x + hingeImpulseZ);
            velocityA.angular.add(Symmetric3x3.transform(angularImpulse, inertiaA.inverseInertiaTensor, scratch));
            velocityB.linear.add(-(x * inertiaB.inverseMass), -(y * inertiaB.inverseMass), -(z * inertiaB.inverseMass));
            angularImpulse.set(y * offsetB.z - z * offsetB.y - hingeImpulseX, z * offsetB.x - x * offsetB.z - hingeImpulseY, x * offsetB.y - y * offsetB.x - hingeImpulseZ);
            velocityB.angular.add(Symmetric3x3.transform(angularImpulse, inertiaB.inverseInertiaTensor, scratch));
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            Matrix3x3.createFromQuaternion(poseA.orientation, orientationMatrixA);
            Matrix3x3.transform(Prestep.get(p, pi, local), orientationMatrixA, offsetA);
            Quaternion.transform(Prestep.get(p, pi + 6, local), poseB.orientation, offsetB);
            computeHingeJacobian(p, pi);
            applyImpulse(inertiaA, inertiaB, a[ai], a[ai + 1], a[ai + 2], a[ai + 3], a[ai + 4], wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            Matrix3x3.createFromQuaternion(poseA.orientation, orientationMatrixA);
            Matrix3x3.createFromQuaternion(poseB.orientation, orientationMatrixB);
            Matrix3x3.transform(Prestep.get(p, pi, local), orientationMatrixA, offsetA);
            Matrix3x3.transform(Prestep.get(p, pi + 3, local), orientationMatrixA, hingeAxisA);
            Matrix3x3.transform(Prestep.get(p, pi + 6, local), orientationMatrixB, offsetB);
            Matrix3x3.transform(Prestep.get(p, pi + 9, local), orientationMatrixB, hingeAxisB);
            computeHingeJacobian(p, pi);

            // A block: ball socket.
            Symmetric3x3.skewSandwich(offsetA, inertiaA.inverseInertiaTensor, ballSocketA);
            Symmetric3x3.skewSandwich(offsetB, inertiaB.inverseInertiaTensor, ballSocketB);
            float linearContribution = inertiaA.inverseMass + inertiaB.inverseMass;
            float aXX = ballSocketA.xx + ballSocketB.xx + linearContribution;
            float aYX = ballSocketA.yx + ballSocketB.yx;
            float aYY = ballSocketA.yy + ballSocketB.yy + linearContribution;
            float aZX = ballSocketA.zx + ballSocketB.zx;
            float aZY = ballSocketA.zy + ballSocketB.zy;
            float aZZ = ballSocketA.zz + ballSocketB.zz + linearContribution;
            // D block: hinge (Symmetric3x3Wide.MultiplyWithoutOverlap(jacobian, I), Symmetric2x2Wide.CompleteMatrixSandwich).
            Symmetric3x3.transform(jacobianX, inertiaA.inverseInertiaTensor, hingeInertiaAX);
            Symmetric3x3.transform(jacobianY, inertiaA.inverseInertiaTensor, hingeInertiaAY);
            Symmetric3x3.transform(jacobianX, inertiaB.inverseInertiaTensor, hingeInertiaBX);
            Symmetric3x3.transform(jacobianY, inertiaB.inverseInertiaTensor, hingeInertiaBY);
            float dXX = hingeInertiaAX.dot(jacobianX) + hingeInertiaBX.dot(jacobianX);
            float dYX = hingeInertiaAY.dot(jacobianX) + hingeInertiaBY.dot(jacobianX);
            float dYY = hingeInertiaAY.dot(jacobianY) + hingeInertiaBY.dot(jacobianY);
            // B block rows: hingeInertia x offset, summed over both bodies.
            crossA.cross(hingeInertiaAX, offsetA);
            crossB.cross(hingeInertiaBX, offsetB);
            float bXX = crossA.x + crossB.x, bXY = crossA.y + crossB.y, bXZ = crossA.z + crossB.z;
            crossA.cross(hingeInertiaAY, offsetA);
            crossB.cross(hingeInertiaBY, offsetB);
            float bYX = crossA.x + crossB.x, bYY = crossA.y + crossB.y, bYZ = crossA.z + crossB.z;

            // Symmetric5x5Wide.Invert.
            float denominator = 1f / (dYX * dYX - dXX * dYY);
            float invDXX = -dYY * denominator, invDYX = dYX * denominator, invDYY = -dXX * denominator;
            // bTInvD = Symmetric2x2Wide.MultiplyTransposed(b, invD).
            float tXX = bXX * invDXX + bYX * invDYX, tXY = bXY * invDXX + bYY * invDYX, tXZ = bXZ * invDXX + bYZ * invDYX;
            float tYX = bXX * invDYX + bYX * invDYY, tYY = bXY * invDYX + bYY * invDYY, tYZ = bXZ * invDYX + bYZ * invDYY;
            // A - Symmetric3x3Wide.CompleteMatrixSandwich(bTInvD, b), inverted.
            schur.set(aXX - (tXX * bXX + tYX * bYX),
                    aYX - (tXY * bXX + tYY * bYX), aYY - (tXY * bXY + tYY * bYY),
                    aZX - (tXZ * bXX + tYZ * bYX), aZY - (tXZ * bXY + tYZ * bYY), aZZ - (tXZ * bXZ + tYZ * bYZ));
            Symmetric3x3.invert(schur, resultA);
            float rXX = resultA.xx, rYX = resultA.yx, rYY = resultA.yy, rZX = resultA.zx, rZY = resultA.zy, rZZ = resultA.zz;
            // negatedResultBT = Symmetric3x3Wide.MultiplyByTransposed(resultA, bTInvD).
            float nXX = rXX * tXX + rYX * tXY + rZX * tXZ, nYX = rXX * tYX + rYX * tYY + rZX * tYZ;
            float nXY = rYX * tXX + rYY * tXY + rZY * tXZ, nYY = rYX * tYX + rYY * tYY + rZY * tYZ;
            float nXZ = rZX * tXX + rZY * tXY + rZZ * tXZ, nYZ = rZX * tYX + rZY * tYY + rZZ * tYZ;
            float eBXX = -nXX, eBXY = -nXY, eBXZ = -nXZ, eBYX = -nYX, eBYY = -nYY, eBYZ = -nYZ;
            // D = Symmetric2x2Wide.CompleteMatrixSandwich(bTInvD, negatedResultBT) + invD.
            float eDXX = (tXX * nXX + tXY * nXY + tXZ * nXZ) + invDXX;
            float eDYX = (tYX * nXX + tYY * nXY + tYZ * nXZ) + invDYX;
            float eDYY = (tYX * nYX + tYY * nYY + tYZ * nYZ) + invDYY;

            softness.spring(p[pi + 12], p[pi + 13], dt);
            float positionErrorToVelocity = softness.positionErrorToVelocity;
            float errorX = poseB.position.x - poseA.position.x + offsetB.x - offsetA.x;
            float errorY = poseB.position.y - poseA.position.y + offsetB.y - offsetA.y;
            float errorZ = poseB.position.z - poseA.position.z + offsetB.z - offsetA.z;
            AngularHinge.getErrorAngles(hingeAxisA, hingeAxisB, jacobianX, jacobianY, scratch, scratchY, errorAngles);
            float hingeBiasX = errorAngles[0] * -positionErrorToVelocity;
            float hingeBiasY = errorAngles[1] * -positionErrorToVelocity;

            Vector3 wA = wsvA.angular, wB = wsvB.angular, vA = wsvA.linear, vB = wsvB.linear;
            float csvX = (wA.y * offsetA.z - wA.z * offsetA.y + (offsetB.y * wB.z - offsetB.z * wB.y)) + (vA.x - vB.x);
            float csvY = (wA.z * offsetA.x - wA.x * offsetA.z + (offsetB.z * wB.x - offsetB.x * wB.z)) + (vA.y - vB.y);
            float csvZ = (wA.x * offsetA.y - wA.y * offsetA.x + (offsetB.x * wB.y - offsetB.y * wB.x)) + (vA.z - vB.z);
            csvX = errorX * positionErrorToVelocity - csvX;
            csvY = errorY * positionErrorToVelocity - csvY;
            csvZ = errorZ * positionErrorToVelocity - csvZ;
            // Matrix2x3Wide.TransformByTransposeWithoutOverlap for each body.
            float hingeCSVX = hingeBiasX - (wA.dot(jacobianX) - wB.dot(jacobianX));
            float hingeCSVY = hingeBiasY - (wA.dot(jacobianY) - wB.dot(jacobianY));

            // Symmetric5x5Wide.TransformWithoutOverlap, then softness.
            float effectiveMassCFMScale = softness.effectiveMassCFMScale, softnessImpulseScale = softness.softnessImpulseScale;
            float csiX = (csvX * rXX + csvY * rYX + csvZ * rZX + hingeCSVX * eBXX + hingeCSVY * eBYX) * effectiveMassCFMScale - a[ai] * softnessImpulseScale;
            float csiY = (csvX * rYX + csvY * rYY + csvZ * rZY + hingeCSVX * eBXY + hingeCSVY * eBYY) * effectiveMassCFMScale - a[ai + 1] * softnessImpulseScale;
            float csiZ = (csvX * rZX + csvY * rZY + csvZ * rZZ + hingeCSVX * eBXZ + hingeCSVY * eBYZ) * effectiveMassCFMScale - a[ai + 2] * softnessImpulseScale;
            float csiHX = (csvX * eBXX + csvY * eBXY + csvZ * eBXZ + hingeCSVX * eDXX + hingeCSVY * eDYX) * effectiveMassCFMScale - a[ai + 3] * softnessImpulseScale;
            float csiHY = (csvX * eBYX + csvY * eBYY + csvZ * eBYZ + hingeCSVX * eDYX + hingeCSVY * eDYY) * effectiveMassCFMScale - a[ai + 4] * softnessImpulseScale;
            a[ai] += csiX;
            a[ai + 1] += csiY;
            a[ai + 2] += csiZ;
            a[ai + 3] += csiHX;
            a[ai + 4] += csiHY;
            applyImpulse(inertiaA, inertiaB, csiX, csiY, csiZ, csiHX, csiHY, wsvA, wsvB);
        }
    }
}
