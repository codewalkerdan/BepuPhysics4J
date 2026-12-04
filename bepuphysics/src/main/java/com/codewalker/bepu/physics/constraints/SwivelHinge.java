package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Ball socket plus angular swivel hinge solved together (4 degrees of freedom), like a wheel's suspension hinge.
 * Port of BepuPhysics.Constraints.SwivelHinge.
 */
public final class SwivelHinge implements IConstraintDescription {
    public static final int TYPE_ID = 46;
    static final int PRESTEP_STRIDE = 14;

    public final Vector3 localOffsetA = new Vector3();
    public final Vector3 localSwivelAxisA = new Vector3();
    public final Vector3 localOffsetB = new Vector3();
    public final Vector3 localHingeAxisB = new Vector3();
    public final SpringSettings springSettings = new SpringSettings();

    public SwivelHinge() {
    }

    public SwivelHinge(Vector3 localOffsetA, Vector3 localSwivelAxisA, Vector3 localOffsetB, Vector3 localHingeAxisB, SpringSettings springSettings) {
        this.localOffsetA.set(localOffsetA);
        this.localSwivelAxisA.set(localSwivelAxisA);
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
        o = Prestep.put(batch.prestep, o, localSwivelAxisA);
        o = Prestep.put(batch.prestep, o, localOffsetB);
        o = Prestep.put(batch.prestep, o, localHingeAxisB);
        Prestep.put(batch.prestep, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localOffsetA);
        Prestep.get(batch.prestep, o + 3, localSwivelAxisA);
        Prestep.get(batch.prestep, o + 6, localOffsetB);
        Prestep.get(batch.prestep, o + 9, localHingeAxisB);
        Prestep.get(batch.prestep, o + 12, springSettings);
    }

    /** Accumulated impulse layout: ball socket xyz (0-2), swivel hinge (3). */
    /**
     * Accumulated impulse layout: ball socket xyz (0-2), swivel hinge (3). Bepu's SwivelHingeFunctions as written: the
     * 4x4 inverse effective mass from its 3x3 ball socket block, the 3x1 off diagonal block and the angular term,
     * inverted with Symmetric4x4Wide.InvertWithoutOverlap (in scalars).
     */
    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final Matrix3x3 orientationMatrixA = new Matrix3x3(), orientationMatrixB = new Matrix3x3();
        private final Vector3 local = new Vector3(), offsetA = new Vector3(), offsetB = new Vector3(), swivelAxis = new Vector3(), hingeAxis = new Vector3();
        private final Vector3 jacobian = new Vector3(), inertiaJacobianA = new Vector3(), inertiaJacobianB = new Vector3();
        private final Vector3 offDiagonalA = new Vector3(), offDiagonalB = new Vector3(), angularImpulse = new Vector3(), scratch = new Vector3();
        private final Symmetric3x3 ballSocketA = new Symmetric3x3(), ballSocketB = new Symmetric3x3();
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 4);
        }

        /** Port of SwivelHingeFunctions.ComputeJacobian. */
        private void computeJacobian(float[] p, int pi, RigidPose poseA, RigidPose poseB) {
            Matrix3x3.createFromQuaternion(poseA.orientation, orientationMatrixA);
            Matrix3x3.createFromQuaternion(poseB.orientation, orientationMatrixB);
            Matrix3x3.transform(Prestep.get(p, pi, local), orientationMatrixA, offsetA);
            Matrix3x3.transform(Prestep.get(p, pi + 3, local), orientationMatrixA, swivelAxis);
            Matrix3x3.transform(Prestep.get(p, pi + 6, local), orientationMatrixB, offsetB);
            Matrix3x3.transform(Prestep.get(p, pi + 9, local), orientationMatrixB, hingeAxis);
            jacobian.cross(swivelAxis, hingeAxis);
            if (jacobian.lengthSquared() < 1e-3f)
                jacobian.set(hingeAxis);
        }

        /** Port of SwivelHingeFunctions.ApplyImpulse. */
        private void applyImpulse(BodyInertia inertiaA, BodyInertia inertiaB, float x, float y, float z, float w, BodyVelocity velocityA, BodyVelocity velocityB) {
            velocityA.linear.add(x * inertiaA.inverseMass, y * inertiaA.inverseMass, z * inertiaA.inverseMass);
            // offsetA x ballSocket + jacobian * w.
            angularImpulse.set(offsetA.y * z - offsetA.z * y + jacobian.x * w, offsetA.z * x - offsetA.x * z + jacobian.y * w,
                    offsetA.x * y - offsetA.y * x + jacobian.z * w);
            velocityA.angular.add(Symmetric3x3.transform(angularImpulse, inertiaA.inverseInertiaTensor, scratch));
            velocityB.linear.add(-(x * inertiaB.inverseMass), -(y * inertiaB.inverseMass), -(z * inertiaB.inverseMass));
            // ballSocket x offsetB - jacobian * w.
            angularImpulse.set(y * offsetB.z - z * offsetB.y - jacobian.x * w, z * offsetB.x - x * offsetB.z - jacobian.y * w,
                    x * offsetB.y - y * offsetB.x - jacobian.z * w);
            velocityB.angular.add(Symmetric3x3.transform(angularImpulse, inertiaB.inverseInertiaTensor, scratch));
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            computeJacobian(p, pi, poseA, poseB);
            applyImpulse(inertiaA, inertiaB, a[ai], a[ai + 1], a[ai + 2], a[ai + 3], wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            computeJacobian(p, pi, poseA, poseB);
            Symmetric3x3.skewSandwich(offsetA, inertiaA.inverseInertiaTensor, ballSocketA);
            Symmetric3x3.skewSandwich(offsetB, inertiaB.inverseInertiaTensor, ballSocketB);
            float linearContribution = inertiaA.inverseMass + inertiaB.inverseMass;
            float mXX = ballSocketA.xx + ballSocketB.xx + linearContribution;
            float mYX = ballSocketA.yx + ballSocketB.yx;
            float mYY = ballSocketA.yy + ballSocketB.yy + linearContribution;
            float mZX = ballSocketA.zx + ballSocketB.zx;
            float mZY = ballSocketA.zy + ballSocketB.zy;
            float mZZ = ballSocketA.zz + ballSocketB.zz + linearContribution;
            Symmetric3x3.transform(jacobian, inertiaA.inverseInertiaTensor, inertiaJacobianA);
            Symmetric3x3.transform(jacobian, inertiaB.inverseInertiaTensor, inertiaJacobianB);
            float mWW = inertiaJacobianA.dot(jacobian) + inertiaJacobianB.dot(jacobian);
            offDiagonalA.cross(inertiaJacobianA, offsetA);
            offDiagonalB.cross(inertiaJacobianB, offsetB);
            float mWX = offDiagonalA.x + offDiagonalB.x, mWY = offDiagonalA.y + offDiagonalB.y, mWZ = offDiagonalA.z + offDiagonalB.z;

            // Symmetric4x4Wide.InvertWithoutOverlap.
            float s0 = mXX * mYY - mYX * mYX;
            float s1 = mXX * mZY - mYX * mZX;
            float s2 = mXX * mWY - mYX * mWX;
            float s3 = mYX * mZY - mYY * mZX;
            float s4 = mYX * mWY - mYY * mWX;
            float s5 = mZX * mWY - mZY * mWX;
            float c5 = mZZ * mWW - mWZ * mWZ;
            float c4 = mZY * mWW - mWY * mWZ;
            float c3 = mZY * mWZ - mWY * mZZ;
            float c2 = mZX * mWW - mWX * mWZ;
            float c1 = mZX * mWZ - mWX * mZZ;
            float inverseDeterminant = 1f / (s0 * c5 - s1 * c4 + s2 * c3 + s3 * c2 - s4 * c1 + s5 * s5);
            float eXX = (mYY * c5 - mZY * c4 + mWY * c3) * inverseDeterminant;
            float eYX = (-mYX * c5 + mZY * c2 - mWY * c1) * inverseDeterminant;
            float eYY = (mXX * c5 - mZX * c2 + mWX * c1) * inverseDeterminant;
            float eZX = (mYX * c4 - mYY * c2 + mWY * s5) * inverseDeterminant;
            float eZY = (-mXX * c4 + mYX * c2 - mWX * s5) * inverseDeterminant;
            float eZZ = (mWX * s4 - mWY * s2 + mWW * s0) * inverseDeterminant;
            float eWX = (-mYX * c3 + mYY * c1 - mZY * s5) * inverseDeterminant;
            float eWY = (mXX * c3 - mYX * c1 + mZX * s5) * inverseDeterminant;
            float eWZ = (-mWX * s3 + mWY * s1 - mWZ * s0) * inverseDeterminant;
            float eWW = (mZX * s3 - mZY * s1 + mZZ * s0) * inverseDeterminant;

            softness.spring(p[pi + 12], p[pi + 13], dt);
            float positionErrorToVelocity = softness.positionErrorToVelocity;
            float errorX = poseB.position.x - poseA.position.x + offsetB.x - offsetA.x;
            float errorY = poseB.position.y - poseA.position.y + offsetB.y - offsetA.y;
            float errorZ = poseB.position.z - poseA.position.z + offsetB.z - offsetA.z;
            float biasW = positionErrorToVelocity * -hingeAxis.dot(swivelAxis);

            Vector3 wA = wsvA.angular, wB = wsvB.angular, vA = wsvA.linear, vB = wsvB.linear;
            // (wA x offsetA + offsetB x wB) + (vA - vB), and the swivel hinge row.
            float csvX = (wA.y * offsetA.z - wA.z * offsetA.y + (offsetB.y * wB.z - offsetB.z * wB.y)) + (vA.x - vB.x);
            float csvY = (wA.z * offsetA.x - wA.x * offsetA.z + (offsetB.z * wB.x - offsetB.x * wB.z)) + (vA.y - vB.y);
            float csvZ = (wA.x * offsetA.y - wA.y * offsetA.x + (offsetB.x * wB.y - offsetB.y * wB.x)) + (vA.z - vB.z);
            float csvW = jacobian.dot(wA) - jacobian.dot(wB);
            csvX = errorX * positionErrorToVelocity - csvX;
            csvY = errorY * positionErrorToVelocity - csvY;
            csvZ = errorZ * positionErrorToVelocity - csvZ;
            csvW = biasW - csvW;

            // Symmetric4x4Wide.TransformWithoutOverlap, then softness.
            float effectiveMassCFMScale = softness.effectiveMassCFMScale, softnessImpulseScale = softness.softnessImpulseScale;
            float csiX = (csvX * eXX + csvY * eYX + csvZ * eZX + csvW * eWX) * effectiveMassCFMScale - a[ai] * softnessImpulseScale;
            float csiY = (csvX * eYX + csvY * eYY + csvZ * eZY + csvW * eWY) * effectiveMassCFMScale - a[ai + 1] * softnessImpulseScale;
            float csiZ = (csvX * eZX + csvY * eZY + csvZ * eZZ + csvW * eWZ) * effectiveMassCFMScale - a[ai + 2] * softnessImpulseScale;
            float csiW = (csvX * eWX + csvY * eWY + csvZ * eWZ + csvW * eWW) * effectiveMassCFMScale - a[ai + 3] * softnessImpulseScale;
            a[ai] += csiX;
            a[ai + 1] += csiY;
            a[ai + 2] += csiZ;
            a[ai + 3] += csiW;
            applyImpulse(inertiaA, inertiaB, csiX, csiY, csiZ, csiW, wsvA, wsvB);
        }
    }
}
