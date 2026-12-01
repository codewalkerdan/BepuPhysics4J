package com.codewalker.bepu.physics;

import com.codewalker.bepu.utilities.MathHelper;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Static integration helpers. Port of BepuPhysics.PoseIntegration (scalar lane versions of the wide functions). */
public final class PoseIntegration {
    private PoseIntegration() {
    }

    /** I^-1 = R^T * Ilocal^-1 * R */
    public static Symmetric3x3 rotateInverseInertia(Symmetric3x3 localInverseInertiaTensor, Quaternion orientation, Symmetric3x3 rotatedInverseInertiaTensor) {
        Matrix3x3 orientationMatrix = Matrix3x3.createFromQuaternion(orientation);
        return Symmetric3x3.rotationSandwich(orientationMatrix, localInverseInertiaTensor, rotatedInverseInertiaTensor);
    }

    public static Symmetric3x3 rotateInverseInertia(Symmetric3x3 localInverseInertiaTensor, Quaternion orientation, Matrix3x3 scratch, Symmetric3x3 rotatedInverseInertiaTensor) {
        Matrix3x3.createFromQuaternion(orientation, scratch);
        return Symmetric3x3.rotationSandwich(scratch, localInverseInertiaTensor, rotatedInverseInertiaTensor);
    }

    /**
     * Integrates an orientation by angular velocity over dt. Port of bepu's scalar {@code PoseIntegration.Integrate}
     * (normalizes by dividing by the norm). Result may alias orientation.
     */
    public static Quaternion integrate(Quaternion orientation, Vector3 angularVelocity, float dt, Quaternion integratedOrientation) {
        float speed = angularVelocity.length();
        if (speed > 1e-15f) {
            float halfAngle = speed * dt * 0.5f;
            float s = MathHelper.sin(halfAngle) / speed;
            float qx = angularVelocity.x * s, qy = angularVelocity.y * s, qz = angularVelocity.z * s;
            float qw = MathHelper.cos(halfAngle);
            float ox = orientation.x, oy = orientation.y, oz = orientation.z, ow = orientation.w;
            // concatenate(orientation, q)
            float rx = ow * qx + ox * qw + oz * qy - oy * qz;
            float ry = ow * qy + oy * qw + ox * qz - oz * qx;
            float rz = ow * qz + oz * qw + oy * qx - ox * qy;
            float rw = ow * qw - ox * qx - oy * qy - oz * qz;
            // QuaternionEx.Normalize: Vector4 division by the length (the dot product sums pairs, like dpps).
            float length = (float) Math.sqrt((rx * rx + ry * ry) + (rz * rz + rw * rw));
            integratedOrientation.set(rx / length, ry / length, rz / length, rw / length);
        } else {
            integratedOrientation.set(orientation);
        }
        return integratedOrientation;
    }

    /**
     * Port of bepu's wide {@code PoseIntegration.Integrate(QuaternionWide, Vector3Wide, Vector<float> halfDt)}, one lane:
     * the same rotation as {@link #integrate(Quaternion, Vector3, float, Quaternion)} with dt = 2 * halfDt, but
     * normalized by multiplying with the inverse norm. Used by the pose integrator and sweep sampling. Result may alias start.
     */
    public static Quaternion integrateHalfDt(Quaternion start, Vector3 angularVelocity, float halfDt, Quaternion integrated) {
        float speed = angularVelocity.length();
        if (speed > 1e-15f) {
            float halfAngle = speed * halfDt;
            float scale = MathHelper.sin(halfAngle) / speed;
            float qx = angularVelocity.x * scale, qy = angularVelocity.y * scale, qz = angularVelocity.z * scale;
            float qw = MathHelper.cos(halfAngle);
            float ox = start.x, oy = start.y, oz = start.z, ow = start.w;
            float rx = ow * qx + ox * qw + oz * qy - oy * qz;
            float ry = ow * qy + oy * qw + ox * qz - oz * qx;
            float rz = ow * qz + oz * qw + oy * qx - ox * qy;
            float rw = ow * qw - ox * qx - oy * qy - oz * qz;
            float inverseNorm = 1f / (float) Math.sqrt(rx * rx + ry * ry + rz * rz + rw * rw);
            integrated.set(rx * inverseNorm, ry * inverseNorm, rz * inverseNorm, rw * inverseNorm);
        } else {
            integrated.set(start);
        }
        return integrated;
    }

    public static void integrate(RigidPose pose, BodyVelocity velocity, float dt, RigidPose integratedPose) {
        integratedPose.position.addScaled(pose.position, velocity.linear, dt);
        integrate(pose.orientation, velocity.angular, dt, integratedPose.orientation);
    }

    static void fallbackIfInertiaIncompatible(float previousX, float previousY, float previousZ, Vector3 angularVelocity) {
        float inf = Float.POSITIVE_INFINITY;
        boolean useNewVelocity = Math.abs(angularVelocity.x) < inf && Math.abs(angularVelocity.y) < inf && Math.abs(angularVelocity.z) < inf;
        if (!useNewVelocity)
            angularVelocity.set(previousX, previousY, previousZ);
    }

    public static void integrateAngularVelocityConserveMomentum(Quaternion previousOrientation, Symmetric3x3 localInverseInertia, Symmetric3x3 worldInverseInertia, Vector3 angularVelocity) {
        Matrix3x3 previousOrientationMatrix = Matrix3x3.createFromQuaternion(previousOrientation);
        Vector3 localPreviousAngularVelocity = Matrix3x3.transformTranspose(angularVelocity, previousOrientationMatrix, new Vector3());
        Symmetric3x3 localInertiaTensor = Symmetric3x3.invert(localInverseInertia, new Symmetric3x3());
        Vector3 localAngularMomentum = Symmetric3x3.transform(localPreviousAngularVelocity, localInertiaTensor, new Vector3());
        Vector3 angularMomentum = Matrix3x3.transform(localAngularMomentum, previousOrientationMatrix, new Vector3());
        float px = angularVelocity.x, py = angularVelocity.y, pz = angularVelocity.z;
        Symmetric3x3.transform(angularMomentum, worldInverseInertia, angularVelocity);
        fallbackIfInertiaIncompatible(px, py, pz, angularVelocity);
    }

    public static void integrateAngularVelocityConserveMomentumWithGyroscopicTorque(Quaternion orientation, Symmetric3x3 localInverseInertia, Vector3 angularVelocity, float dt) {
        Matrix3x3 orientationMatrix = Matrix3x3.createFromQuaternion(orientation);
        Vector3 localAngularVelocity = Matrix3x3.transformTranspose(angularVelocity, orientationMatrix, new Vector3());
        Symmetric3x3 localInertiaTensor = Symmetric3x3.invert(localInverseInertia, new Symmetric3x3());
        Vector3 localAngularMomentum = Symmetric3x3.transform(localAngularVelocity, localInertiaTensor, new Vector3());
        Vector3 residual = new Vector3().cross(localAngularMomentum, localAngularVelocity).scale(dt);
        Matrix3x3 skewMomentum = Matrix3x3.createCrossProduct(localAngularMomentum, new Matrix3x3());
        Matrix3x3 skewVelocity = Matrix3x3.createCrossProduct(localAngularVelocity, new Matrix3x3());
        Matrix3x3 transformedSkewVelocity = Symmetric3x3.multiply(skewVelocity, localInertiaTensor, new Matrix3x3());
        Matrix3x3 change = Matrix3x3.subtract(transformedSkewVelocity, skewMomentum, new Matrix3x3());
        Matrix3x3.scale(change, dt, change);
        // jacobian = localInertiaTensor + change
        Matrix3x3 jacobian = new Matrix3x3();
        jacobian.x.set(localInertiaTensor.xx + change.x.x, localInertiaTensor.yx + change.x.y, localInertiaTensor.zx + change.x.z);
        jacobian.y.set(localInertiaTensor.yx + change.y.x, localInertiaTensor.yy + change.y.y, localInertiaTensor.zy + change.y.z);
        jacobian.z.set(localInertiaTensor.zx + change.z.x, localInertiaTensor.zy + change.z.y, localInertiaTensor.zz + change.z.z);
        Matrix3x3 inverseJacobian = Matrix3x3.invert(jacobian, new Matrix3x3());
        Vector3 newtonStep = Matrix3x3.transform(residual, inverseJacobian, new Vector3());
        localAngularVelocity.sub(newtonStep);
        float px = angularVelocity.x, py = angularVelocity.y, pz = angularVelocity.z;
        Matrix3x3.transform(localAngularVelocity, orientationMatrix, angularVelocity);
        fallbackIfInertiaIncompatible(px, py, pz, angularVelocity);
    }

    /** Port of BoundingBoxHelpers.GetAngularBoundsExpansion. */
    public static float getAngularBoundsExpansion(float angularSpeed, float dt, float maximumRadius, float maximumAngularExpansion) {
        float a = Math.min(angularSpeed * dt, (float) Math.PI / 3f);
        float a2 = a * a;
        float a4 = a2 * a2;
        float a6 = a4 * a2;
        float cosAngleMinusOne = a2 * (-1f / 2f) + a4 * (1f / 24f) - a6 * (1f / 720f);
        return Math.min(maximumAngularExpansion, (float) Math.sqrt(-2f * maximumRadius * maximumRadius * cosAngleMinusOne));
    }
}
