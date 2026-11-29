package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Scalar ports of the shared helpers used by constraint functions: InequalityHelpers, the softness computations of
 * SpringSettingsWide/MotorSettingsWide, ServoSettingsWide bias/clamp functions and BallSocketShared.
 * Methods writing several outputs use small result holders owned by the caller.
 */
public final class ConstraintMath {
    private ConstraintMath() {
    }

    /** Softness terms shared by springs and motors. */
    public static final class Softness {
        public float positionErrorToVelocity;
        public float effectiveMassCFMScale;
        public float softnessImpulseScale;
        /** Only written by motor and servo computations. */
        public float maximumImpulse;

        public Softness spring(float angularFrequency, float twiceDampingRatio, float dt) {
            float angularFrequencyDt = angularFrequency * dt;
            positionErrorToVelocity = angularFrequency / (angularFrequencyDt + twiceDampingRatio);
            float extra = 1f / (angularFrequencyDt * (angularFrequencyDt + twiceDampingRatio));
            effectiveMassCFMScale = 1f / (1f + extra);
            softnessImpulseScale = extra * effectiveMassCFMScale;
            return this;
        }

        /** Port of MotorSettingsWide.ComputeSoftness. */
        public Softness motor(float maximumForce, float damping, float dt) {
            float dtd = dt * damping;
            maximumImpulse = maximumForce * dt;
            softnessImpulseScale = 1f / (dtd + 1f);
            effectiveMassCFMScale = dtd * softnessImpulseScale;
            return this;
        }
    }

    /** Port of InequalityHelpers.ComputeBiasVelocity. */
    public static float inequalityBiasVelocity(float error, float positionErrorToVelocity, float inverseDt) {
        return Math.min(error * inverseDt, error * positionErrorToVelocity);
    }

    /** Port of ServoSettingsWide.ComputeClampedBiasVelocity for a scalar error. */
    public static float servoBiasVelocity(float error, float positionErrorToVelocity, float maximumSpeed, float baseSpeedSetting, float inverseDt) {
        float baseSpeed = Math.min(baseSpeedSetting, Math.abs(error) * inverseDt);
        float biasVelocity = error * positionErrorToVelocity;
        return biasVelocity < 0
                ? Math.max(-maximumSpeed, Math.min(-baseSpeed, biasVelocity))
                : Math.min(maximumSpeed, Math.max(baseSpeed, biasVelocity));
    }

    /** Port of ServoSettingsWide.ComputeClampedBiasVelocity for a vector error given as axis and length. */
    public static Vector3 servoBiasVelocity(Vector3 errorAxis, float errorLength, float positionErrorToVelocity, float maximumSpeed, float baseSpeedSetting,
                                            float inverseDt, Vector3 clampedBiasVelocity) {
        float baseSpeed = Math.min(baseSpeedSetting, errorLength * inverseDt);
        float unclampedBiasSpeed = errorLength * positionErrorToVelocity;
        float targetSpeed = Math.max(baseSpeed, unclampedBiasSpeed);
        float scale = targetSpeed < 1e-10f ? 1 : Math.min(1, maximumSpeed / targetSpeed);
        return clampedBiasVelocity.scale(errorAxis, scale * unclampedBiasSpeed);
    }

    /** Port of ServoSettingsWide.ComputeClampedBiasVelocity for a vector error. Alias-safe. */
    public static Vector3 servoBiasVelocity(Vector3 error, float positionErrorToVelocity, float maximumSpeed, float baseSpeed, float inverseDt, Vector3 clampedBiasVelocity) {
        float errorLength = error.length();
        float inverseLength = errorLength < 1e-10f ? 0 : 1f / errorLength;
        float ex = error.x * inverseLength, ey = error.y * inverseLength, ez = error.z * inverseLength;
        clampedBiasVelocity.set(ex, ey, ez);
        return servoBiasVelocity(clampedBiasVelocity, errorLength, positionErrorToVelocity, maximumSpeed, baseSpeed, inverseDt, clampedBiasVelocity);
    }

    /**
     * Port of ServoSettingsWide.ClampImpulse (scalar). Updates {@code accumulated[index]} and returns the clamped corrective impulse.
     */
    public static float clampImpulse(float maximumImpulse, float[] accumulated, int index, float csi) {
        float previous = accumulated[index];
        float next = Math.max(-maximumImpulse, Math.min(maximumImpulse, previous + csi));
        accumulated[index] = next;
        return next - previous;
    }

    /** Port of ServoSettingsWide.ClampImpulse (3 component, clamps the magnitude). csi is updated in place. */
    public static void clampImpulse(float maximumImpulse, float[] accumulated, int index, Vector3 csi) {
        float px = accumulated[index], py = accumulated[index + 1], pz = accumulated[index + 2];
        float ax = px + csi.x, ay = py + csi.y, az = pz + csi.z;
        float magnitude = (float) Math.sqrt(ax * ax + ay * ay + az * az);
        float scale = Math.abs(magnitude) < 1e-10f ? 1 : Math.min(maximumImpulse / magnitude, 1);
        ax *= scale;
        ay *= scale;
        az *= scale;
        accumulated[index] = ax;
        accumulated[index + 1] = ay;
        accumulated[index + 2] = az;
        csi.set(ax - px, ay - py, az - pz);
    }

    /** Port of ServoSettingsWide.ClampImpulse (2 component). csi holds {x, y} and is updated in place. */
    public static void clampImpulse2(float maximumImpulse, float[] accumulated, int index, float[] csi) {
        float px = accumulated[index], py = accumulated[index + 1];
        float ax = px + csi[0], ay = py + csi[1];
        float magnitude = (float) Math.sqrt(ax * ax + ay * ay);
        float scale = Math.abs(magnitude) < 1e-10f ? 1 : Math.min(maximumImpulse / magnitude, 1);
        ax *= scale;
        ay *= scale;
        accumulated[index] = ax;
        accumulated[index + 1] = ay;
        csi[0] = ax - px;
        csi[1] = ay - py;
    }

    /** Port of InequalityHelpers.ClampPositive. Returns the clamped corrective impulse. */
    public static float clampPositive(float[] accumulated, int index, float csi) {
        float previous = accumulated[index];
        float next = Math.max(0, previous + csi);
        accumulated[index] = next;
        return next - previous;
    }

    // ---- BallSocketShared ----

    /** Port of BallSocketShared.ComputeEffectiveMass. */
    public static Symmetric3x3 ballSocketEffectiveMass(BodyInertia inertiaA, BodyInertia inertiaB, Vector3 offsetA, Vector3 offsetB,
                                                       float effectiveMassCFMScale, Symmetric3x3 scratch, Symmetric3x3 effectiveMass) {
        Symmetric3x3.skewSandwich(offsetA, inertiaA.inverseInertiaTensor, effectiveMass);
        Symmetric3x3.skewSandwich(offsetB, inertiaB.inverseInertiaTensor, scratch);
        Symmetric3x3.add(effectiveMass, scratch, effectiveMass);
        float linear = inertiaA.inverseMass + inertiaB.inverseMass;
        effectiveMass.xx += linear;
        effectiveMass.yy += linear;
        effectiveMass.zz += linear;
        Symmetric3x3.invert(effectiveMass, effectiveMass);
        return Symmetric3x3.scale(effectiveMass, effectiveMassCFMScale, effectiveMass);
    }

    /** Port of BallSocketShared.ApplyImpulse. Uses {@code scratch} as temporary storage. */
    public static void ballSocketApplyImpulse(BodyVelocity velocityA, BodyVelocity velocityB, Vector3 offsetA, Vector3 offsetB,
                                              BodyInertia inertiaA, BodyInertia inertiaB, float ix, float iy, float iz, Vector3 scratch) {
        // A: angular += I_A * (offsetA x impulse), linear += impulse * invMassA
        scratch.set(offsetA.y * iz - offsetA.z * iy, offsetA.z * ix - offsetA.x * iz, offsetA.x * iy - offsetA.y * ix);
        Symmetric3x3.transform(scratch, inertiaA.inverseInertiaTensor, scratch);
        velocityA.angular.add(scratch);
        velocityA.linear.add(ix * inertiaA.inverseMass, iy * inertiaA.inverseMass, iz * inertiaA.inverseMass);
        // B: angular += I_B * (impulse x offsetB), linear -= impulse * invMassB
        scratch.set(iy * offsetB.z - iz * offsetB.y, iz * offsetB.x - ix * offsetB.z, ix * offsetB.y - iy * offsetB.x);
        Symmetric3x3.transform(scratch, inertiaB.inverseInertiaTensor, scratch);
        velocityB.angular.add(scratch);
        velocityB.linear.add(-ix * inertiaB.inverseMass, -iy * inertiaB.inverseMass, -iz * inertiaB.inverseMass);
    }

    /**
     * Port of BallSocketShared.ComputeCorrectiveImpulse: csi = effectiveMass * (bias - csv) - accumulated * softness.
     * Writes the corrective impulse into {@code csi}.
     */
    public static void ballSocketCorrectiveImpulse(BodyVelocity velocityA, BodyVelocity velocityB, Vector3 offsetA, Vector3 offsetB, Vector3 biasVelocity,
                                                   Symmetric3x3 effectiveMass, float softnessImpulseScale, float[] accumulated, int index, Vector3 csi) {
        Vector3 wa = velocityA.angular, wb = velocityB.angular;
        float cx = velocityA.linear.x - velocityB.linear.x + (wa.y * offsetA.z - wa.z * offsetA.y) + (offsetB.y * wb.z - offsetB.z * wb.y);
        float cy = velocityA.linear.y - velocityB.linear.y + (wa.z * offsetA.x - wa.x * offsetA.z) + (offsetB.z * wb.x - offsetB.x * wb.z);
        float cz = velocityA.linear.z - velocityB.linear.z + (wa.x * offsetA.y - wa.y * offsetA.x) + (offsetB.x * wb.y - offsetB.y * wb.x);
        csi.set(biasVelocity.x - cx, biasVelocity.y - cy, biasVelocity.z - cz);
        Symmetric3x3.transform(csi, effectiveMass, csi);
        csi.add(-accumulated[index] * softnessImpulseScale, -accumulated[index + 1] * softnessImpulseScale, -accumulated[index + 2] * softnessImpulseScale);
    }

    /** Port of BallSocketShared.Solve (unclamped, or clamped by magnitude when {@code maximumImpulse} is finite). */
    public static void ballSocketSolve(BodyVelocity velocityA, BodyVelocity velocityB, Vector3 offsetA, Vector3 offsetB, Vector3 biasVelocity,
                                       Symmetric3x3 effectiveMass, float softnessImpulseScale, float maximumImpulse, boolean clamp, float[] accumulated, int index,
                                       BodyInertia inertiaA, BodyInertia inertiaB, Vector3 csi, Vector3 scratch) {
        ballSocketCorrectiveImpulse(velocityA, velocityB, offsetA, offsetB, biasVelocity, effectiveMass, softnessImpulseScale, accumulated, index, csi);
        if (clamp) {
            clampImpulse(maximumImpulse, accumulated, index, csi);
        } else {
            accumulated[index] += csi.x;
            accumulated[index + 1] += csi.y;
            accumulated[index + 2] += csi.z;
        }
        ballSocketApplyImpulse(velocityA, velocityB, offsetA, offsetB, inertiaA, inertiaB, csi.x, csi.y, csi.z, scratch);
    }

    /** Adds {@code I * v * scale} to {@code target}, where I is a symmetric matrix. Alias-safe with respect to target and v. */
    public static void addTransformed(Vector3 target, Vector3 v, float scale, Symmetric3x3 m) {
        float x = v.x * scale, y = v.y * scale, z = v.z * scale;
        target.add(x * m.xx + y * m.yx + z * m.zx, x * m.yx + y * m.yy + z * m.zy, x * m.zx + y * m.zy + z * m.zz);
    }
}
