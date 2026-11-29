package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Small dense helper for coupled multi-row two body constraints (Weld, Hinge, SwivelHinge). Bepu hand-codes the
 * Symmetric4x4/5x5/6x6 inversions of {@code J * M^-1 * J^T}; the scalar port builds that matrix from explicit
 * jacobian rows and solves it with a Cholesky style LDL^T factorization, which is mathematically equivalent.
 * <p>
 * Each row has four 3-vectors: linear A, angular A, linear B, angular B. The constraint space velocity of a row is
 * {@code linA.vA + angA.wA + linB.vB + angB.wB}.
 */
final class JacobianRows {
    final int capacity;
    int count;
    final Vector3[] linearA, angularA, linearB, angularB;
    // Angular rows premultiplied by the world inverse inertia.
    private final Vector3[] angularAToVelocity, angularBToVelocity;
    private final float[] matrix;
    private final float[] scratch;

    JacobianRows(int capacity) {
        this.capacity = capacity;
        linearA = vectors(capacity);
        angularA = vectors(capacity);
        linearB = vectors(capacity);
        angularB = vectors(capacity);
        angularAToVelocity = vectors(capacity);
        angularBToVelocity = vectors(capacity);
        matrix = new float[capacity * capacity];
        scratch = new float[capacity];
    }

    private static Vector3[] vectors(int n) {
        Vector3[] v = new Vector3[n];
        for (int i = 0; i < n; ++i)
            v[i] = new Vector3();
        return v;
    }

    /** Resets the rows; all four vectors of each row start at zero. */
    void reset(int rowCount) {
        count = rowCount;
        for (int i = 0; i < rowCount; ++i) {
            linearA[i].setZero();
            angularA[i].setZero();
            linearB[i].setZero();
            angularB[i].setZero();
        }
    }

    /**
     * Writes the three ball socket rows (anchor A must match anchor B) starting at {@code row}:
     * J v = vA - vB + wA x offsetA + offsetB x wB.
     */
    void setBallSocketRows(int row, Vector3 offsetA, Vector3 offsetB) {
        for (int i = 0; i < 3; ++i) {
            int r = row + i;
            linearA[r].setZero().set(i, 1);
            linearB[r].setZero().set(i, -1);
        }
        // offsetA x e_i and e_i x offsetB.
        angularA[row].set(0, offsetA.z, -offsetA.y);
        angularA[row + 1].set(-offsetA.z, 0, offsetA.x);
        angularA[row + 2].set(offsetA.y, -offsetA.x, 0);
        angularB[row].set(0, -offsetB.z, offsetB.y);
        angularB[row + 1].set(offsetB.z, 0, -offsetB.x);
        angularB[row + 2].set(-offsetB.y, offsetB.x, 0);
    }

    /** Writes an angular row with J v = axis . (wA - wB). */
    void setAngularRow(int row, Vector3 axis) {
        angularA[row].set(axis);
        angularB[row].set(axis).negate();
    }

    /**
     * Standard soft equality solve: csi = M_eff (bias - J v) * cfmScale - accumulated * softness; accumulates and
     * applies the impulse. {@code bias} has {@link #count} entries and is overwritten.
     */
    void solveSoft(float[] bias, float effectiveMassCFMScale, float softnessImpulseScale, float[] accumulated, int index,
                   BodyInertia inertiaA, BodyInertia inertiaB, BodyVelocity a, BodyVelocity b) {
        velocity(a, b, scratch);
        for (int i = 0; i < count; ++i)
            bias[i] -= scratch[i];
        solve(bias);
        for (int i = 0; i < count; ++i) {
            bias[i] = bias[i] * effectiveMassCFMScale - accumulated[index + i] * softnessImpulseScale;
            accumulated[index + i] += bias[i];
        }
        applyImpulse(bias, inertiaA, inertiaB, a, b);
    }

    /** Applies the accumulated impulses stored at {@code accumulated[index..]}. */
    void warmStart(float[] accumulated, int index, BodyInertia inertiaA, BodyInertia inertiaB, BodyVelocity a, BodyVelocity b) {
        for (int i = 0; i < count; ++i)
            scratch[i] = accumulated[index + i];
        applyImpulse(scratch, inertiaA, inertiaB, a, b);
    }

    /** Computes and factorizes J * M^-1 * J^T for the current rows. */
    void computeEffectiveMass(BodyInertia inertiaA, BodyInertia inertiaB) {
        int n = count;
        for (int i = 0; i < n; ++i) {
            Symmetric3x3.transform(angularA[i], inertiaA.inverseInertiaTensor, angularAToVelocity[i]);
            Symmetric3x3.transform(angularB[i], inertiaB.inverseInertiaTensor, angularBToVelocity[i]);
        }
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j <= i; ++j) {
                float v = inertiaA.inverseMass * linearA[i].dot(linearA[j]) + angularA[i].dot(angularAToVelocity[j])
                        + inertiaB.inverseMass * linearB[i].dot(linearB[j]) + angularB[i].dot(angularBToVelocity[j]);
                matrix[i * capacity + j] = v;
            }
        }
        // In place LDL^T: L stored below the diagonal (unit diagonal), D on the diagonal.
        for (int j = 0; j < n; ++j) {
            float d = matrix[j * capacity + j];
            for (int k = 0; k < j; ++k) {
                float l = matrix[j * capacity + k];
                d -= l * l * matrix[k * capacity + k];
            }
            matrix[j * capacity + j] = d;
            float inverseD = 1f / d;
            for (int i = j + 1; i < n; ++i) {
                float v = matrix[i * capacity + j];
                for (int k = 0; k < j; ++k)
                    v -= matrix[i * capacity + k] * matrix[j * capacity + k] * matrix[k * capacity + k];
                matrix[i * capacity + j] = v * inverseD;
            }
        }
    }

    /** Solves (J * M^-1 * J^T) x = b in place. */
    void solve(float[] b) {
        int n = count;
        for (int i = 0; i < n; ++i) {
            float v = b[i];
            for (int k = 0; k < i; ++k)
                v -= matrix[i * capacity + k] * b[k];
            b[i] = v;
        }
        for (int i = 0; i < n; ++i)
            b[i] /= matrix[i * capacity + i];
        for (int i = n - 1; i >= 0; --i) {
            float v = b[i];
            for (int k = i + 1; k < n; ++k)
                v -= matrix[k * capacity + i] * b[k];
            b[i] = v;
        }
    }

    /** Writes the constraint space velocity of every row into csv. */
    void velocity(BodyVelocity a, BodyVelocity b, float[] csv) {
        for (int i = 0; i < count; ++i)
            csv[i] = linearA[i].dot(a.linear) + angularA[i].dot(a.angular) + linearB[i].dot(b.linear) + angularB[i].dot(b.angular);
    }

    /**
     * Applies the constraint space impulse to the bodies. Requires world inertias, so it does not depend on
     * {@link #computeEffectiveMass} having been called.
     */
    void applyImpulse(float[] impulse, BodyInertia inertiaA, BodyInertia inertiaB, BodyVelocity a, BodyVelocity b) {
        for (int i = 0; i < count; ++i) {
            float lambda = impulse[i];
            if (lambda == 0)
                continue;
            a.linear.addScaled(linearA[i], lambda * inertiaA.inverseMass);
            b.linear.addScaled(linearB[i], lambda * inertiaB.inverseMass);
            ConstraintMath.addTransformed(a.angular, angularA[i], lambda, inertiaA.inverseInertiaTensor);
            ConstraintMath.addTransformed(b.angular, angularB[i], lambda, inertiaB.inverseInertiaTensor);
        }
    }

    float[] scratch() {
        return scratch;
    }
}
