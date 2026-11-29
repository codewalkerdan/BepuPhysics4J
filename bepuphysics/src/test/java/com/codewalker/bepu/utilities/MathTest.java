package com.codewalker.bepu.utilities;

import com.codewalker.bepu.physics.PoseIntegration;
import com.codewalker.bepu.physics.constraints.Helpers;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class MathTest {
    @Test
    void quaternionTransformMatchesMatrix() {
        Random random = new Random(1);
        for (int i = 0; i < 100; ++i) {
            Quaternion q = Quaternion.createFromAxisAngle(new Vector3(random.nextFloat(), random.nextFloat(), random.nextFloat() + 0.1f).normalize(), random.nextFloat() * 6);
            Vector3 v = new Vector3(random.nextFloat(), random.nextFloat(), random.nextFloat());
            Vector3 a = Quaternion.transform(v, q);
            Vector3 b = Matrix3x3.transform(v, Matrix3x3.createFromQuaternion(q), new Vector3());
            assertTrue(a.epsilonEquals(b, 1e-5f));
            Vector3 back = Quaternion.transformByConjugate(a, q, new Vector3());
            assertTrue(back.epsilonEquals(v, 1e-5f));
        }
    }

    @Test
    void concatenateAppliesFirstThenSecond() {
        Quaternion a = Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2);
        Quaternion b = Quaternion.createFromAxisAngle(new Vector3(1, 0, 0), (float) Math.PI / 2);
        Vector3 v = new Vector3(1, 0, 0);
        Vector3 sequential = Quaternion.transform(Quaternion.transform(v, a), b);
        Vector3 combined = Quaternion.transform(v, Quaternion.concatenate(a, b));
        assertTrue(sequential.epsilonEquals(combined, 1e-6f));
    }

    @Test
    void symmetricInverseIsInverse() {
        Symmetric3x3 m = new Symmetric3x3(4, 1, 3, 0.5f, 0.25f, 2);
        Symmetric3x3 inverse = Symmetric3x3.invert(m, new Symmetric3x3());
        Symmetric3x3 product = Symmetric3x3.multiply(m, inverse, new Symmetric3x3());
        assertEquals(1, product.xx, 1e-5f);
        assertEquals(1, product.yy, 1e-5f);
        assertEquals(1, product.zz, 1e-5f);
        assertEquals(0, product.yx, 1e-5f);
        assertEquals(0, product.zx, 1e-5f);
        assertEquals(0, product.zy, 1e-5f);
    }

    @Test
    void orthonormalBasisIsOrthonormal() {
        Random random = new Random(2);
        Vector3 t1 = new Vector3(), t2 = new Vector3();
        for (int i = 0; i < 1000; ++i) {
            Vector3 n = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).normalize();
            Helpers.buildOrthonormalBasis(n, t1, t2);
            assertEquals(1, t1.length(), 1e-4f);
            assertEquals(1, t2.length(), 1e-4f);
            assertEquals(0, Vector3.dot(t1, t2), 1e-4f);
            assertEquals(0, Vector3.dot(t1, n), 1e-4f);
            assertEquals(0, Vector3.dot(t2, n), 1e-4f);
        }
    }

    @Test
    void orientationIntegrationMatchesAxisAngle() {
        Vector3 w = new Vector3(0, 2, 0);
        Quaternion q = PoseIntegration.integrate(Quaternion.identity(), w, 0.5f, new Quaternion());
        Quaternion expected = Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), 1);
        assertEquals(1, Math.abs(Quaternion.dot(q, expected)), 1e-6f);
    }
}
