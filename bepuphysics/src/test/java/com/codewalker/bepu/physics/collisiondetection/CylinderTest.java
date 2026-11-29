package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.RayHit;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/** Tests for the cylinder shape, the depth refiner and the cylinder pair testers. */
class CylinderTest {
    private final CollisionTaskRegistry registry = CollisionTaskRegistry.createDefault();
    private static final Quaternion IDENTITY = Quaternion.identity();
    private static final Quaternion LYING = Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2);

    private ConvexContactManifold test(IConvexShape a, IConvexShape b, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB) {
        ConvexContactManifold manifold = new ConvexContactManifold();
        assertTrue(registry.test(a, b, 0.1f, offsetB, orientationA, orientationB, manifold), "no tester for " + a + ", " + b);
        return manifold;
    }

    private static Quaternion randomOrientation(Random random) {
        Vector3 axis = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f);
        if (axis.lengthSquared() < 1e-6f)
            axis.set(0, 1, 0);
        return Quaternion.createFromAxisAngle(axis.normalize(), random.nextFloat() * 6.28f);
    }

    @Test
    void boundsContainSurfaceAndAreTight() {
        Random random = new Random(1);
        Cylinder cylinder = new Cylinder(0.7f, 2.4f);
        for (int i = 0; i < 50; ++i) {
            Quaternion q = randomOrientation(random);
            Vector3 min = new Vector3(), max = new Vector3();
            cylinder.computeBounds(q, min, max);
            Vector3 seenMax = new Vector3(-Float.MAX_VALUE, -Float.MAX_VALUE, -Float.MAX_VALUE);
            for (int j = 0; j < 720; ++j) {
                float angle = j * (float) Math.PI * 2 / 360;
                float y = j < 360 ? cylinder.halfLength : -cylinder.halfLength;
                Vector3 p = Quaternion.transform(new Vector3((float) Math.cos(angle) * cylinder.radius, y, (float) Math.sin(angle) * cylinder.radius), q, new Vector3());
                assertTrue(p.x <= max.x + 1e-4f && p.y <= max.y + 1e-4f && p.z <= max.z + 1e-4f && p.x >= min.x - 1e-4f, "point " + p + " outside " + max);
                seenMax.set(Math.max(seenMax.x, p.x), Math.max(seenMax.y, p.y), Math.max(seenMax.z, p.z));
            }
            assertEquals(max.x, seenMax.x, 0.01f);
            assertEquals(max.y, seenMax.y, 0.01f);
            assertEquals(max.z, seenMax.z, 0.01f);
        }
    }

    @Test
    void inertiaMatchesSolidCylinder() {
        Cylinder cylinder = new Cylinder(0.5f, 2);
        var inertia = cylinder.computeInertia(3);
        // Ixx = m (3r^2 + h^2) / 12, Iyy = m r^2 / 2.
        assertEquals(1 / (3 * (3 * 0.25f + 4) / 12), inertia.inverseInertiaTensor.xx, 1e-4f);
        assertEquals(1 / (3 * 0.25f / 2), inertia.inverseInertiaTensor.yy, 1e-4f);
    }

    @Test
    void rayTests() {
        Cylinder cylinder = new Cylinder(1, 2);
        RigidPose pose = new RigidPose(new Vector3(0, 5, 0));
        RayHit hit = new RayHit();
        // Down onto the top cap.
        assertTrue(cylinder.rayTest(pose, new Vector3(0.3f, 10, 0.2f), new Vector3(0, -2, 0), hit));
        assertEquals(2, hit.t, 1e-4f); // Distance 4 at direction length 2.
        assertTrue(hit.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-5f));
        // Sideways onto the curved surface.
        assertTrue(cylinder.rayTest(pose, new Vector3(-5, 5.5f, 0), new Vector3(1, 0, 0), hit));
        assertEquals(4, hit.t, 1e-4f);
        assertTrue(hit.normal.epsilonEquals(new Vector3(-1, 0, 0), 1e-5f));
        // Misses: beside the cylinder, above the cylinder going sideways, and pointing away.
        assertFalse(cylinder.rayTest(pose, new Vector3(1.5f, 10, 0), new Vector3(0, -1, 0), hit));
        assertFalse(cylinder.rayTest(pose, new Vector3(-5, 6.5f, 0), new Vector3(1, 0, 0), hit));
        assertFalse(cylinder.rayTest(pose, new Vector3(-5, 5, 0), new Vector3(-1, 0, 0), hit));
        // A rotated cylinder (lying along x) hit from above lands on the curved surface.
        RigidPose lying = new RigidPose(new Vector3(0, 0, 0), LYING);
        assertTrue(cylinder.rayTest(lying, new Vector3(0.9f, 5, 0), new Vector3(0, -1, 0), hit));
        assertEquals(4, hit.t, 1e-4f);
    }

    /** Depth along a direction from the support functions: dot(support(A, n) - support(B, -n), n) in A's space. */
    private static <A extends IConvexShape, B extends IConvexShape> float depthAlong(SupportFinder<A> fa, A a, SupportFinder<B> fb, B b,
                                                                                    Vector3 offsetB, Matrix3x3 orientationB, Vector3 n) {
        Vector3 sa = new Vector3(), sb = new Vector3(), scratch = new Vector3();
        fa.computeLocalSupport(a, n, sa);
        fb.computeSupport(b, orientationB, new Vector3(n).negate(), sb, scratch);
        sb.add(offsetB);
        float depth = sa.sub(sb).dot(n);
        if (fa.hasMargin())
            depth += fa.margin(a);
        if (fb.hasMargin())
            depth += fb.margin(b);
        return depth;
    }

    private static <A extends IConvexShape, B extends IConvexShape> void checkRefinerAgainstBruteForce(SupportFinder<A> fa, A a, SupportFinder<B> fb, B b, long seed) {
        Random random = new Random(seed);
        DepthRefiner<A, B> refiner = new DepthRefiner<>(fa, fb);
        // Fibonacci sphere directions for the brute force minimum.
        int sampleCount = 20000;
        Vector3[] directions = new Vector3[sampleCount];
        for (int i = 0; i < sampleCount; ++i) {
            float y = 1 - 2 * (i + 0.5f) / sampleCount;
            float r = (float) Math.sqrt(1 - y * y);
            float phi = i * 2.39996323f;
            directions[i] = new Vector3((float) Math.cos(phi) * r, y, (float) Math.sin(phi) * r);
        }
        int penetrating = 0;
        for (int iteration = 0; iteration < 60; ++iteration) {
            Vector3 offsetB = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).scale(2.5f);
            Matrix3x3 orientationB = Matrix3x3.createFromQuaternion(randomOrientation(random));
            float bruteForce = Float.MAX_VALUE;
            Vector3 bruteNormal = null;
            for (Vector3 n : directions) {
                float d = depthAlong(fa, a, fb, b, offsetB, orientationB, n);
                if (d < bruteForce) {
                    bruteForce = d;
                    bruteNormal = n;
                }
            }
            Vector3 initial = offsetB.length() > 1e-5f ? new Vector3(offsetB).normalize() : new Vector3(0, 1, 0);
            refiner.findMinimumDepth(a, b, offsetB, orientationB, initial, 1e-6f, -Float.MAX_VALUE, 50);
            if (bruteForce > 0)
                ++penetrating;
            String context = "iteration " + iteration + " offset " + offsetB + " brute normal " + bruteNormal + " refined " + refiner.normal;
            // Never below the global minimum (up to the sampling error).
            assertTrue(refiner.depth >= bruteForce - 0.02f, context);
            if (bruteForce < 0.3f) {
                // Shallow or separated: the search finds the global minimum.
                assertEquals(bruteForce, refiner.depth, 0.02f, context);
            } else {
                // Deep penetration can have several local minima (bepu's refiner is a local search); it must at least be one.
                for (Vector3 n : directions) {
                    if (n.dot(refiner.normal) > 0.995f)
                        assertTrue(depthAlong(fa, a, fb, b, offsetB, orientationB, n) >= refiner.depth - 1e-3f, context + " lower nearby at " + n);
                }
            }
            assertEquals(1, refiner.normal.length(), 1e-4f);
            // The reported depth is consistent with the reported normal.
            assertEquals(depthAlong(fa, a, fb, b, offsetB, orientationB, refiner.normal), refiner.depth, 1e-4f);
        }
        assertTrue(penetrating > 5, "test should cover penetrating cases");
    }

    @Test
    void depthRefinerFindsMinimumDepth() {
        checkRefinerAgainstBruteForce(SupportFinder.CYLINDER, new Cylinder(0.6f, 1.5f), SupportFinder.CYLINDER, new Cylinder(0.4f, 2f), 11);
        checkRefinerAgainstBruteForce(SupportFinder.CYLINDER, new Cylinder(0.8f, 1f), SupportFinder.BOX, new Box(1, 0.6f, 1.6f), 12);
        checkRefinerAgainstBruteForce(SupportFinder.BOX, new Box(1.2f, 1, 0.8f), SupportFinder.CAPSULE, new Capsule(0.3f, 1.2f), 13);
        checkRefinerAgainstBruteForce(SupportFinder.CYLINDER, new Cylinder(0.5f, 1f), SupportFinder.SPHERE, new Sphere(0.7f), 14);
    }

    @Test
    void sphereAgainstCylinder() {
        Cylinder cylinder = new Cylinder(1, 2);
        // Sphere resting on the top cap (A = sphere above B = cylinder).
        ConvexContactManifold m = test(new Sphere(0.5f), cylinder, new Vector3(0.3f, -1.45f, 0), IDENTITY, IDENTITY);
        assertEquals(1, m.count);
        assertEquals(0.05f, m.contacts[0].depth, 1e-5f);
        assertTrue(m.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-5f), "normal " + m.normal);
        // Against the side.
        m = test(new Sphere(0.5f), cylinder, new Vector3(-1.4f, 0, 0), IDENTITY, IDENTITY);
        assertEquals(0.1f, m.contacts[0].depth, 1e-5f);
        assertTrue(m.normal.epsilonEquals(new Vector3(1, 0, 0), 1e-5f));
        // Sphere center inside the cylinder near the side.
        m = test(new Sphere(0.5f), cylinder, new Vector3(-0.8f, 0, 0), IDENTITY, IDENTITY);
        assertEquals(0.7f, m.contacts[0].depth, 1e-5f);
        assertTrue(m.normal.epsilonEquals(new Vector3(1, 0, 0), 1e-5f));
    }

    @Test
    void capsuleAgainstCylinder() {
        Cylinder cylinder = new Cylinder(1, 2);
        // Lying capsule on the top cap: two contacts at the capsule ends.
        ConvexContactManifold m = test(new Capsule(0.25f, 1), cylinder, new Vector3(0, -1.24f, 0), LYING, IDENTITY);
        assertEquals(2, m.count);
        assertTrue(m.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-5f), "normal " + m.normal);
        for (int i = 0; i < 2; ++i) {
            assertEquals(0.01f, m.contacts[i].depth, 1e-4f);
            assertEquals(0.5f, Math.abs(m.contacts[i].offset.x), 1e-4f);
        }
        // Upright capsule beside the cylinder: side contacts spanning the overlap.
        m = test(new Capsule(0.25f, 1), cylinder, new Vector3(-1.2f, 0, 0), IDENTITY, IDENTITY);
        assertEquals(2, m.count);
        assertTrue(m.normal.epsilonEquals(new Vector3(1, 0, 0), 1e-4f), "normal " + m.normal);
        assertEquals(0.05f, m.contacts[0].depth, 1e-4f);
    }

    @Test
    void cylinderStandingOnBoxHasFourCapContacts() {
        // Cylinder (B) standing on a box (A) below it.
        ConvexContactManifold m = test(new Box(4, 1, 4), new Cylinder(0.5f, 2), new Vector3(0, 1.49f, 0), IDENTITY, IDENTITY);
        assertEquals(4, m.count, m.toString());
        // Normal points from B (cylinder) to A (box): down.
        assertTrue(m.normal.epsilonEquals(new Vector3(0, -1, 0), 1e-4f), "normal " + m.normal);
        for (int i = 0; i < m.count; ++i) {
            assertEquals(0.01f, m.contacts[i].depth, 1e-4f);
            // Contacts on the cylinder's bottom cap rim, relative to the box center.
            assertEquals(0.49f, m.contacts[i].offset.y, 1e-3f, "contacts lie on the cylinder's cap");
            float horizontal = (float) Math.hypot(m.contacts[i].offset.x, m.contacts[i].offset.z);
            assertTrue(horizontal <= 0.5f + 1e-3f);
        }
    }

    @Test
    void cylinderLyingOnBoxHasTwoSideContacts() {
        ConvexContactManifold m = test(new Cylinder(0.5f, 2), new Box(4, 1, 4), new Vector3(0, -0.99f, 0), LYING, IDENTITY);
        assertEquals(2, m.count, m.toString());
        assertTrue(m.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-4f), "normal " + m.normal);
        for (int i = 0; i < 2; ++i) {
            assertEquals(0.01f, m.contacts[i].depth, 1e-4f);
            assertEquals(1, Math.abs(m.contacts[i].offset.x), 1e-3f);
        }
    }

    @Test
    void cylinderPairs() {
        Cylinder a = new Cylinder(0.5f, 1), b = new Cylinder(0.5f, 1);
        // Stacked: cap-cap, four contacts.
        ConvexContactManifold m = test(a, b, new Vector3(0.1f, -0.98f, 0), IDENTITY, IDENTITY);
        assertEquals(4, m.count, m.toString());
        // The refiner converges to within its epsilon; the normal can be off axis by ~1e-4.
        assertTrue(m.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-3f), "normal " + m.normal);
        for (int i = 0; i < m.count; ++i)
            assertEquals(0.02f, m.contacts[i].depth, 1e-4f);
        // Lying side by side: side-side, two contacts.
        m = test(a, b, new Vector3(0, -0.98f, 0), LYING, LYING);
        assertEquals(2, m.count, m.toString());
        assertTrue(m.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-4f), "normal " + m.normal);
        assertEquals(0.02f, m.contacts[0].depth, 1e-4f);
        // Lying A on top of standing B's cap: cap-side, two contacts across the cap.
        m = test(new Cylinder(0.25f, 3), new Cylinder(1, 1), new Vector3(0, -0.74f, 0), LYING, IDENTITY);
        assertEquals(2, m.count, m.toString());
        assertTrue(m.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-4f), "normal " + m.normal);
        for (int i = 0; i < 2; ++i) {
            assertEquals(0.01f, m.contacts[i].depth, 1e-4f);
            assertEquals(1, Math.abs(m.contacts[i].offset.x), 1e-3f, "clipped to the cap circle");
        }
    }

    @Test
    void flippedPairsAreConsistentAndFinite() {
        Random random = new Random(21);
        IConvexShape[] shapes = {new Sphere(0.6f), new Capsule(0.4f, 1.2f), new Box(1, 0.7f, 1.3f), new Cylinder(0.5f, 1.1f), new Cylinder(0.3f, 1.6f)};
        int withContacts = 0;
        for (int iteration = 0; iteration < 2000; ++iteration) {
            IConvexShape a = shapes[random.nextInt(shapes.length)];
            IConvexShape b = shapes[random.nextInt(shapes.length)];
            if (a.typeId() != Cylinder.ID && b.typeId() != Cylinder.ID)
                continue;
            Vector3 offsetB = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).scale(2.5f);
            Quaternion qa = randomOrientation(random);
            Quaternion qb = randomOrientation(random);
            ConvexContactManifold ab = test(a, b, offsetB, qa, qb);
            assertTrue(ab.count <= 4);
            if (ab.count > 0) {
                ++withContacts;
                assertEquals(1, ab.normal.length(), 1e-3f);
                for (int c = 0; c < ab.count; ++c) {
                    assertTrue(ab.contacts[c].offset.isFinite() && Float.isFinite(ab.contacts[c].depth), ab.toString());
                    assertTrue(ab.contacts[c].depth >= -0.1f - 1e-4f);
                }
            }
            if (a.typeId() == b.typeId())
                continue;
            ConvexContactManifold ba = test(b, a, offsetB.copy().negate(), qb, qa);
            assertEquals(ab.count, ba.count);
            if (ab.count == 0)
                continue;
            assertTrue(ab.normal.epsilonEquals(ba.normal.copy().negate(), 1e-4f));
            for (int i = 0; i < ab.count; ++i) {
                Vector3 fromB = new Vector3().add(ba.contacts[i].offset, offsetB);
                assertTrue(ab.contacts[i].offset.epsilonEquals(fromB, 1e-4f), ab + " vs " + ba);
                assertEquals(ab.contacts[i].depth, ba.contacts[i].depth, 1e-5f);
            }
        }
        assertTrue(withContacts > 200);
    }
}
