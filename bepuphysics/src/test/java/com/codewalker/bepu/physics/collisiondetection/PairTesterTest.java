package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class PairTesterTest {
    private final CollisionTaskRegistry registry = CollisionTaskRegistry.createDefault();

    private ConvexContactManifold test(IConvexShape a, IConvexShape b, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB) {
        ConvexContactManifold manifold = new ConvexContactManifold();
        assertTrue(registry.test(a, b, 0.1f, offsetB, orientationA, orientationB, manifold));
        return manifold;
    }

    @Test
    void spheresOverlapping() {
        ConvexContactManifold m = test(new Sphere(1), new Sphere(1), new Vector3(1.5f, 0, 0), Quaternion.identity(), Quaternion.identity());
        assertEquals(1, m.count);
        assertEquals(0.5f, m.contacts[0].depth, 1e-6f);
        // Normal points from B to A.
        assertTrue(m.normal.epsilonEquals(new Vector3(-1, 0, 0), 1e-6f));
        // Contact sits halfway between the surfaces.
        assertTrue(m.contacts[0].offset.epsilonEquals(new Vector3(0.75f, 0, 0), 1e-6f));
    }

    @Test
    void separatedBeyondMarginGivesNoContacts() {
        assertEquals(0, test(new Sphere(1), new Sphere(1), new Vector3(3, 0, 0), Quaternion.identity(), Quaternion.identity()).count);
        assertEquals(0, test(new Box(1, 1, 1), new Box(1, 1, 1), new Vector3(0, 2, 0), Quaternion.identity(), Quaternion.identity()).count);
        assertEquals(0, test(new Capsule(0.5f, 1), new Box(1, 1, 1), new Vector3(0, 3, 0), Quaternion.identity(), Quaternion.identity()).count);
    }

    @Test
    void boxOnBoxFaceContactHasFourContacts() {
        // Box A sits on top of the larger box B.
        ConvexContactManifold m = test(new Box(1, 1, 1), new Box(4, 1, 4), new Vector3(0, -0.99f, 0), Quaternion.identity(), Quaternion.identity());
        assertEquals(4, m.count);
        assertTrue(m.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-5f), "normal " + m.normal);
        for (int i = 0; i < 4; ++i) {
            assertEquals(0.01f, m.contacts[i].depth, 1e-4f);
            // Contacts are on the bottom face of A (offsets relative to A).
            assertEquals(-0.5f, m.contacts[i].offset.y, 0.01f);
            assertEquals(0.5f, Math.abs(m.contacts[i].offset.x), 1e-4f);
            assertEquals(0.5f, Math.abs(m.contacts[i].offset.z), 1e-4f);
        }
    }

    @Test
    void capsuleLyingOnBoxHasTwoContacts() {
        Quaternion lying = Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2);
        ConvexContactManifold m = test(new Capsule(0.5f, 2), new Box(10, 1, 10), new Vector3(0, -0.98f, 0), lying, Quaternion.identity());
        assertEquals(2, m.count);
        assertTrue(m.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-5f));
        for (int i = 0; i < 2; ++i)
            assertEquals(0.02f, m.contacts[i].depth, 1e-4f);
        assertEquals(2, Math.abs(m.contacts[0].offset.x - m.contacts[1].offset.x), 1e-4f);
    }

    @Test
    void parallelCapsulesHaveTwoContacts() {
        ConvexContactManifold m = test(new Capsule(0.5f, 2), new Capsule(0.5f, 2), new Vector3(0.9f, 0, 0), Quaternion.identity(), Quaternion.identity());
        assertEquals(2, m.count);
        assertEquals(0.1f, m.contacts[0].depth, 1e-5f);
        assertEquals(0.1f, m.contacts[1].depth, 1e-5f);
    }

    @Test
    void sphereInsideBoxUsesMinimumDepthAxis() {
        ConvexContactManifold m = test(new Sphere(0.25f), new Box(2, 2, 2), new Vector3(0, -0.8f, 0), Quaternion.identity(), Quaternion.identity());
        assertEquals(1, m.count);
        // Sphere center is 0.8 above the box center: closest face is +y, 0.2 away, plus the radius.
        assertEquals(0.45f, m.contacts[0].depth, 1e-5f);
        assertTrue(m.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-6f));
    }

    /** Swapping A and B must give the same contacts expressed from the other side. */
    @Test
    void flippedPairsAreConsistent() {
        Random random = new Random(7);
        IConvexShape[] shapes = {new Sphere(0.6f), new Capsule(0.4f, 1.2f), new Box(1, 0.7f, 1.3f)};
        for (int iteration = 0; iteration < 300; ++iteration) {
            IConvexShape a = shapes[random.nextInt(3)];
            IConvexShape b = shapes[random.nextInt(3)];
            if (a.typeId() == b.typeId())
                continue;
            Vector3 offsetB = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).scale(2.5f);
            Quaternion qa = randomOrientation(random);
            Quaternion qb = randomOrientation(random);
            ConvexContactManifold ab = test(a, b, offsetB, qa, qb);
            ConvexContactManifold ba = test(b, a, offsetB.copy().negate(), qb, qa);
            assertEquals(ab.count, ba.count);
            if (ab.count == 0)
                continue;
            assertTrue(ab.normal.epsilonEquals(ba.normal.copy().negate(), 1e-4f));
            for (int i = 0; i < ab.count; ++i) {
                // Contact position in A's frame: offset from A. From B's side: offset from B, so offsetB + offsetFromB.
                Vector3 fromB = new Vector3().add(ba.contacts[i].offset, offsetB);
                assertTrue(ab.contacts[i].offset.epsilonEquals(fromB, 1e-4f), ab + " vs " + ba);
                assertEquals(ab.contacts[i].depth, ba.contacts[i].depth, 1e-5f);
            }
        }
    }

    /** Contact depth should match separation along the normal for points on both surfaces (sanity check for boxes). */
    @Test
    void rotatedBoxesProduceFiniteContacts() {
        Random random = new Random(3);
        Box a = new Box(1, 2, 0.5f);
        Box b = new Box(0.8f, 0.8f, 3);
        for (int i = 0; i < 1000; ++i) {
            Vector3 offsetB = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).scale(3);
            ConvexContactManifold m = test(a, b, offsetB, randomOrientation(random), randomOrientation(random));
            assertTrue(m.count <= 4);
            if (m.count > 0) {
                assertEquals(1, m.normal.length(), 1e-4f);
                // The normal points from B to A.
                assertTrue(Vector3.dot(m.normal, offsetB) <= 1e-4f);
            }
            for (int c = 0; c < m.count; ++c) {
                assertTrue(m.contacts[c].offset.isFinite());
                assertTrue(Float.isFinite(m.contacts[c].depth));
            }
        }
    }

    private static Quaternion randomOrientation(Random random) {
        Vector3 axis = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f);
        if (axis.lengthSquared() < 1e-6f)
            axis.set(0, 1, 0);
        return Quaternion.createFromAxisAngle(axis.normalize(), random.nextFloat() * 6.28f);
    }
}
