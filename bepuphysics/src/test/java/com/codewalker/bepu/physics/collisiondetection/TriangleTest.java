package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.RayHit;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Triangle shape and the triangle pair testers. {@link BepuReferenceTest} compares the testers with bepu itself; these
 * tests check properties directly, in particular one sidedness under rotation (where the port fixes bepu's
 * sphere-triangle back face test).
 */
class TriangleTest {
    private final CollisionTaskRegistry registry = CollisionTaskRegistry.createDefault();

    /** Triangle in the XZ plane whose solid side faces +Y (cross(ac, ab) = +Y), centered on the origin. */
    private static Triangle floorTriangle(float size) {
        return new Triangle(new Vector3(-size, 0, -size), new Vector3(2 * size, 0, -size), new Vector3(-size, 0, 2 * size));
    }

    private static Vector3 frontNormal(Triangle t) {
        Vector3 ab = new Vector3().sub(t.b, t.a), ac = new Vector3().sub(t.c, t.a);
        return new Vector3().cross(ac, ab).normalize();
    }

    private static Quaternion randomOrientation(Random random) {
        Vector3 axis = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f);
        if (axis.lengthSquared() < 1e-6f)
            axis.set(0, 1, 0);
        return Quaternion.createFromAxisAngle(axis.normalize(), random.nextFloat() * 6.28f);
    }

    private ConvexContactManifold test(IConvexShape a, IConvexShape b, Vector3 offsetB, Quaternion qa, Quaternion qb) {
        ConvexContactManifold manifold = new ConvexContactManifold();
        assertTrue(registry.test(a, b, 0.1f, offsetB, qa, qb, manifold), "no tester for " + a + ", " + b);
        return manifold;
    }

    @Test
    void frontNormalMatchesRayConvention() {
        Triangle t = floorTriangle(1);
        assertEquals(1, frontNormal(t).y, 1e-6f);
        RayHit hit = new RayHit();
        RigidPose pose = new RigidPose(new Vector3(), Quaternion.identity());
        assertTrue(t.rayTest(pose, new Vector3(0, 2, 0), new Vector3(0, -1, 0), hit), "hits the front");
        assertEquals(2, hit.t, 1e-6f);
        assertEquals(1, hit.normal.y, 1e-6f);
        assertFalse(t.rayTest(pose, new Vector3(0, -2, 0), new Vector3(0, 1, 0), hit), "back face is not hit");
        assertFalse(t.rayTest(pose, new Vector3(5, 2, 5), new Vector3(0, -1, 0), hit), "outside the triangle");
        // Direction length scales t.
        assertTrue(t.rayTest(pose, new Vector3(0, 2, 0), new Vector3(0, -4, 0), hit));
        assertEquals(0.5f, hit.t, 1e-6f);
    }

    @Test
    void rotatedRaysHitInWorldSpace() {
        Random random = new Random(3);
        Triangle t = new Triangle(new Vector3(0.3f, -0.2f, 0.1f), new Vector3(-0.4f, 0.5f, 0.2f), new Vector3(0.1f, 0.4f, -0.6f));
        Vector3 localNormal = frontNormal(t);
        Vector3 centroid = new Vector3(t.a).add(t.b).add(t.c).scale(1f / 3f);
        RayHit hit = new RayHit();
        for (int i = 0; i < 200; ++i) {
            RigidPose pose = new RigidPose(new Vector3(random.nextFloat() * 4 - 2, random.nextFloat() * 4 - 2, random.nextFloat() * 4 - 2), randomOrientation(random));
            Vector3 worldNormal = Quaternion.transform(localNormal, pose.orientation, new Vector3());
            Vector3 target = Quaternion.transform(centroid, pose.orientation, new Vector3()).add(pose.position);
            Vector3 origin = new Vector3(target).addScaled(worldNormal, 3);
            Vector3 direction = new Vector3(worldNormal).negate();
            assertTrue(t.rayTest(pose, origin, direction, hit));
            assertEquals(3, hit.t, 1e-4f);
            assertEquals(1, Vector3.dot(hit.normal, worldNormal), 1e-5f);
            assertFalse(t.rayTest(pose, new Vector3(target).addScaled(worldNormal, -3), worldNormal, hit), "back side");
        }
    }

    @Test
    void boundsContainRotatedVertices() {
        Random random = new Random(4);
        Triangle t = new Triangle(new Vector3(0.3f, -0.2f, 0.1f), new Vector3(-0.4f, 0.5f, 0.2f), new Vector3(0.1f, 0.4f, -0.6f));
        Vector3 min = new Vector3(), max = new Vector3();
        for (int i = 0; i < 100; ++i) {
            Quaternion q = randomOrientation(random);
            t.computeBounds(q, min, max);
            for (Vector3 v : new Vector3[]{t.a, t.b, t.c}) {
                Vector3 w = Quaternion.transform(v, q, new Vector3());
                assertTrue(w.x >= min.x - 1e-6f && w.y >= min.y - 1e-6f && w.z >= min.z - 1e-6f);
                assertTrue(w.x <= max.x + 1e-6f && w.y <= max.y + 1e-6f && w.z <= max.z + 1e-6f);
            }
            // Tight: some vertex attains each bound.
            assertTrue(max.x - min.x <= 2 * t.maximumRadius() + 1e-6f);
        }
    }

    @Test
    void inertiaMatchesExactThinPlate() {
        Triangle t = new Triangle(new Vector3(0.3f, -0.2f, 0.1f), new Vector3(-0.4f, 0.5f, 0.2f), new Vector3(0.1f, 0.4f, -0.6f));
        float mass = 3;
        // Exact second moments of a uniform triangle: E[r r^T] = (sum v v^T + (sum v)(sum v)^T) / 12.
        Vector3[] v = {t.a, t.b, t.c};
        Vector3 sum = new Vector3(t.a).add(t.b).add(t.c);
        double[][] m = new double[3][3];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
                double acc = comp(sum, i) * comp(sum, j);
                for (Vector3 p : v)
                    acc += comp(p, i) * comp(p, j);
                m[i][j] = acc / 12;
            }
        double trace = m[0][0] + m[1][1] + m[2][2];
        double xx = trace - m[0][0], yy = trace - m[1][1], zz = trace - m[2][2], xy = -m[0][1], xz = -m[0][2], yz = -m[1][2];
        double scale = mass;
        BodyInertia inertia = t.computeInertia(mass);
        assertEquals(1 / mass, inertia.inverseMass, 1e-6f);
        Symmetric3x3 tensor = Symmetric3x3.invert(inertia.inverseInertiaTensor, new Symmetric3x3());
        assertEquals(xx * scale, tensor.xx, 1e-4);
        assertEquals(yy * scale, tensor.yy, 1e-4);
        assertEquals(zz * scale, tensor.zz, 1e-4);
        assertEquals(xy * scale, tensor.yx, 1e-4);
        assertEquals(xz * scale, tensor.zx, 1e-4);
        assertEquals(yz * scale, tensor.zy, 1e-4);
    }

    private static double comp(Vector3 v, int i) {
        return i == 0 ? v.x : i == 1 ? v.y : v.z;
    }

    private static IConvexShape[] otherShapes() {
        return new IConvexShape[]{
                new Sphere(0.4f), new Capsule(0.3f, 0.8f), new Box(0.8f, 0.6f, 0.7f), new Cylinder(0.4f, 0.7f),
                ConvexHullTest.cubeHull(0.35f, 0.3f, 0.4f), floorTriangle(0.5f)};
    }

    /**
     * Every shape type collides with the triangle's front and never with its back, for any orientation of the pair
     * and in both argument orders. With bepu's sphere-triangle back face test (local normal dotted with the world
     * normal) the sphere cases fail as soon as the triangle is rotated.
     */
    @Test
    void oneSidedForAllShapesUnderRotation() {
        Random random = new Random(5);
        Triangle triangle = floorTriangle(1);
        Vector3 localFront = frontNormal(triangle);
        for (IConvexShape other : otherShapes()) {
            boolean otherIsTriangle = other instanceof Triangle;
            for (int i = 0; i < 300; ++i) {
                Quaternion qt = randomOrientation(random);
                Vector3 worldFront = Quaternion.transform(localFront, qt, new Vector3());
                // The other shape slightly overlapping the triangle's center from the front or the back.
                boolean front = (i & 1) == 0;
                Quaternion qo;
                float depthTarget = 0.05f;
                Vector3 offset;
                if (otherIsTriangle) {
                    // Zero thickness triangles can't overlap: a parallel triangle flipped to face the other way, 0.05
                    // away (inside the speculative margin), either in front facing back at it or behind back to back.
                    qo = Quaternion.concatenate(Quaternion.createFromAxisAngle(new Vector3(1, 0, 0), (float) Math.PI), qt);
                    offset = new Vector3(worldFront).scale(front ? 0.05f : -0.05f);
                } else {
                    qo = randomOrientation(random);
                    float support = supportAlong(other, qo, worldFront);
                    offset = new Vector3(worldFront).scale((front ? 1 : -1) * (support - depthTarget));
                }
                ConvexContactManifold ab = test(triangle, other, offset, qt, qo);
                ConvexContactManifold ba = test(other, triangle, new Vector3(offset).negate(), qo, qt);
                String what = other + " " + (front ? "in front" : "behind") + " case " + i;
                if (front) {
                    assertTrue(ab.count > 0, "triangle-first: " + what);
                    assertTrue(ba.count > 0, "triangle-second: " + what);
                    // Normal points from B to A: from the triangle toward the other shape when the triangle is B.
                    assertTrue(Vector3.dot(ba.normal, worldFront) > 0.9f, "normal along the front: " + what + " " + ba.normal);
                    for (int c = 0; c < ba.count; ++c)
                        assertTrue(ba.get(c).depth < depthTarget + 0.02f && ba.get(c).depth > -0.2f, what + " depth " + ba.get(c).depth);
                } else {
                    assertEquals(0, ab.count, "triangle-first: " + what);
                    assertEquals(0, ba.count, "triangle-second: " + what);
                }
            }
        }
    }

    /** Extent of a shape (at the origin with orientation q) along the world direction -d, i.e. how far it reaches back toward a plane along d. */
    private static float supportAlong(IConvexShape shape, Quaternion q, Vector3 direction) {
        Vector3 local = Quaternion.transformByConjugate(new Vector3(direction).negate(), q, new Vector3());
        Vector3 s = new Vector3();
        float margin = 0;
        if (shape instanceof Sphere sphere) {
            margin = sphere.radius;
        } else if (shape instanceof Capsule capsule) {
            SupportFinder.CAPSULE.computeLocalSupport(capsule, local, s);
            margin = capsule.radius;
        } else if (shape instanceof Box box) {
            SupportFinder.BOX.computeLocalSupport(box, local, s);
        } else if (shape instanceof Cylinder cylinder) {
            SupportFinder.CYLINDER.computeLocalSupport(cylinder, local, s);
        } else if (shape instanceof ConvexHull hull) {
            SupportFinder.CONVEX_HULL.computeLocalSupport(hull, local, s);
        } else if (shape instanceof Triangle triangle) {
            // The other triangle lies in a plane through its own origin offset; its support toward the plane is the
            // centroid's height (all vertices coplanar), measured along the direction.
            Vector3 centroid = new Vector3(triangle.a).add(triangle.b).add(triangle.c).scale(1f / 3f);
            return -Vector3.dot(Quaternion.transform(centroid, q, new Vector3()), direction);
        }
        return Vector3.dot(s, local) + margin;
    }

    @Test
    void degenerateTrianglesGenerateNoContacts() {
        Triangle sliver = new Triangle(new Vector3(-1, 0, 0), new Vector3(1, 0, 0), new Vector3(0.5f, 0, 0));
        Triangle point = new Triangle(new Vector3(), new Vector3(), new Vector3());
        for (Triangle degenerate : new Triangle[]{sliver, point}) {
            for (IConvexShape other : otherShapes()) {
                for (float y : new float[]{0.2f, -0.2f, 0}) {
                    ConvexContactManifold m = test(degenerate, other, new Vector3(0, y, 0), Quaternion.identity(), Quaternion.identity());
                    assertEquals(0, m.count, degenerate + " vs " + other);
                    m = test(other, degenerate, new Vector3(0, y, 0), Quaternion.identity(), Quaternion.identity());
                    assertEquals(0, m.count, other + " vs " + degenerate);
                }
            }
        }
    }

    /** A box resting flat on a large triangle gets a full four contact face manifold at the right depth. */
    @Test
    void boxRestingOnTriangleHasFourFaceContacts() {
        Triangle floor = floorTriangle(4);
        Box box = new Box(1, 1, 1);
        Random random = new Random(6);
        for (int i = 0; i < 50; ++i) {
            Quaternion spin = Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), random.nextFloat() * 6.28f);
            Quaternion tilt = randomOrientation(random);
            // Rotate the whole configuration: the box stays 0.01 into the floor along the floor normal.
            Vector3 up = Quaternion.transform(new Vector3(0, 1, 0), tilt, new Vector3());
            Vector3 offset = new Vector3(up).scale(0.49f);
            ConvexContactManifold m = test(floor, box, offset, tilt, Quaternion.concatenate(spin, tilt));
            assertEquals(4, m.count);
            assertEquals(-1, Vector3.dot(m.normal, up), 1e-4f, "normal points from the box (B) down to the triangle (A)");
            for (int c = 0; c < 4; ++c) {
                assertEquals(0.01f, m.get(c).depth, 1e-4f);
                boolean flagged = (m.get(c).featureId & MeshReduction.FACE_COLLISION_FLAG) != 0;
                assertEquals(c == 0, flagged, "only the first contact carries the face collision flag, contact " + c + " id " + m.get(c).featureId);
            }
        }
    }

    /** Contacts are reported on the triangle's surface plane (within the depth) for every shape type. */
    @Test
    void contactsLieBetweenTheSurfaces() {
        Random random = new Random(7);
        Triangle floor = floorTriangle(3);
        for (IConvexShape other : otherShapes()) {
            if (other instanceof Triangle)
                continue;
            for (int i = 0; i < 200; ++i) {
                Quaternion qo = randomOrientation(random);
                float support = supportAlong(other, qo, new Vector3(0, 1, 0));
                float penetration = random.nextFloat() * 0.1f;
                Vector3 offset = new Vector3(random.nextFloat() - 0.5f, support - penetration, random.nextFloat() - 0.5f);
                ConvexContactManifold m = test(other, floor, new Vector3(offset).negate(), qo, Quaternion.identity());
                assertTrue(m.count > 0, other + " case " + i);
                assertTrue(m.normal.y > 0.99f, "normal points from the floor (B) up to the shape (A): " + m.normal);
                for (int c = 0; c < m.count; ++c) {
                    ConvexContactManifold.Contact contact = m.get(c);
                    // Contact position in the floor's space: offsets are relative to A (the shape at 'offset').
                    float height = contact.offset.y + offset.y;
                    assertTrue(height > -penetration - 0.02f && height < 0.02f, other + " contact height " + height + " depth " + contact.depth);
                    assertTrue(contact.depth <= penetration + 1e-3f, other + " depth " + contact.depth + " > " + penetration);
                }
            }
        }
    }
}
