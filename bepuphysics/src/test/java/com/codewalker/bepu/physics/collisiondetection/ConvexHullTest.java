package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.ConvexHullHelper;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.RayHit;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

/** Tests for hull construction, the hull shape and the hull pair testers. */
class ConvexHullTest {
    private final CollisionTaskRegistry registry = CollisionTaskRegistry.createDefault();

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

    /** Box corners plus points on faces, edges and inside, which must all be dropped. */
    static Vector3[] boxPoints(float hx, float hy, float hz, Random random) {
        List<Vector3> points = new ArrayList<>();
        for (int i = 0; i < 8; ++i)
            points.add(new Vector3((i & 1) == 0 ? -hx : hx, (i & 2) == 0 ? -hy : hy, (i & 4) == 0 ? -hz : hz));
        for (int i = 0; i < 40; ++i) {
            float x = (random.nextFloat() * 2 - 1) * hx, y = (random.nextFloat() * 2 - 1) * hy, z = (random.nextFloat() * 2 - 1) * hz;
            switch (i % 4) {
                case 0 -> points.add(new Vector3(hx, y, z)); // On a face.
                case 1 -> points.add(new Vector3(x, -hy, hz)); // On an edge.
                case 2 -> points.add(new Vector3(x, y, z)); // Inside.
                default -> points.add(new Vector3(x, hy, z)); // On another face.
            }
        }
        java.util.Collections.shuffle(points, random);
        return points.toArray(new Vector3[0]);
    }

    static ConvexHull cubeHull(float hx, float hy, float hz) {
        return new ConvexHull(boxPoints(hx, hy, hz, new Random(42)));
    }

    /**
     * Checks that the hull is convex, outward facing and contains every input point; with {@code strictTopology}, also
     * that it is a closed polyhedron with no overlapping faces. (Like bepu's, the builder can emit overlapping nearly
     * coplanar faces for ill-conditioned inputs such as nearly coincident points, so that check is only made for
     * well-conditioned point sets.)
     */
    private static void checkHullValidity(ConvexHull hull, Vector3[] inputPoints, Vector3 center, boolean strictTopology) {
        float scale = 0;
        for (Vector3 p : inputPoints)
            scale = Math.max(scale, Vector3.distance(p, center));
        float epsilon = scale * 1e-3f;
        Set<Long> directedEdges = new HashSet<>();
        int edgeCount = 0;
        for (int f = 0; f < hull.faceCount(); ++f) {
            int count = hull.faceVertexCount(f);
            assertTrue(count >= 3, "face " + f + " has " + count + " vertices");
            Vector3 normal = hull.boundingPlaneNormals[f];
            assertEquals(1, normal.length(), 1e-4f);
            for (int i = 0; i < count; ++i) {
                int vertex = hull.faceVertex(f, i);
                // Face vertices lie on the face plane.
                assertEquals(hull.boundingPlaneOffsets[f], Vector3.dot(hull.points[vertex], normal), epsilon, "vertex off its face plane");
                int next = hull.faceVertex(f, (i + 1) % count);
                // Each directed edge appears once: faces are consistently wound.
                boolean added = directedEdges.add(((long) vertex << 32) | next);
                assertTrue(added || !strictTopology, "duplicate directed edge " + vertex + "->" + next);
                ++edgeCount;
            }
            // Every input point is behind every face plane.
            for (Vector3 p : inputPoints)
                assertTrue(Vector3.dot(new Vector3().sub(p, center), normal) <= hull.boundingPlaneOffsets[f] + epsilon, "point outside face " + f);
            // Faces are convex polygons wound counterclockwise around the outward normal.
            for (int i = 0; i < count; ++i) {
                Vector3 a = hull.points[hull.faceVertex(f, i)], b = hull.points[hull.faceVertex(f, (i + 1) % count)], c = hull.points[hull.faceVertex(f, (i + 2) % count)];
                Vector3 turn = new Vector3().cross(new Vector3().sub(b, a), new Vector3().sub(c, b));
                assertTrue(Vector3.dot(turn, normal) > -epsilon * epsilon, "face " + f + " is not convex/counterclockwise");
            }
        }
        if (!strictTopology)
            return;
        // Closed: every directed edge has its reverse.
        for (long e : directedEdges)
            assertTrue(directedEdges.contains((e << 32) | (e >>> 32)), "open edge");
        // Euler characteristic of a convex polyhedron.
        assertEquals(2, hull.points.length - edgeCount / 2 + hull.faceCount());
    }

    @Test
    void cubeHullDropsInteriorAndCoplanarPoints() {
        Random random = new Random(1);
        Vector3[] points = boxPoints(1, 0.5f, 2, random);
        Vector3 center = new Vector3();
        ConvexHull hull = new ConvexHull(points, center);
        assertTrue(center.epsilonEquals(new Vector3(), 1e-5f), "center " + center);
        assertEquals(8, hull.points.length);
        assertEquals(6, hull.faceCount());
        for (int f = 0; f < 6; ++f)
            assertEquals(4, hull.faceVertexCount(f));
        checkHullValidity(hull, points, center, true);
    }

    @Test
    void randomPointCloudsProduceValidHulls() {
        Random random = new Random(2);
        for (int iteration = 0; iteration < 200; ++iteration) {
            int count = 4 + random.nextInt(iteration < 100 ? 20 : 300);
            Vector3[] points = new Vector3[count];
            Vector3 offset = new Vector3(random.nextFloat() * 10 - 5, random.nextFloat() * 10 - 5, random.nextFloat() * 10 - 5);
            for (int i = 0; i < count; ++i) {
                if (iteration % 3 == 0) {
                    // Points on a sphere: every point is on the hull.
                    points[i] = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).normalize().add(offset);
                } else {
                    points[i] = new Vector3(random.nextFloat() * 3, random.nextFloat(), random.nextFloat() * 2).add(offset);
                }
            }
            Vector3 center = new Vector3();
            ConvexHull hull;
            try {
                hull = new ConvexHull(points, center);
            } catch (IllegalArgumentException e) {
                fail("iteration " + iteration + ": " + e.getMessage());
                return;
            }
            checkHullValidity(hull, points, center, false);
            // Hull vertices are input points.
            for (Vector3 p : hull.points) {
                boolean found = false;
                for (Vector3 q : points)
                    found |= Vector3.distanceSquared(new Vector3(p).add(center), q) < 1e-8f;
                assertTrue(found);
            }
        }
    }

    @Test
    void wellConditionedHullsAreClosedPolyhedra() {
        // Fibonacci sphere points: evenly spread, so no nearly coincident points. (At a few hundred points, four lattice
        // neighbors can be coplanar within the plane epsilon and the builder can emit an overlapping face, as bepu's does.)
        for (int count : new int[]{4, 12, 50, 100}) {
            Vector3[] points = new Vector3[count];
            for (int i = 0; i < count; ++i) {
                float y = 1 - 2 * (i + 0.5f) / count;
                float r = (float) Math.sqrt(1 - y * y);
                float phi = i * 2.39996323f;
                points[i] = new Vector3((float) Math.cos(phi) * r * 2, y * 2, (float) Math.sin(phi) * r * 2).add(1, 2, 3);
            }
            Vector3 center = new Vector3();
            ConvexHull hull = new ConvexHull(points, center);
            assertEquals(count, hull.points.length, "every point is on the hull");
            checkHullValidity(hull, points, center, true);
        }
        // Random clouds inside a box with few points.
        Random random = new Random(9);
        for (int iteration = 0; iteration < 100; ++iteration) {
            Vector3[] points = new Vector3[8 + random.nextInt(12)];
            for (int i = 0; i < points.length; ++i)
                points[i] = new Vector3(random.nextFloat() * 3, random.nextFloat(), random.nextFloat() * 2);
            Vector3 center = new Vector3();
            checkHullValidity(new ConvexHull(points, center), points, center, true);
        }
    }

    @Test
    void degeneratePointSetsAreRejected() {
        Vector3[] flat = {new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 0, 1), new Vector3(1, 0, 1), new Vector3(0.5f, 0, 0.3f)};
        assertThrows(IllegalArgumentException.class, () -> new ConvexHull(flat));
        Vector3[] line = {new Vector3(0, 0, 0), new Vector3(1, 1, 1), new Vector3(2, 2, 2), new Vector3(3, 3, 3)};
        assertThrows(IllegalArgumentException.class, () -> new ConvexHull(line));
        assertThrows(IllegalArgumentException.class, () -> new ConvexHull(new Vector3[]{new Vector3(), new Vector3(), new Vector3(), new Vector3()}));
        // A tetrahedron is the smallest valid hull.
        ConvexHull tetrahedron = new ConvexHull(new Vector3[]{new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 1, 0), new Vector3(0, 0, 1)});
        assertEquals(4, tetrahedron.faceCount());
    }

    @Test
    void centerAndInertiaMatchBox() {
        Random random = new Random(3);
        Vector3[] points = boxPoints(1, 0.5f, 2, random);
        for (Vector3 p : points)
            p.add(3, -2, 7);
        Vector3 center = new Vector3();
        ConvexHull hull = new ConvexHull(points, center);
        assertTrue(center.epsilonEquals(new Vector3(3, -2, 7), 1e-4f), "center " + center);
        BodyInertia hullInertia = hull.computeInertia(2);
        BodyInertia boxInertia = new Box(2, 1, 4).computeInertia(2);
        assertEquals(boxInertia.inverseMass, hullInertia.inverseMass, 1e-6f);
        var h = hullInertia.inverseInertiaTensor;
        var bx = boxInertia.inverseInertiaTensor;
        assertEquals(bx.xx, h.xx, 1e-3f * bx.xx);
        assertEquals(bx.yy, h.yy, 1e-3f * bx.yy);
        assertEquals(bx.zz, h.zz, 1e-3f * bx.zz);
        assertEquals(0, h.yx, 1e-4f);
        assertEquals(0, h.zx, 1e-4f);
        assertEquals(0, h.zy, 1e-4f);
        // Off-center tetrahedron: its centroid is the average of its vertices.
        Vector3 tetraCenter = new Vector3();
        new ConvexHull(new Vector3[]{new Vector3(0, 0, 0), new Vector3(4, 0, 0), new Vector3(0, 4, 0), new Vector3(0, 0, 4)}, tetraCenter);
        assertTrue(tetraCenter.epsilonEquals(new Vector3(1, 1, 1), 1e-4f), "tetrahedron center " + tetraCenter);
    }

    @Test
    void boundsAndRaysMatchBox() {
        Random random = new Random(4);
        ConvexHull hull = cubeHull(1, 0.5f, 2);
        Box box = new Box(2, 1, 4);
        RayHit hullHit = new RayHit(), boxHit = new RayHit();
        int hits = 0;
        for (int i = 0; i < 500; ++i) {
            Quaternion q = randomOrientation(random);
            Vector3 hullMin = new Vector3(), hullMax = new Vector3(), boxMin = new Vector3(), boxMax = new Vector3();
            hull.computeBounds(q, hullMin, hullMax);
            box.computeBounds(q, boxMin, boxMax);
            assertTrue(hullMin.epsilonEquals(boxMin, 1e-4f) && hullMax.epsilonEquals(boxMax, 1e-4f));
            RigidPose pose = new RigidPose(new Vector3(random.nextFloat(), random.nextFloat(), random.nextFloat()), q);
            Vector3 origin = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).scale(12);
            Vector3 direction = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).scale(-origin.length() * 0.3f).add(new Vector3(origin).scale(-0.2f));
            boolean hullResult = hull.rayTest(pose, origin, direction, hullHit);
            boolean boxResult = box.rayTest(pose, origin, direction, boxHit);
            assertEquals(boxResult, hullResult, "ray " + i);
            if (boxResult) {
                ++hits;
                assertEquals(boxHit.t, hullHit.t, 1e-3f * Math.max(1, boxHit.t));
                if (boxHit.t > 0)
                    assertTrue(boxHit.normal.epsilonEquals(hullHit.normal, 1e-3f), boxHit.normal + " vs " + hullHit.normal);
            }
        }
        assertTrue(hits > 50, "hits " + hits);
        assertEquals(new Vector3(1, 0.5f, 2).length(), hull.maximumRadius(), 1e-5f);
    }

    /**
     * A cube hull must collide like the equivalent box: same normal and deepest depth as the exact box testers, for
     * every partner shape type.
     */
    @Test
    void cubeHullCollidesLikeBox() {
        Random random = new Random(5);
        ConvexHull hull = cubeHull(0.6f, 0.4f, 0.8f);
        Box box = new Box(1.2f, 0.8f, 1.6f);
        IConvexShape[] partners = {new Sphere(0.5f), new Capsule(0.3f, 1), new Box(0.7f, 1.1f, 0.5f), new Cylinder(0.4f, 0.9f), hull};
        int compared = 0, localMinima = 0;
        for (int iteration = 0; iteration < 6000; ++iteration) {
            IConvexShape partner = partners[iteration % partners.length];
            IConvexShape boxEquivalent = partner == hull ? box : partner;
            Vector3 offsetB = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).scale(3);
            Quaternion qa = randomOrientation(random), qb = randomOrientation(random);
            ConvexContactManifold viaHull = test(partner, hull, offsetB, qa, qb);
            ConvexContactManifold viaBox = test(boxEquivalent, box, offsetB, qa, qb);
            if (viaBox.count == 0)
                continue;
            // The box testers are exact; the hull testers use the depth refiner, a local search that can settle in a
            // local minimum for deep penetrations (as in bepu). Compare clearly touching, shallow cases.
            float trueDepth = penetration(boxEquivalent, box, offsetB, qa, qb, viaBox.normal);
            if (trueDepth < 0.01f || trueDepth > 0.1f)
                continue;
            ++compared;
            assertTrue(viaHull.count > 0);
            float hullDeepest = deepest(viaHull), boxDeepest = deepest(viaBox);
            String context = "iteration " + iteration + " partner " + partner + "\nhull " + viaHull + "\nbox " + viaBox
                    + "\npenetration along hull normal " + penetration(boxEquivalent, box, offsetB, qa, qb, viaHull.normal)
                    + " along box normal " + penetration(boxEquivalent, box, offsetB, qa, qb, viaBox.normal);
            float hullNormalDepth = penetration(boxEquivalent, box, offsetB, qa, qb, viaHull.normal);
            // Always: the hull manifold is consistent with its own normal, and close to the true minimum.
            assertEquals(hullNormalDepth, hullDeepest, 5e-3f, context);
            assertTrue(hullNormalDepth <= trueDepth + 0.01f, context);
            if (Math.abs(hullNormalDepth - trueDepth) < 1e-3f) {
                // (Normals can still differ where the depth landscape is flat, e.g. near edge-edge configurations.)
                assertEquals(boxDeepest, hullDeepest, 5e-3f, context);
            } else {
                ++localMinima;
            }
        }
        assertTrue(compared > 300, "compared " + compared);
        assertTrue(localMinima * 50 < compared, "local minima " + localMinima + " of " + compared);
    }

    @SuppressWarnings({"unchecked", "rawtypes"})
    private static SupportFinder finderFor(IConvexShape shape) {
        return switch (shape.typeId()) {
            case Sphere.ID -> SupportFinder.SPHERE;
            case Capsule.ID -> SupportFinder.CAPSULE;
            case Box.ID -> SupportFinder.BOX;
            case Cylinder.ID -> SupportFinder.CYLINDER;
            default -> SupportFinder.CONVEX_HULL;
        };
    }

    /** Overlap of the shapes' projections onto the normal (pointing from B to A), including margins. */
    @SuppressWarnings({"unchecked", "rawtypes"})
    static float penetration(IConvexShape a, IConvexShape b, Vector3 offsetB, Quaternion qa, Quaternion qb, Vector3 normal) {
        SupportFinder fa = finderFor(a), fb = finderFor(b);
        Vector3 sa = new Vector3(), sb = new Vector3(), scratch = new Vector3();
        fa.computeSupport(a, com.codewalker.bepu.utilities.Matrix3x3.createFromQuaternion(qa), new Vector3(normal).negate(), sa, scratch);
        fb.computeSupport(b, com.codewalker.bepu.utilities.Matrix3x3.createFromQuaternion(qb), normal, sb, scratch);
        sb.add(offsetB);
        float depth = Vector3.dot(sb, normal) - Vector3.dot(sa, normal);
        if (fa.hasMargin())
            depth += fa.margin(a);
        if (fb.hasMargin())
            depth += fb.margin(b);
        return depth;
    }

    private static float deepest(ConvexContactManifold m) {
        float d = -Float.MAX_VALUE;
        for (int i = 0; i < m.count; ++i)
            d = Math.max(d, m.contacts[i].depth);
        return d;
    }

    @Test
    void cubeHullRestingOnBoxHasFourContacts() {
        ConvexHull hull = cubeHull(0.5f, 0.5f, 0.5f);
        ConvexContactManifold m = test(new Box(4, 1, 4), hull, new Vector3(0, 0.99f, 0), Quaternion.identity(), Quaternion.identity());
        assertEquals(4, m.count, m.toString());
        assertTrue(m.normal.epsilonEquals(new Vector3(0, -1, 0), 1e-4f), "normal " + m.normal);
        for (int i = 0; i < 4; ++i) {
            assertEquals(0.01f, m.contacts[i].depth, 1e-4f);
            assertEquals(0.5f, Math.abs(m.contacts[i].offset.x), 1e-4f);
            assertEquals(0.5f, Math.abs(m.contacts[i].offset.z), 1e-4f);
        }
        // Hull on hull (A above B).
        m = test(hull, hull, new Vector3(0.2f, -0.98f, 0.1f), Quaternion.identity(), Quaternion.identity());
        assertEquals(4, m.count, m.toString());
        assertTrue(m.normal.epsilonEquals(new Vector3(0, 1, 0), 1e-4f), "normal " + m.normal);
        for (int i = 0; i < 4; ++i)
            assertEquals(0.02f, m.contacts[i].depth, 1e-4f);
    }

    @Test
    void flippedPairsAreConsistentAndFinite() {
        Random random = new Random(6);
        ConvexHull tetra = new ConvexHull(new Vector3[]{new Vector3(0, 0, 0), new Vector3(1.2f, 0, 0), new Vector3(0, 1, 0.2f), new Vector3(0.3f, 0.2f, 1.1f)});
        Vector3[] cloud = new Vector3[40];
        for (int i = 0; i < cloud.length; ++i)
            cloud[i] = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).normalize().mul(new Vector3(0.6f, 0.4f, 0.8f));
        ConvexHull ellipsoid = new ConvexHull(cloud);
        IConvexShape[] shapes = {new Sphere(0.5f), new Capsule(0.3f, 1), new Box(1, 0.7f, 1.3f), new Cylinder(0.4f, 1), tetra, ellipsoid};
        int withContacts = 0;
        for (int iteration = 0; iteration < 3000; ++iteration) {
            IConvexShape a = shapes[random.nextInt(shapes.length)];
            IConvexShape b = shapes[random.nextInt(shapes.length)];
            if (a.typeId() != ConvexHull.ID && b.typeId() != ConvexHull.ID)
                continue;
            Vector3 offsetB = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).scale(2.2f);
            Quaternion qa = randomOrientation(random), qb = randomOrientation(random);
            ConvexContactManifold ab = test(a, b, offsetB, qa, qb);
            assertTrue(ab.count <= 4);
            if (ab.count > 0) {
                ++withContacts;
                assertEquals(1, ab.normal.length(), 1e-3f);
                for (int c = 0; c < ab.count; ++c) {
                    assertTrue(ab.contacts[c].offset.isFinite() && Float.isFinite(ab.contacts[c].depth), ab.toString());
                    assertTrue(ab.contacts[c].offset.length() < 5, "contact far away: " + ab);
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
        assertTrue(withContacts > 300, "with contacts " + withContacts);
    }

    @Test
    void hullDataReportsOriginalIndices() {
        Vector3[] points = {new Vector3(0, 0, 0), new Vector3(0.1f, 0.1f, 0.1f), new Vector3(1, 0, 0), new Vector3(0, 1, 0), new Vector3(0, 0, 1)};
        ConvexHullHelper.HullData data = ConvexHullHelper.computeHull(points);
        assertEquals(4, data.originalVertexMapping.length);
        for (int index : data.originalVertexMapping)
            assertNotEquals(1, index, "interior point must not be a hull vertex");
        assertEquals(4, data.faceCount());
        for (int f = 0; f < 4; ++f)
            assertEquals(3, data.getFace(f).length);
    }
}
