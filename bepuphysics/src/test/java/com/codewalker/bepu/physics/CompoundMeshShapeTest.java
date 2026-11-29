package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.BigCompound;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Compound;
import com.codewalker.bepu.physics.collidables.CompoundBuilder;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.IBoundsQueryableCompound;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.TreeSet;

import static org.junit.jupiter.api.Assertions.*;

/** Compound, BigCompound and Mesh shapes on their own: inertia, bounds, overlap queries and ray tests. */
class CompoundMeshShapeTest {
    private static void assertInverseInertiaEquals(Symmetric3x3 expected, Symmetric3x3 actual, float relativeTolerance) {
        float[] e = {expected.xx, expected.yx, expected.yy, expected.zx, expected.zy, expected.zz};
        float[] a = {actual.xx, actual.yx, actual.yy, actual.zx, actual.zy, actual.zz};
        float scale = Math.max(Math.abs(expected.xx), Math.max(Math.abs(expected.yy), Math.abs(expected.zz)));
        for (int i = 0; i < 6; ++i)
            assertEquals(e[i], a[i], relativeTolerance * scale, "component " + i + ": " + expected + " vs " + actual);
    }

    /** Two unit cubes side by side have the inertia of one 2x1x1 box of twice the mass. */
    @Test
    void compoundOfBoxesMatchesSingleBox() {
        Shapes shapes = new Shapes();
        CompoundBuilder builder = new CompoundBuilder(shapes);
        Box cube = new Box(1, 1, 1);
        builder.add(cube, new RigidPose(new Vector3(2.5f, 1, 0)), 1);
        builder.add(cube, new RigidPose(new Vector3(3.5f, 1, 0)), 1);
        CompoundBuilder.Result result = builder.buildDynamicCompound();
        assertEquals(3, result.center.x, 1e-6f);
        assertEquals(1, result.center.y, 1e-6f);
        assertEquals(-0.5f, result.children[0].localPosition.x, 1e-6f);
        assertEquals(0.5f, result.children[1].localPosition.x, 1e-6f);
        BodyInertia expected = new Box(2, 1, 1).computeInertia(2);
        assertEquals(expected.inverseMass, result.inertia.inverseMass, 1e-6f);
        assertInverseInertiaEquals(expected.inverseInertiaTensor, result.inertia.inverseInertiaTensor, 1e-5f);

        // The same inertia from the compound itself, given the child masses.
        Compound compound = new Compound(result.children);
        BodyInertia computed = CompoundBuilder.computeInertia(compound, new float[]{1, 1}, shapes);
        assertInverseInertiaEquals(expected.inverseInertiaTensor, computed.inverseInertiaTensor, 1e-5f);
    }

    @Test
    void compoundBoundsFollowOrientation() {
        Shapes shapes = new Shapes();
        TypedIndex sphere = shapes.add(new Sphere(0.5f));
        TypedIndex box = shapes.add(new Box(1, 1, 1));
        Compound compound = new Compound(new CompoundChild[]{
                new CompoundChild(new Vector3(2, 0, 0), Quaternion.identity(), sphere),
                new CompoundChild(new Vector3(0, 0, 0), Quaternion.identity(), box)});
        TypedIndex index = shapes.add(compound);
        Vector3 min = new Vector3(), max = new Vector3();
        shapes.updateBounds(Quaternion.identity(), index, min, max);
        assertEquals(-0.5f, min.x, 1e-5f);
        assertEquals(2.5f, max.x, 1e-5f);
        assertEquals(0.5f, max.y, 1e-5f);
        // A quarter turn about z takes the sphere to +y.
        shapes.updateBounds(Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2), index, min, max);
        assertEquals(2.5f, max.y, 1e-5f);
        assertEquals(0.5f, max.x, 1e-5f);
        assertEquals(-0.5f, min.y, 1e-5f);
    }

    /** BigCompound's tree queries and ray tests agree with Compound's brute force versions. */
    @Test
    void bigCompoundMatchesCompound() {
        Shapes shapes = new Shapes();
        Random random = new Random(5);
        CompoundChild[] children = new CompoundChild[40];
        for (int i = 0; i < children.length; ++i) {
            TypedIndex shape = i % 2 == 0 ? shapes.add(new Sphere(0.2f + random.nextFloat() * 0.5f))
                    : shapes.add(new Box(0.2f + random.nextFloat(), 0.2f + random.nextFloat(), 0.2f + random.nextFloat()));
            Vector3 position = new Vector3(random.nextFloat() * 10 - 5, random.nextFloat() * 10 - 5, random.nextFloat() * 10 - 5);
            Quaternion orientation = Quaternion.createFromAxisAngle(new Vector3(random.nextFloat(), random.nextFloat(), random.nextFloat() + 0.1f).normalize(), random.nextFloat() * 6);
            children[i] = new CompoundChild(position, orientation, shape);
        }
        Compound compound = new Compound(children);
        BigCompound big = new BigCompound(children, shapes);
        IntList fromCompound = new IntList(16), fromBig = new IntList(16);
        for (int q = 0; q < 50; ++q) {
            Vector3 center = new Vector3(random.nextFloat() * 12 - 6, random.nextFloat() * 12 - 6, random.nextFloat() * 12 - 6);
            Vector3 half = new Vector3(random.nextFloat() * 2, random.nextFloat() * 2, random.nextFloat() * 2);
            Vector3 min = new Vector3().sub(center, half), max = new Vector3(center).add(half);
            fromCompound.clear();
            fromBig.clear();
            compound.findLocalOverlaps(min, max, shapes, fromCompound);
            big.findLocalOverlaps(min, max, shapes, fromBig);
            assertEquals(sorted(fromCompound), sorted(fromBig), "query " + q);
        }
        RigidPose pose = new RigidPose(new Vector3(1, 2, 3), Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), 0.7f));
        int hits = 0;
        for (int r = 0; r < 100; ++r) {
            // Aim near a random child (in world space) from far away, so most rays hit something.
            Vector3 target = Quaternion.transform(children[random.nextInt(children.length)].localPosition, pose.orientation);
            target.add(pose.position).add(new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f));
            Vector3 origin = new Vector3(random.nextFloat() * 20 - 10, random.nextFloat() * 20 - 10, -20);
            Vector3 direction = new Vector3().sub(target, origin);
            float[] tCompound = closestHit(compound, pose, origin, direction, shapes);
            float[] tBig = closestHit(big, pose, origin, direction, shapes);
            assertEquals(tCompound[1], tBig[1], "ray " + r + " child");
            if (tCompound[1] >= 0) {
                ++hits;
                assertEquals(tCompound[0], tBig[0], 1e-5f, "ray " + r);
            }
        }
        assertTrue(hits > 50, "enough rays hit: " + hits);
    }

    private static TreeSet<Integer> sorted(IntList list) {
        TreeSet<Integer> set = new TreeSet<>();
        for (int i = 0; i < list.count; ++i)
            set.add(list.get(i));
        return set;
    }

    /** Returns {t, childIndex} of the closest hit, child -1 if none. */
    private static float[] closestHit(IBoundsQueryableCompound shape, RigidPose pose, Vector3 origin, Vector3 direction, Shapes shapes) {
        float[] result = {Float.MAX_VALUE, -1};
        FloatRef maximumT = new FloatRef();
        maximumT.value = Float.MAX_VALUE;
        shape.rayTest(pose, origin, direction, maximumT, shapes, new IBoundsQueryableCompound.ChildRayHitHandler() {
            @Override
            public void onRayHit(int childIndex, float t, Vector3 normal, FloatRef maximumT) {
                if (t < result[0]) {
                    result[0] = t;
                    result[1] = childIndex;
                }
                maximumT.value = Math.min(maximumT.value, t);
            }
        });
        return result;
    }

    /** A closed box surface has the volume inertia of a box, whether or not it is centered on the origin. */
    @Test
    void closedMeshInertiaMatchesBox() {
        Mesh mesh = new Mesh(TestMeshes.box(1, 0.5f, 1.5f, new Vector3(3, -2, 1)), new Vector3(1, 1, 1));
        Vector3 center = mesh.computeClosedCenterOfMass();
        assertEquals(3, center.x, 1e-5f);
        assertEquals(-2, center.y, 1e-5f);
        assertEquals(1, center.z, 1e-5f);
        Vector3 recenteredBy = new Vector3();
        BodyInertia inertia = mesh.computeClosedInertia(4, recenteredBy);
        assertEquals(3, recenteredBy.x, 1e-5f);
        BodyInertia expected = new Box(2, 1, 3).computeInertia(4);
        assertEquals(expected.inverseMass, inertia.inverseMass, 1e-6f);
        assertInverseInertiaEquals(expected.inverseInertiaTensor, inertia.inverseInertiaTensor, 1e-4f);
        // Recentering moved the triangles: the mesh is now centered on its local origin.
        Vector3 min = new Vector3(), max = new Vector3();
        mesh.computeBounds(Quaternion.identity(), min, max);
        assertEquals(-1, min.x, 1e-5f);
        assertEquals(1.5f, max.z, 1e-5f);
    }

    @Test
    void meshScaleAppliesToBoundsQueriesAndRays() {
        Mesh mesh = new Mesh(TestMeshes.flatGrid(4, 1), new Vector3(2, 1, 0.5f));
        Vector3 min = new Vector3(), max = new Vector3();
        mesh.computeBounds(Quaternion.identity(), min, max);
        assertEquals(-4, min.x, 1e-5f);
        assertEquals(4, max.x, 1e-5f);
        assertEquals(-1, min.z, 1e-5f);
        assertEquals(1, max.z, 1e-5f);
        // A query in scaled local space finds the cells under it: x in [3, 4] is the last column (2 triangles per cell, 4 rows).
        IntList overlaps = new IntList(16);
        mesh.findLocalOverlaps(new Vector3(3.1f, -0.1f, -1), new Vector3(3.9f, 0.1f, 1), new Shapes(), overlaps);
        assertEquals(8, overlaps.count, "the four cells of the last column");

        Shapes shapes = new Shapes();
        RigidPose pose = new RigidPose(new Vector3(0, 1, 0));
        float[] hit = closestHit(mesh, pose, new Vector3(3.5f, 5, 0.25f), new Vector3(0, -2, 0), shapes);
        assertEquals(2, hit[0], 1e-5f, "ray from y = 5 at speed 2 reaches y = 1 at t = 2");
        assertTrue(hit[1] >= 24, "hit a triangle of the last column: " + hit[1]);
        float[] miss = closestHit(mesh, pose, new Vector3(4.5f, 5, 0), new Vector3(0, -1, 0), shapes);
        assertEquals(-1, miss[1], "outside the scaled extent");
    }

    @Test
    void compoundRemovalRemovesChildren() {
        Shapes shapes = new Shapes();
        TypedIndex sphere = shapes.add(new Sphere(1));
        TypedIndex box = shapes.add(new Box(1, 1, 1));
        TypedIndex compound = shapes.add(new Compound(new CompoundChild[]{
                new CompoundChild(new Vector3(), Quaternion.identity(), sphere),
                new CompoundChild(new Vector3(1, 0, 0), Quaternion.identity(), box)}));
        TypedIndex keep = shapes.add(new Sphere(2));
        shapes.recursivelyRemoveAndDispose(compound);
        List<TypedIndex> added = new ArrayList<>();
        // Freed slots are reused: new shapes of the removed types land in the removed children's slots.
        added.add(shapes.add(new Sphere(3)));
        added.add(shapes.add(new Box(2, 2, 2)));
        assertEquals(sphere.index(), added.get(0).index(), "sphere slot reused");
        assertEquals(box.index(), added.get(1).index(), "box slot reused");
        assertEquals(2f, ((Sphere) shapes.getShape(keep.type(), keep.index())).radius, "unrelated shapes survive");
    }
}
