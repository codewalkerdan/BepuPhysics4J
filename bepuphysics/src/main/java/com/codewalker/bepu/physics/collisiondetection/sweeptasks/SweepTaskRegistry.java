package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collisiondetection.SupportFinder;

/** Sweep tasks by shape type pair. Port of bepu's {@code SweepTaskRegistry} and {@code DefaultTypes.CreateDefaultSweepTaskRegistry}. */
public final class SweepTaskRegistry {
    private SweepTask[][] matrix = new SweepTask[9][9];

    public void register(SweepTask task) {
        int a = task.shapeTypeIndexA(), b = task.shapeTypeIndexB();
        int highest = Math.max(a, b);
        if (highest >= matrix.length) {
            SweepTask[][] resized = new SweepTask[highest + 1][highest + 1];
            for (int i = 0; i < matrix.length; ++i)
                System.arraycopy(matrix[i], 0, resized[i], 0, matrix.length);
            matrix = resized;
        }
        matrix[a][b] = task;
        matrix[b][a] = task;
    }

    /** Returns the task for the type pair (in either order) or null if the pair can't be swept. */
    public SweepTask getTask(int typeA, int typeB) {
        if (typeA >= matrix.length || typeB >= matrix.length)
            return null;
        return matrix[typeA][typeB];
    }

    /** Port of {@code DefaultTypes.CreateDefaultSweepTaskRegistry}. Mesh-mesh pairs have no sweep, as in bepu. */
    public static SweepTaskRegistry createDefault() {
        SweepTaskRegistry r = new SweepTaskRegistry();
        int sphere = Sphere.ID, capsule = Capsule.ID, box = Box.ID, triangle = Triangle.ID, cylinder = Cylinder.ID, hull = ConvexHull.ID;
        r.register(new ConvexPairSweepTask(sphere, sphere, new SpherePairDistanceTester()));
        r.register(new ConvexPairSweepTask(sphere, capsule, new SphereCapsuleDistanceTester()));
        r.register(new ConvexPairSweepTask(sphere, cylinder, new SphereCylinderDistanceTester()));
        r.register(new ConvexPairSweepTask(sphere, box, new SphereBoxDistanceTester()));
        r.register(new ConvexPairSweepTask(sphere, triangle, new SphereTriangleDistanceTester()));
        r.register(new ConvexPairSweepTask(sphere, hull, new GJKDistanceTester<>(SupportFinder.SPHERE, SupportFinder.CONVEX_HULL)));
        registerCompounds(r, sphere);

        r.register(new ConvexPairSweepTask(capsule, capsule, new CapsulePairDistanceTester()));
        r.register(new ConvexPairSweepTask(capsule, cylinder, new GJKDistanceTester<>(SupportFinder.CAPSULE, SupportFinder.CYLINDER)));
        r.register(new ConvexPairSweepTask(capsule, box, new CapsuleBoxDistanceTester()));
        r.register(new ConvexPairSweepTask(capsule, triangle, new GJKDistanceTester<>(SupportFinder.CAPSULE, SupportFinder.TRIANGLE)));
        r.register(new ConvexPairSweepTask(capsule, hull, new GJKDistanceTester<>(SupportFinder.CAPSULE, SupportFinder.CONVEX_HULL)));
        registerCompounds(r, capsule);

        r.register(new ConvexPairSweepTask(cylinder, cylinder, new GJKDistanceTester<>(SupportFinder.CYLINDER, SupportFinder.CYLINDER)));
        r.register(new ConvexPairSweepTask(cylinder, box, new GJKDistanceTester<>(SupportFinder.CYLINDER, SupportFinder.BOX)));
        r.register(new ConvexPairSweepTask(cylinder, triangle, new GJKDistanceTester<>(SupportFinder.CYLINDER, SupportFinder.TRIANGLE)));
        r.register(new ConvexPairSweepTask(cylinder, hull, new GJKDistanceTester<>(SupportFinder.CYLINDER, SupportFinder.CONVEX_HULL)));
        registerCompounds(r, cylinder);

        r.register(new ConvexPairSweepTask(box, box, new GJKDistanceTester<>(SupportFinder.BOX, SupportFinder.BOX)));
        r.register(new ConvexPairSweepTask(box, triangle, new GJKDistanceTester<>(SupportFinder.BOX, SupportFinder.TRIANGLE)));
        r.register(new ConvexPairSweepTask(box, hull, new GJKDistanceTester<>(SupportFinder.BOX, SupportFinder.CONVEX_HULL)));
        registerCompounds(r, box);

        r.register(new ConvexPairSweepTask(triangle, triangle, new GJKDistanceTester<>(SupportFinder.TRIANGLE, SupportFinder.TRIANGLE)));
        r.register(new ConvexPairSweepTask(triangle, hull, new GJKDistanceTester<>(SupportFinder.TRIANGLE, SupportFinder.CONVEX_HULL)));
        registerCompounds(r, triangle);

        r.register(new ConvexPairSweepTask(hull, hull, new GJKDistanceTester<>(SupportFinder.CONVEX_HULL, SupportFinder.CONVEX_HULL)));
        registerCompounds(r, hull);

        r.register(new CompoundPairSweepTask(com.codewalker.bepu.physics.collidables.Compound.ID, com.codewalker.bepu.physics.collidables.Compound.ID));
        r.register(new CompoundPairSweepTask(com.codewalker.bepu.physics.collidables.Compound.ID, com.codewalker.bepu.physics.collidables.BigCompound.ID));
        r.register(new CompoundHomogeneousCompoundSweepTask(com.codewalker.bepu.physics.collidables.Compound.ID));
        r.register(new CompoundPairSweepTask(com.codewalker.bepu.physics.collidables.BigCompound.ID, com.codewalker.bepu.physics.collidables.BigCompound.ID));
        r.register(new CompoundHomogeneousCompoundSweepTask(com.codewalker.bepu.physics.collidables.BigCompound.ID));
        return r;
    }

    private static void registerCompounds(SweepTaskRegistry r, int convexType) {
        r.register(new ConvexCompoundSweepTask(convexType, com.codewalker.bepu.physics.collidables.Compound.ID));
        r.register(new ConvexCompoundSweepTask(convexType, com.codewalker.bepu.physics.collidables.BigCompound.ID));
        r.register(new ConvexHomogeneousCompoundSweepTask(convexType));
    }
}
