package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.BoxConvexHullTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.BoxCylinderTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.CapsuleConvexHullTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.ConvexHullPairTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.CylinderConvexHullTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.SphereConvexHullTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.BoxPairTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.BoxTriangleTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.CapsuleCylinderTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.CapsuleTriangleTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.CylinderPairTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.SphereCylinderTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.CapsuleBoxTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.CapsulePairTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.SphereBoxTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.SphereCapsuleTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.SpherePairTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.SphereTriangleTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.TriangleConvexHullTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.TriangleCylinderTester;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.TrianglePairTester;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Maps shape type pairs to pair testers. Port of the convex part of CollisionTaskRegistry / DefaultTypes.
 * Testers are registered for typeA &lt;= typeB; {@link #test} flips the pair and the resulting manifold when needed.
 */
public final class CollisionTaskRegistry {
    private ConvexPairTester[][] testers = new ConvexPairTester[0][0];
    private final Vector3 negatedOffsetB = new Vector3();

    private int version;

    /** Incremented by every registration, so per worker copies know when to refresh. */
    public int version() {
        return version;
    }

    public void register(int typeA, int typeB, ConvexPairTester tester) {
        ++version;
        if (typeA > typeB)
            throw new IllegalArgumentException("Register testers with typeA <= typeB.");
        int needed = typeB + 1;
        if (needed > testers.length) {
            ConvexPairTester[][] grown = new ConvexPairTester[needed][needed];
            for (int i = 0; i < testers.length; ++i)
                System.arraycopy(testers[i], 0, grown[i], 0, testers[i].length);
            testers = grown;
        }
        testers[typeA][typeB] = tester;
    }

    public ConvexPairTester getTester(int typeA, int typeB) {
        int lo = Math.min(typeA, typeB), hi = Math.max(typeA, typeB);
        if (hi >= testers.length)
            return null;
        return testers[lo][hi];
    }

    /**
     * Creates a registry with the same testers for another narrow phase worker: each tester is copied with
     * {@link ConvexPairTester#createWorkerCopy()}, since testers keep scratch in fields.
     */
    public CollisionTaskRegistry createWorkerCopy() {
        CollisionTaskRegistry copy = new CollisionTaskRegistry();
        java.util.IdentityHashMap<ConvexPairTester, ConvexPairTester> copies = new java.util.IdentityHashMap<>();
        for (int a = 0; a < testers.length; ++a)
            for (int b = a; b < testers.length; ++b)
                if (testers[a][b] != null)
                    copy.register(a, b, copies.computeIfAbsent(testers[a][b], ConvexPairTester::createWorkerCopy));
        return copy;
    }

    /** Creates a registry with all convex testers ported so far. */
    public static CollisionTaskRegistry createDefault() {
        CollisionTaskRegistry registry = new CollisionTaskRegistry();
        registry.register(Sphere.ID, Sphere.ID, new SpherePairTester());
        registry.register(Sphere.ID, Capsule.ID, new SphereCapsuleTester());
        registry.register(Sphere.ID, Box.ID, new SphereBoxTester());
        registry.register(Capsule.ID, Capsule.ID, new CapsulePairTester());
        registry.register(Capsule.ID, Box.ID, new CapsuleBoxTester());
        registry.register(Box.ID, Box.ID, new BoxPairTester());
        registry.register(Sphere.ID, Cylinder.ID, new SphereCylinderTester());
        registry.register(Capsule.ID, Cylinder.ID, new CapsuleCylinderTester());
        registry.register(Box.ID, Cylinder.ID, new BoxCylinderTester());
        registry.register(Cylinder.ID, Cylinder.ID, new CylinderPairTester());
        registry.register(Sphere.ID, ConvexHull.ID, new SphereConvexHullTester());
        registry.register(Capsule.ID, ConvexHull.ID, new CapsuleConvexHullTester());
        registry.register(Box.ID, ConvexHull.ID, new BoxConvexHullTester());
        registry.register(Cylinder.ID, ConvexHull.ID, new CylinderConvexHullTester());
        registry.register(ConvexHull.ID, ConvexHull.ID, new ConvexHullPairTester());
        registry.register(Sphere.ID, Triangle.ID, new SphereTriangleTester());
        registry.register(Capsule.ID, Triangle.ID, new CapsuleTriangleTester());
        registry.register(Box.ID, Triangle.ID, new BoxTriangleTester());
        registry.register(Triangle.ID, Triangle.ID, new TrianglePairTester());
        registry.register(Triangle.ID, Cylinder.ID, new TriangleCylinderTester());
        registry.register(Triangle.ID, ConvexHull.ID, new TriangleConvexHullTester());
        return registry;
    }

    /**
     * Computes the manifold for a pair of convex shapes in the given (A, B) order. Returns false if no tester exists.
     * {@code manifold.offsetB} is set to offsetB.
     */
    public boolean test(IConvexShape a, IConvexShape b, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        int typeA = a.typeId(), typeB = b.typeId();
        ConvexPairTester tester = getTester(typeA, typeB);
        if (tester == null) {
            manifold.count = 0;
            return false;
        }
        if (typeA > typeB) {
            negatedOffsetB.set(offsetB).negate();
            tester.test(b, a, speculativeMargin, negatedOffsetB, orientationB, orientationA, manifold);
            manifold.offsetB.set(negatedOffsetB);
            manifold.flip();
        } else {
            tester.test(a, b, speculativeMargin, offsetB, orientationA, orientationB, manifold);
            manifold.offsetB.set(offsetB);
        }
        return true;
    }
}
