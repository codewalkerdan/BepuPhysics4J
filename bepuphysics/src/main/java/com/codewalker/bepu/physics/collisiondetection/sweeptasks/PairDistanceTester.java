package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.collidables.IConvexShape;

/** Computes distances between two convex shapes at every lane of a sample batch. Port of bepu's {@code IPairDistanceTester}. */
public interface PairDistanceTester {
    /**
     * Creates an independent tester for another worker (testers keep scratch in fields). Constructed explicitly, without
     * reflection, so the library also works in GraalVM native images.
     */
    PairDistanceTester createWorkerCopy();

    void test(IConvexShape a, IConvexShape b, DistanceLanes lanes);

    /** A tester whose lanes are independent; bepu's SIMD code computes the same thing per lane. */
    abstract class PerLane implements PairDistanceTester {
        @Override
        public final void test(IConvexShape a, IConvexShape b, DistanceLanes lanes) {
            for (int i = 0; i < DistanceLanes.COUNT; ++i)
                testLane(a, b, lanes, i);
        }

        protected abstract void testLane(IConvexShape a, IConvexShape b, DistanceLanes lanes, int i);
    }
}
