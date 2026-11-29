package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.utilities.Vector3;

/** Convex hulls for simulation tests. */
final class ConvexHullTestShapes {
    private ConvexHullTestShapes() {
    }

    /** The hull of a box's eight corners. */
    static ConvexHull box(float hx, float hy, float hz) {
        Vector3[] points = new Vector3[8];
        for (int i = 0; i < 8; ++i)
            points[i] = new Vector3((i & 1) == 0 ? -hx : hx, (i & 2) == 0 ? -hy : hy, (i & 4) == 0 ? -hz : hz);
        return new ConvexHull(points);
    }
}
