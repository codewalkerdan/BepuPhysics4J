package com.codewalker.bepu.demos;

import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.IShape;

/** Visitor used by viewers to draw every collidable in the simulation. */
@FunctionalInterface
public interface ShapeView {
    /**
     * Called once per drawable shape: once per convex collidable or mesh, and once per child of a compound (with the
     * child's world pose).
     *
     * @param key      stable identifier of the drawn shape, usable as a cache key: the packed collidable reference in
     *                 the high 32 bits, the compound child index + 1 (0 when not a compound child) in the low 32 bits
     * @param shape    a convex shape ({@code Sphere}, {@code Capsule}, {@code Box}, {@code Cylinder}, {@code ConvexHull},
     *                 {@code Triangle}) or a {@code Mesh}; {@link FlatMesh} triangulates hulls, triangles and meshes
     * @param pose     current pose; only valid during the call
     * @param kind     whether the collidable is a dynamic body, kinematic body or static
     * @param colorRgb packed 0xRRGGBB color chosen by the harness
     */
    void visit(long key, IShape shape, RigidPose pose, Kind kind, int colorRgb);

    enum Kind {DYNAMIC, KINEMATIC, STATIC}
}
