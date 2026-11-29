package com.codewalker.bepu.demos;

import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.IShape;

/** Visitor used by viewers to draw every collidable in the simulation. */
@FunctionalInterface
public interface ShapeView {
    /**
     * @param key      stable identifier of the collidable (packed collidable reference), usable as a cache key
     * @param shape    shape of the collidable ({@code Sphere}, {@code Capsule}, {@code Box}, {@code Cylinder} or {@code ConvexHull} for now)
     * @param pose     current pose; only valid during the call
     * @param kind     whether the collidable is a dynamic body, kinematic body or static
     * @param colorRgb packed 0xRRGGBB color chosen by the harness
     */
    void visit(int key, IShape shape, RigidPose pose, Kind kind, int colorRgb);

    enum Kind {DYNAMIC, KINEMATIC, STATIC}
}
