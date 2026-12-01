package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

/**
 * A shape made of convex children that can be queried by local bounds: compounds and meshes. Combines bepu's
 * IBoundsQueryableCompound with the bounds and ray test members of ICompoundShape/IHomogeneousCompoundShape.
 */
public interface IBoundsQueryableCompound extends IShape {
    int childCount();

    /**
     * Appends the indices of the children whose local bounds overlap the given box (in the shape's local space, i.e.
     * relative to its center and unrotated).
     */
    void findLocalOverlaps(Vector3 min, Vector3 max, Shapes shapes, IntList overlaps);

    /**
     * Appends the indices of the children whose local bounds are touched by the box [min, max] swept along
     * {@code sweep} for t in [0, maximumT] (all in the shape's local space). Port of bepu's sweep variant of
     * {@code FindLocalOverlaps}, used by sweep tests.
     */
    void findLocalOverlaps(Vector3 min, Vector3 max, Vector3 sweep, float maximumT, Shapes shapes, IntList overlaps);

    /** Computes the bounds of the shape (relative to its center) under the given orientation. */
    void computeBounds(Quaternion orientation, Shapes shapes, Vector3 min, Vector3 max);

    /**
     * Tests a ray against every child. {@code maximumT} may be lowered by the handler; children are only reported for hits
     * at or below the current maximum. Normals are in world space.
     */
    void rayTest(RigidPose pose, Vector3 origin, Vector3 direction, FloatRef maximumT, Shapes shapes, ChildRayHitHandler handler);

    /** Receives ray hits on the children of a compound or mesh. */
    interface ChildRayHitHandler {
        default boolean allowTest(int childIndex) {
            return true;
        }

        void onRayHit(int childIndex, float t, Vector3 normal, FloatRef maximumT);
    }
}
