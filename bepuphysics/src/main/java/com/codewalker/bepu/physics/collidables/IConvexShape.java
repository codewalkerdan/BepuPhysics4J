package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of BepuPhysics.Collidables.IConvexShape. */
public interface IConvexShape extends IShape {
    /** Computes the local space bounds of the shape (relative to its center) under the given orientation. */
    void computeBounds(Quaternion orientation, Vector3 min, Vector3 max);

    /** Distance from the shape's center to its farthest point. */
    float maximumRadius();

    /** Maximum amount the bounding box can expand along any axis due to rotation: maximumRadius - minimumRadius (or a conservative estimate). */
    float maximumAngularExpansion();

    /**
     * The angular expansion reported by bepu's {@code IConvexShape.ComputeAngularExpansionData}, used by sweeps and sweep
     * bounds. Equal to {@link #maximumAngularExpansion()} except for hulls, whose bounding box path (ConvexHullWide)
     * reports the maximum radius while this reports maximum minus minimum vertex radius.
     */
    default float computeAngularExpansion() {
        return maximumAngularExpansion();
    }

    BodyInertia computeInertia(float mass);

    /** Tests a ray against the shape. On a hit, fills hit.t (in units of direction length) and hit.normal (world space). */
    boolean rayTest(RigidPose pose, Vector3 origin, Vector3 direction, RayHit hit);

    @Override
    IConvexShape copy();
}
