package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of bepu's {@code SphereCapsuleDistanceTester}: closest point of the sphere center to the capsule's segment. */
public final class SphereCapsuleDistanceTester extends PairDistanceTester.PerLane {
    @Override
    public PairDistanceTester createWorkerCopy() {
        return new SphereCapsuleDistanceTester();
    }

    private final Vector3 y = new Vector3();

    @Override
    protected void testLane(IConvexShape shapeA, IConvexShape shapeB, DistanceLanes lanes, int i) {
        Sphere a = (Sphere) shapeA;
        Capsule b = (Capsule) shapeB;
        Vector3 offsetB = lanes.offsetB[i];
        Quaternion.transformUnitY(lanes.orientationB[i], y);
        float t = y.x * offsetB.x + y.y * offsetB.y + y.z * offsetB.z;
        t = Math.min(b.halfLength, Math.max(-b.halfLength, -t));
        float sx = offsetB.x + y.x * t, sy = offsetB.y + y.y * t, sz = offsetB.z + y.z * t;
        float internalDistance = (float) Math.sqrt(sx * sx + sy * sy + sz * sz);
        // The normal points from B (the capsule) to A (the sphere).
        float inverseDistance = -1f / internalDistance;
        Vector3 normal = lanes.normal[i].set(sx * inverseDistance, sy * inverseDistance, sz * inverseDistance);
        float surfaceOffset = -a.radius;
        lanes.closestA[i].set(normal.x * surfaceOffset, normal.y * surfaceOffset, normal.z * surfaceOffset);
        float distance = internalDistance - a.radius - b.radius;
        lanes.distance[i] = distance;
        lanes.intersected[i] = distance <= 0;
    }
}
