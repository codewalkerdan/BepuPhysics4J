package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Vector3;

/** Port of bepu's {@code SpherePairDistanceTester}. */
public final class SpherePairDistanceTester extends PairDistanceTester.PerLane {
    @Override
    public PairDistanceTester createWorkerCopy() {
        return new SpherePairDistanceTester();
    }

    @Override
    protected void testLane(IConvexShape shapeA, IConvexShape shapeB, DistanceLanes lanes, int i) {
        Sphere a = (Sphere) shapeA, b = (Sphere) shapeB;
        Vector3 offsetB = lanes.offsetB[i];
        float centerDistance = (float) Math.sqrt(offsetB.x * offsetB.x + offsetB.y * offsetB.y + offsetB.z * offsetB.z);
        // The normal points from B to A by convention.
        float inverseDistance = -1f / centerDistance;
        Vector3 normal = lanes.normal[i].set(offsetB.x * inverseDistance, offsetB.y * inverseDistance, offsetB.z * inverseDistance);
        float distance = centerDistance - a.radius - b.radius;
        float negativeRadiusA = -a.radius;
        lanes.closestA[i].set(normal.x * negativeRadiusA, normal.y * negativeRadiusA, normal.z * negativeRadiusA);
        lanes.distance[i] = distance;
        lanes.intersected[i] = distance <= 0;
    }
}
