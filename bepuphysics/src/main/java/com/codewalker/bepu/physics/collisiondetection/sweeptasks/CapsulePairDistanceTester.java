package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of bepu's {@code CapsulePairDistanceTester}: closest points between the two segments. */
public final class CapsulePairDistanceTester extends PairDistanceTester.PerLane {
    @Override
    public PairDistanceTester createWorkerCopy() {
        return new CapsulePairDistanceTester();
    }

    private final Vector3 da = new Vector3(), db = new Vector3();

    @Override
    protected void testLane(IConvexShape shapeA, IConvexShape shapeB, DistanceLanes lanes, int i) {
        Capsule a = (Capsule) shapeA, b = (Capsule) shapeB;
        Vector3 offsetB = lanes.offsetB[i];
        Quaternion.transformUnitY(lanes.orientationA[i], da);
        Quaternion.transformUnitY(lanes.orientationB[i], db);
        float daOffsetB = da.x * offsetB.x + da.y * offsetB.y + da.z * offsetB.z;
        float dbOffsetB = db.x * offsetB.x + db.y * offsetB.y + db.z * offsetB.z;
        float dadb = da.x * db.x + da.y * db.y + da.z * db.z;
        // Parallel axes divide by (almost) zero; the clamp below keeps the result reasonable.
        float ta = (daOffsetB - dbOffsetB * dadb) / Math.max(1e-15f, 1f - dadb * dadb);
        float tb = ta * dadb - dbOffsetB;
        // Clamp each parameter to the other segment's projection onto its segment.
        float absdadb = Math.abs(dadb);
        float bOntoAOffset = b.halfLength * absdadb;
        float aOntoBOffset = a.halfLength * absdadb;
        float aMin = Math.max(-a.halfLength, Math.min(a.halfLength, daOffsetB - bOntoAOffset));
        float aMax = Math.min(a.halfLength, Math.max(-a.halfLength, daOffsetB + bOntoAOffset));
        float bMin = Math.max(-b.halfLength, Math.min(b.halfLength, -aOntoBOffset - dbOffsetB));
        float bMax = Math.min(b.halfLength, Math.max(-b.halfLength, aOntoBOffset - dbOffsetB));
        ta = Math.min(Math.max(ta, aMin), aMax);
        tb = Math.min(Math.max(tb, bMin), bMax);
        float cax = da.x * ta, cay = da.y * ta, caz = da.z * ta;
        float cbx = db.x * tb + offsetB.x, cby = db.y * tb + offsetB.y, cbz = db.z * tb + offsetB.z;
        float nx = cax - cbx, ny = cay - cby, nz = caz - cbz;
        float distance = (float) Math.sqrt(nx * nx + ny * ny + nz * nz);
        float inverseDistance = 1f / distance;
        Vector3 normal = lanes.normal[i].set(nx * inverseDistance, ny * inverseDistance, nz * inverseDistance);
        lanes.closestA[i].set(cax - normal.x * a.radius, cay - normal.y * a.radius, caz - normal.z * a.radius);
        distance = distance - a.radius - b.radius;
        lanes.distance[i] = distance;
        lanes.intersected[i] = distance <= 0;
    }
}
