package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of bepu's {@code SphereTriangleDistanceTester}: closest point on the triangle to the sphere center, by edge plane
 * tests (vertex cases fall out of clamped edge tests). Sweeps ignore triangle one sidedness.
 */
public final class SphereTriangleDistanceTester extends PairDistanceTester.PerLane {
    @Override
    public PairDistanceTester createWorkerCopy() {
        return new SphereTriangleDistanceTester();
    }

    private final Matrix3x3 rB = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3(), localNormal = new Vector3();

    @Override
    protected void testLane(IConvexShape shapeA, IConvexShape shapeB, DistanceLanes lanes, int i) {
        Sphere a = (Sphere) shapeA;
        Triangle b = (Triangle) shapeB;
        Matrix3x3.createFromQuaternion(lanes.orientationB[i], rB);
        Matrix3x3.transformTranspose(lanes.offsetB[i], rB, localOffsetB);
        float ox = localOffsetB.x, oy = localOffsetB.y, oz = localOffsetB.z;
        float abx = b.b.x - b.a.x, aby = b.b.y - b.a.y, abz = b.b.z - b.a.z;
        float acx = b.c.x - b.a.x, acy = b.c.y - b.a.y, acz = b.c.z - b.a.z;
        // localOffsetA = -localOffsetB, so pa = triangle.A + localOffsetB.
        float pax = b.a.x + ox, pay = b.a.y + oy, paz = b.a.z + oz;
        float nx = aby * acz - abz * acy, ny = abz * acx - abx * acz, nz = abx * acy - aby * acx;
        float paN = nx * pax + ny * pay + nz * paz;
        // Edge plane tests (scaled barycentric coordinates).
        float paxabX = pay * abz - paz * aby, paxabY = paz * abx - pax * abz, paxabZ = pax * aby - pay * abx;
        float acxpaX = acy * paz - acz * pay, acxpaY = acz * pax - acx * paz, acxpaZ = acx * pay - acy * pax;
        float edgePlaneTestAB = paxabX * nx + paxabY * ny + paxabZ * nz;
        float edgePlaneTestAC = acxpaX * nx + acxpaY * ny + acxpaZ * nz;
        float triangleNormalLengthSquared = nx * nx + ny * ny + nz * nz;
        float edgePlaneTestBC = triangleNormalLengthSquared - edgePlaneTestAB - edgePlaneTestAC;
        boolean outsideAB = edgePlaneTestAB < 0;
        boolean outsideAC = edgePlaneTestAC < 0;
        boolean outsideBC = edgePlaneTestBC < 0;
        float cx, cy, cz;
        if (outsideAB || outsideAC || outsideBC) {
            // Outside an edge plane: the closest point is on that edge (or one of its vertices).
            float ex = outsideAC ? acx : abx, ey = outsideAC ? acy : aby, ez = outsideAC ? acz : abz;
            if (outsideBC) {
                ex = b.c.x - b.b.x;
                ey = b.c.y - b.b.y;
                ez = b.c.z - b.b.z;
            }
            Vector3 edgeStart = outsideBC ? b.b : b.a;
            float sx = ox + edgeStart.x, sy = oy + edgeStart.y, sz = oz + edgeStart.z;
            float negativeOffsetDotEdge = sx * ex + sy * ey + sz * ez;
            float edgeDotEdge = ex * ex + ey * ey + ez * ez;
            float edgeScale = Math.max(0, Math.min(1, -negativeOffsetDotEdge / edgeDotEdge));
            cx = edgeStart.x + ex * edgeScale;
            cy = edgeStart.y + ey * edgeScale;
            cz = edgeStart.z + ez * edgeScale;
        } else {
            float nScale = paN / triangleNormalLengthSquared;
            cx = nx * nScale - ox;
            cy = ny * nScale - oy;
            cz = nz * nScale - oz;
        }
        // normal = (localOffsetB + localClosestOnTriangle) / -||localOffsetB + localClosestOnTriangle||
        localNormal.set(ox + cx, oy + cy, oz + cz);
        float localNormalLength = (float) Math.sqrt(localNormal.x * localNormal.x + localNormal.y * localNormal.y + localNormal.z * localNormal.z);
        float scale = -1f / localNormalLength;
        localNormal.set(localNormal.x * scale, localNormal.y * scale, localNormal.z * scale);
        Vector3 normal = Matrix3x3.transform(localNormal, rB, lanes.normal[i]);
        float negativeRadius = -a.radius;
        lanes.closestA[i].set(normal.x * negativeRadius, normal.y * negativeRadius, normal.z * negativeRadius);
        float distance = localNormalLength - a.radius;
        lanes.distance[i] = distance;
        lanes.intersected[i] = distance <= 0;
    }
}
