package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collisiondetection.SupportFinder;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * GJK distance between two convex shapes. Port of bepu's {@code GJKDistanceTester}.
 * <p>
 * Bepu runs GJK in an SPMD fashion over all {@link DistanceLanes#COUNT} lanes: every lane iterates until all lanes
 * terminate, simplex reduction steps are skipped once no lane needs them, and terminated lanes keep updating their
 * distance. Those details make lane results depend on the other lanes, so this port keeps the wide structure
 * (one array element per lane) instead of running a scalar GJK per lane.
 */
@SuppressWarnings({"rawtypes", "unchecked"})
public final class GJKDistanceTester<A extends IConvexShape, B extends IConvexShape> implements PairDistanceTester {
    private static final int N = DistanceLanes.COUNT;
    public static final float TERMINATION_EPSILON_DEFAULT = 1e-7f;
    public static final float CONTAINMENT_EPSILON_DEFAULT = 0.000316227766f;

    private final SupportFinder supportFinderA, supportFinderB;
    public float terminationEpsilon, containmentEpsilon;

    // Simplex: vertices A..D of the Minkowski difference and their contributing points on shape A; per lane.
    private final float[][] vx = new float[4][N], vy = new float[4][N], vz = new float[4][N];
    private final float[][] ax = new float[4][N], ay = new float[4][N], az = new float[4][N];
    private final int[] count = new int[N];

    private final Matrix3x3[] rA = matrices(), rB = matrices();
    private final Vector3 direction = new Vector3(), supportA = new Vector3(), supportB = new Vector3(), scratch = new Vector3();

    // FindClosestPoint outputs and state.
    private final float[] distanceSquared = new float[N], closestX = new float[N], closestY = new float[N], closestZ = new float[N];
    private final float[] closestAX = new float[N], closestAY = new float[N], closestAZ = new float[N];
    private final int[] featureId = new int[N];
    private final boolean[] activeMask = new boolean[N], nextActiveMask = new boolean[N], useCandidate = new boolean[N];
    // Edge outputs, by edge: AB, AC, BC, AD, BD, CD.
    private final float[][] edgeX = new float[6][N], edgeY = new float[6][N], edgeZ = new float[6][N], edgeLengthSquared = new float[6][N], edgeDotStart = new float[6][N];
    private static final int AB = 0, AC = 1, BC = 2, AD = 3, BD = 4, CD = 5;

    // Test state.
    private final boolean[] terminated = new boolean[N];
    private final float[] newDistanceSquared = new float[N], sampleX = new float[N], sampleY = new float[N], sampleZ = new float[N];
    private final float[] sampleAX = new float[N], sampleAY = new float[N], sampleAZ = new float[N];

    public GJKDistanceTester(SupportFinder<A> supportFinderA, SupportFinder<B> supportFinderB) {
        this.supportFinderA = supportFinderA;
        this.supportFinderB = supportFinderB;
    }

    @Override
    public PairDistanceTester createWorkerCopy() {
        return new GJKDistanceTester<>(supportFinderA, supportFinderB);
    }

    private static Matrix3x3[] matrices() {
        Matrix3x3[] m = new Matrix3x3[N];
        for (int i = 0; i < N; ++i)
            m[i] = new Matrix3x3();
        return m;
    }

    /** Samples the Minkowski difference A - B along the direction for one lane into supportA (point on A) and the returned difference. */
    private void sampleMinkowskiDifference(IConvexShape a, IConvexShape b, int i, Vector3 offsetB, float dx, float dy, float dz) {
        direction.set(dx, dy, dz);
        supportFinderA.computeSupport(a, rA[i], direction, supportA, scratch);
        direction.set(-dx, -dy, -dz);
        supportFinderB.computeSupport(b, rB[i], direction, supportB, scratch);
        supportB.add(offsetB);
        sampleAX[i] = supportA.x;
        sampleAY[i] = supportA.y;
        sampleAZ[i] = supportA.z;
        sampleX[i] = supportA.x - supportB.x;
        sampleY[i] = supportA.y - supportB.y;
        sampleZ[i] = supportA.z - supportB.z;
    }

    private void select(boolean[] mask, int i, float distanceSquaredCandidate, float cx, float cy, float cz, float cax, float cay, float caz, int featureIdCandidate) {
        if (mask[i] && distanceSquaredCandidate < distanceSquared[i]) {
            distanceSquared[i] = distanceSquaredCandidate;
            closestX[i] = cx;
            closestY[i] = cy;
            closestZ[i] = cz;
            closestAX[i] = cax;
            closestAY[i] = cay;
            closestAZ[i] = caz;
            featureId[i] = featureIdCandidate;
        }
    }

    /** Closest point on the edge from vertex a to vertex b (simplex slots); also stores the edge's terms for the triangle tests. */
    private void edge(int edge, int a, int b, int aFeatureId, int bFeatureId, boolean[] mask) {
        float[] ex = edgeX[edge], ey = edgeY[edge], ez = edgeZ[edge], ell = edgeLengthSquared[edge], eds = edgeDotStart[edge];
        for (int i = 0; i < N; ++i) {
            float abx = vx[b][i] - vx[a][i], aby = vy[b][i] - vy[a][i], abz = vz[b][i] - vz[a][i];
            ex[i] = abx;
            ey[i] = aby;
            ez[i] = abz;
            float abab = abx * abx + aby * aby + abz * abz;
            float abA = abx * vx[a][i] + aby * vy[a][i] + abz * vz[a][i];
            ell[i] = abab;
            eds[i] = abA;
            // Vertex B (and A) are covered by clamping the edge.
            float abT = -abA / abab;
            // Degenerate edge: use vertex a.
            abT = Math.abs(abab) > 1e-15f ? abT : 0;
            int featureIdCandidate = (abT < 1 ? aFeatureId : 0) | (abT > 0 ? bFeatureId : 0);
            abT = Math.max(0, Math.min(1, abT));
            float cx = abx * abT + vx[a][i], cy = aby * abT + vy[a][i], cz = abz * abT + vz[a][i];
            float cax = (ax[b][i] - ax[a][i]) * abT + ax[a][i], cay = (ay[b][i] - ay[a][i]) * abT + ay[a][i], caz = (az[b][i] - az[a][i]) * abT + az[a][i];
            select(mask, i, cx * cx + cy * cy + cz * cz, cx, cy, cz, cax, cay, caz, featureIdCandidate);
        }
    }

    /**
     * Closest point on triangle (a, b, c) when the origin's projection lies inside it; edges ab and ac are given by
     * index (their vector, squared length and dot with vertex a).
     */
    private void triangle(int a, int b, int c, int abEdge, int acEdge, int featureIdCandidate, boolean[] mask) {
        for (int i = 0; i < N; ++i) {
            float abx = edgeX[abEdge][i], aby = edgeY[abEdge][i], abz = edgeZ[abEdge][i];
            float acx = edgeX[acEdge][i], acy = edgeY[acEdge][i], acz = edgeZ[acEdge][i];
            float abab = edgeLengthSquared[abEdge][i], acac = edgeLengthSquared[acEdge][i];
            float abA = edgeDotStart[abEdge][i], acA = edgeDotStart[acEdge][i];
            // Casting along the triangle normal is numerically better than using the barycentric weights directly.
            float nx = aby * acz - abz * acy, ny = abz * acx - abx * acz, nz = abx * acy - aby * acx;
            float abxacLengthSquared = nx * nx + ny * ny + nz * nz;
            float aN = vx[a][i] * nx + vy[a][i] * ny + vz[a][i] * nz;
            float inverseNLengthSquared = 1f / abxacLengthSquared;
            float t = aN * inverseNLengthSquared;
            float cx = nx * t, cy = ny * t, cz = nz * t;
            float abac = abx * acx + aby * acy + abz * acz;
            float cWeight = (abA * abac - acA * abab) * inverseNLengthSquared;
            float bWeight = (abac * acA - acac * abA) * inverseNLengthSquared;
            float aWeight = 1f - bWeight - cWeight;
            boolean projectionInTriangle = aWeight >= 0 && bWeight >= 0 && cWeight >= 0;
            float cax = ax[a][i] * aWeight + ax[b][i] * bWeight + ax[c][i] * cWeight;
            float cay = ay[a][i] * aWeight + ay[b][i] * bWeight + ay[c][i] * cWeight;
            float caz = az[a][i] * aWeight + az[b][i] * bWeight + az[c][i] * cWeight;
            useCandidate[i] = mask[i] && projectionInTriangle;
            select(useCandidate, i, cx * cx + cy * cy + cz * cz, cx, cy, cz, cax, cay, caz, featureIdCandidate);
        }
    }

    /** Removes simplex vertex {@code index} in active lanes whose closest feature doesn't use it, filling the hole with the last vertex. */
    private void tryRemove(int index, boolean[] mask) {
        for (int i = 0; i < N; ++i) {
            boolean shouldRemove = mask[i] && (featureId[i] & (1 << index)) == 0;
            int lastSlot = count[i] - 1;
            if (shouldRemove) {
                count[i] = lastSlot;
                if (index < lastSlot) {
                    vx[index][i] = vx[lastSlot][i];
                    vy[index][i] = vy[lastSlot][i];
                    vz[index][i] = vz[lastSlot][i];
                    ax[index][i] = ax[lastSlot][i];
                    ay[index][i] = ay[lastSlot][i];
                    az[index][i] = az[lastSlot][i];
                }
            }
        }
    }

    private static boolean none(boolean[] mask) {
        for (boolean b : mask)
            if (b)
                return false;
        return true;
    }

    /**
     * Port of {@code FindClosestPoint}: walks the simplex features from vertex to tetrahedron (stopping once no lane has
     * that many vertices), tracking the closest point and its contributing vertices, then drops unused vertices.
     */
    private void findClosestPoint() {
        for (int i = 0; i < N; ++i) {
            distanceSquared[i] = vx[0][i] * vx[0][i] + vy[0][i] * vy[0][i] + vz[0][i] * vz[0][i];
            featureId[i] = 1;
            closestX[i] = vx[0][i];
            closestY[i] = vy[0][i];
            closestZ[i] = vz[0][i];
            closestAX[i] = ax[0][i];
            closestAY[i] = ay[0][i];
            closestAZ[i] = az[0][i];
            activeMask[i] = !terminated[i] && count[i] >= 2;
        }
        if (none(activeMask))
            return;
        edge(AB, 0, 1, 1, 2, activeMask);
        for (int i = 0; i < N; ++i)
            nextActiveMask[i] = activeMask[i] && count[i] >= 3;
        if (none(nextActiveMask)) {
            tryRemove(1, activeMask);
            tryRemove(0, activeMask);
            return;
        }
        System.arraycopy(nextActiveMask, 0, activeMask, 0, N);
        edge(AC, 0, 2, 1, 4, activeMask);
        edge(BC, 1, 2, 2, 4, activeMask);
        triangle(0, 1, 2, AB, AC, 1 | 2 | 4, activeMask);
        for (int i = 0; i < N; ++i)
            nextActiveMask[i] = activeMask[i] && count[i] >= 4;
        if (none(nextActiveMask)) {
            tryRemove(2, activeMask);
            tryRemove(1, activeMask);
            tryRemove(0, activeMask);
            return;
        }
        System.arraycopy(nextActiveMask, 0, activeMask, 0, N);
        edge(AD, 0, 3, 1, 8, activeMask);
        edge(BD, 1, 3, 2, 8, activeMask);
        edge(CD, 2, 3, 4, 8, activeMask);
        triangle(0, 2, 3, AC, AD, 1 | 4 | 8, activeMask);
        triangle(0, 1, 3, AB, AD, 1 | 2 | 8, activeMask);
        triangle(1, 2, 3, BC, BD, 2 | 4 | 8, activeMask);
        // Tetrahedron: the origin is inside if it's on the inner side of all four faces (calibrated by winding).
        for (int i = 0; i < N; ++i) {
            float abx = edgeX[AB][i], aby = edgeY[AB][i], abz = edgeZ[AB][i];
            float acx = edgeX[AC][i], acy = edgeY[AC][i], acz = edgeZ[AC][i];
            float bcx = edgeX[BC][i], bcy = edgeY[BC][i], bcz = edgeZ[BC][i];
            float adx = edgeX[AD][i], ady = edgeY[AD][i], adz = edgeZ[AD][i];
            float bdx = edgeX[BD][i], bdy = edgeY[BD][i], bdz = edgeZ[BD][i];
            float cdx = edgeX[CD][i], cdy = edgeY[CD][i], cdz = edgeZ[CD][i];
            float nabcX = bcy * abz - bcz * aby, nabcY = bcz * abx - bcx * abz, nabcZ = bcx * aby - bcy * abx;
            float nabdX = ady * bdz - adz * bdy, nabdY = adz * bdx - adx * bdz, nabdZ = adx * bdy - ady * bdx;
            float nacdX = cdy * acz - cdz * acy, nacdY = cdz * acx - cdx * acz, nacdZ = cdx * acy - cdy * acx;
            float nbdcX = bdy * cdz - bdz * cdy, nbdcY = bdz * cdx - bdx * cdz, nbdcZ = bdx * cdy - bdy * cdx;
            float calibrationDotABC = adx * nabcX + ady * nabcY + adz * nabcZ;
            boolean flipRequired = calibrationDotABC >= 0;
            float abcDot = nabcX * vx[0][i] + nabcY * vy[0][i] + nabcZ * vz[0][i];
            float abdDot = nabdX * vx[0][i] + nabdY * vy[0][i] + nabdZ * vz[0][i];
            float acdDot = nacdX * vx[0][i] + nacdY * vy[0][i] + nacdZ * vz[0][i];
            float bdcDot = nbdcX * vx[1][i] + nbdcY * vy[1][i] + nbdcZ * vz[1][i];
            boolean contains = ((abcDot >= 0) != flipRequired) && ((abdDot >= 0) != flipRequired) && ((acdDot >= 0) != flipRequired) && ((bdcDot >= 0) != flipRequired);
            useCandidate[i] = contains && activeMask[i];
            // Closest points aren't needed for intersecting cases.
            select(useCandidate, i, 0, 0, 0, 0, 0, 0, 0, 1 | 2 | 4 | 8);
        }
        tryRemove(3, activeMask);
        tryRemove(2, activeMask);
        tryRemove(1, activeMask);
        tryRemove(0, activeMask);
    }

    private boolean allTerminated() {
        for (boolean t : terminated)
            if (!t)
                return false;
        return true;
    }

    @Override
    public void test(IConvexShape a, IConvexShape b, DistanceLanes lanes) {
        for (int i = 0; i < N; ++i) {
            Matrix3x3.createFromQuaternion(lanes.orientationA[i], rA[i]);
            Matrix3x3.createFromQuaternion(lanes.orientationB[i], rB[i]);
            Vector3 offsetB = lanes.offsetB[i];
            sampleMinkowskiDifference(a, b, i, offsetB, offsetB.x, offsetB.y, offsetB.z);
            vx[0][i] = sampleX[i];
            vy[0][i] = sampleY[i];
            vz[0][i] = sampleZ[i];
            ax[0][i] = sampleAX[i];
            ay[0][i] = sampleAY[i];
            az[0][i] = sampleAZ[i];
            count[i] = 1;
            terminated[i] = false;
            lanes.intersected[i] = false;
            lanes.closestA[i].setZero();
            lanes.normal[i].setZero();
        }
        float epsilon = terminationEpsilon > 0 ? terminationEpsilon : TERMINATION_EPSILON_DEFAULT;
        float containment = containmentEpsilon > 0 ? containmentEpsilon : CONTAINMENT_EPSILON_DEFAULT;
        // Shapes with margins (spheres, capsules) need at least their margin as containment epsilon.
        if (supportFinderA.hasMargin() && supportFinderB.hasMargin())
            containment = Math.max(containment, supportFinderA.margin(a) + supportFinderB.margin(b));
        else if (supportFinderA.hasMargin())
            containment = Math.max(containment, supportFinderA.margin(a));
        else if (supportFinderB.hasMargin())
            containment = Math.max(containment, supportFinderB.margin(b));
        float containmentEpsilonSquared = containment * containment;
        float[] distanceSquaredBest = newDistanceSquared;
        for (int i = 0; i < N; ++i)
            distanceSquaredBest[i] = Float.MAX_VALUE;
        while (true) {
            findClosestPoint();
            // Lanes whose simplex contains the origin (within the containment epsilon) terminate as intersecting.
            for (int i = 0; i < N; ++i) {
                boolean simplexContainsOrigin = distanceSquared[i] <= containmentEpsilonSquared;
                if (simplexContainsOrigin && !terminated[i])
                    lanes.intersected[i] = true;
                terminated[i] |= simplexContainsOrigin;
            }
            if (allTerminated())
                break;
            // No progress since the last iteration terminates a lane (immune to cycles).
            for (int i = 0; i < N; ++i) {
                boolean noProgressMade = distanceSquared[i] >= distanceSquaredBest[i];
                distanceSquaredBest[i] = Math.min(distanceSquaredBest[i], distanceSquared[i]);
                if (noProgressMade && !terminated[i]) {
                    lanes.closestA[i].set(closestAX[i], closestAY[i], closestAZ[i]);
                    lanes.normal[i].set(closestX[i], closestY[i], closestZ[i]);
                    terminated[i] = true;
                }
            }
            if (allTerminated())
                break;
            for (int i = 0; i < N; ++i) {
                float dx = -closestX[i], dy = -closestY[i], dz = -closestZ[i];
                sampleMinkowskiDifference(a, b, i, lanes.offsetB[i], dx, dy, dz);
                // A new sample no better than the simplex's closest point verifies separation.
                float progress = (sampleX[i] - closestX[i]) * dx + (sampleY[i] - closestY[i]) * dy + (sampleZ[i] - closestZ[i]) * dz;
                // The epsilon scales with the largest squared simplex vertex distance.
                float aSquared = vx[0][i] * vx[0][i] + vy[0][i] * vy[0][i] + vz[0][i] * vz[0][i];
                float bSquared = vx[1][i] * vx[1][i] + vy[1][i] * vy[1][i] + vz[1][i] * vz[1][i];
                float cSquared = vx[2][i] * vx[2][i] + vy[2][i] * vy[2][i] + vz[2][i] * vz[2][i];
                float dSquared = vx[3][i] * vx[3][i] + vy[3][i] * vy[3][i] + vz[3][i] * vz[3][i];
                float max = count[i] > 1 && bSquared > aSquared ? bSquared : aSquared;
                max = count[i] > 2 && cSquared > max ? cSquared : max;
                max = count[i] > 3 && dSquared > max ? dSquared : max;
                boolean noProgressMade = progress <= max * epsilon;
                if (noProgressMade && !terminated[i]) {
                    lanes.closestA[i].set(closestAX[i], closestAY[i], closestAZ[i]);
                    lanes.normal[i].set(closestX[i], closestY[i], closestZ[i]);
                    terminated[i] = true;
                }
            }
            if (allTerminated())
                break;
            // Append the new sample to the simplex of every running lane.
            for (int i = 0; i < N; ++i) {
                if (!terminated[i]) {
                    int slot = count[i];
                    vx[slot][i] = sampleX[i];
                    vy[slot][i] = sampleY[i];
                    vz[slot][i] = sampleZ[i];
                    ax[slot][i] = sampleAX[i];
                    ay[slot][i] = sampleAY[i];
                    az[slot][i] = sampleAZ[i];
                    ++count[i];
                }
            }
        }
        for (int i = 0; i < N; ++i) {
            // The normal so far is the unnormalized offset; the distance is reported less the containment epsilon (the
            // shapes act as if spherically expanded by it so normals stay valid near contact).
            float distance = (float) Math.sqrt(distanceSquaredBest[i]);
            float inverseDistance = 1f / distance;
            lanes.distance[i] = distance - containment;
            Vector3 normal = lanes.normal[i];
            normal.set(normal.x * inverseDistance, normal.y * inverseDistance, normal.z * inverseDistance);
            Vector3 closestA = lanes.closestA[i];
            closestA.set(normal.x * -containment + closestA.x, normal.y * -containment + closestA.y, normal.z * -containment + closestA.z);
        }
    }
}
