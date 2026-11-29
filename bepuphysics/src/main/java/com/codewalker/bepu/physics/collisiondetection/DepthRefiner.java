package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Incrementally refines a sample direction to approach a local minimum depth between two convex shapes (a "tootbird"
 * search: steps toward the origin projected onto the support plane of the best direction seen so far, using a
 * GJK-like simplex). Port of BepuPhysics.CollisionDetection.DepthRefiner (the witness variant; the witness costs little
 * and the plain variant computes the same normal and depth).
 * <p>
 * Everything is expressed in the local space of shape A: shape B is at {@code localOffsetB} with orientation
 * {@code localOrientationB}. Depth along a normal N is dot(support(A, N) - support(B, -N), N).
 * <p>
 * Instances hold scratch state and are not thread safe.
 */
public final class DepthRefiner<A extends IConvexShape, B extends IConvexShape> {
    private final SupportFinder<A> supportFinderA;
    private final SupportFinder<B> supportFinderB;

    /** Refined depth (including margins). */
    public float depth;
    /** Refined normal, pointing from A toward B (the direction in which A is pushed into B), in A's local space. */
    public final Vector3 normal = new Vector3();
    /** Closest point on A (including A's margin) in A's local space. Only meaningful when the search ran. */
    public final Vector3 witnessOnA = new Vector3();

    // Simplex: three vertices with support (Minkowski difference point), support on A, weight and existence.
    private final Vector3[] support = {new Vector3(), new Vector3(), new Vector3()};
    private final Vector3[] supportOnA = {new Vector3(), new Vector3(), new Vector3()};
    private final float[] weight = new float[3];
    private final boolean[] exists = new boolean[3];
    private float weightDenominator;
    private boolean terminated;

    private final Vector3 newSupport = new Vector3(), newSupportOnA = new Vector3(), nextNormal = new Vector3();
    private final Vector3 extremeB = new Vector3(), negatedDirection = new Vector3(), scratch = new Vector3();
    private final Vector3 searchTarget = new Vector3(), ab = new Vector3(), bc = new Vector3(), ca = new Vector3(), triangleNormal = new Vector3();
    private final Vector3 targetToA = new Vector3(), targetToB = new Vector3(), targetToC = new Vector3(), triangleToTarget = new Vector3();
    private final Vector3 t0 = new Vector3(), t1 = new Vector3(), t2 = new Vector3(), t3 = new Vector3();

    public DepthRefiner(SupportFinder<A> supportFinderA, SupportFinder<B> supportFinderB) {
        this.supportFinderA = supportFinderA;
        this.supportFinderB = supportFinderB;
    }

    /** support(N, A) - support(-N, B), plus the point on A. */
    private void findSupport(A a, B b, Vector3 localOffsetB, Matrix3x3 localOrientationB, Vector3 direction, Vector3 support, Vector3 supportOnA) {
        supportFinderA.computeLocalSupport(a, direction, supportOnA);
        negatedDirection.set(direction).negate();
        supportFinderB.computeSupport(b, localOrientationB, negatedDirection, extremeB, scratch);
        extremeB.add(localOffsetB);
        support.sub(supportOnA, extremeB);
    }

    private void fillSlot(int slot, Vector3 s, Vector3 sOnA) {
        // Always fills empty slots: a partial simplex is treated as a degenerate one with duplicates.
        if (exists[slot] || terminated)
            return;
        support[slot].set(s);
        supportOnA[slot].set(sOnA);
        exists[slot] = true;
    }

    private void forceFillSlot(int slot, Vector3 s, Vector3 sOnA) {
        exists[slot] = true;
        support[slot].set(s);
        supportOnA[slot].set(sOnA);
    }

    /**
     * Computes the next sample normal into {@link #nextNormal} (unless the search terminated).
     * {@code hasNewSupport} distinguishes the first call (no new sample) from later ones.
     */
    private void getNextNormal(boolean hasNewSupport, Vector3 s, Vector3 sOnA, Vector3 bestNormal, float bestDepth, float convergenceThreshold) {
        searchTarget.scale(bestNormal, Math.max(0, bestDepth));
        float terminationEpsilon = bestDepth < 0 ? convergenceThreshold - bestDepth : convergenceThreshold;
        float terminationEpsilonSquared = terminationEpsilon * terminationEpsilon;
        if (hasNewSupport) {
            boolean simplexFull = exists[0] && exists[1] && exists[2] && !terminated;
            fillSlot(0, s, sOnA);
            fillSlot(1, s, sOnA);
            fillSlot(2, s, sOnA);
            if (simplexFull) {
                // Choose the subtriangle using the edge plane tests of AD, BD and CD, where D is the new support.
                t0.sub(support[1], support[0]); // ab
                t1.sub(support[0], support[2]); // ca
                t2.cross(t0, t1); // triangle normal
                t3.sub(s, searchTarget);
                t0.cross(t2, t3); // nxOffset
                float adPlaneTest = t0.dot(t1.sub(s, support[0]));
                float bdPlaneTest = t0.dot(t1.sub(s, support[1]));
                float cdPlaneTest = t0.dot(t1.sub(s, support[2]));
                boolean useABD = adPlaneTest >= 0 && bdPlaneTest < 0;
                boolean useBCD = bdPlaneTest >= 0 && cdPlaneTest < 0;
                boolean useCAD = cdPlaneTest >= 0 && adPlaneTest < 0;
                if (!useABD && !useBCD && !useCAD)
                    useABD = true;
                if (useBCD)
                    forceFillSlot(0, s, sOnA);
                if (useCAD)
                    forceFillSlot(1, s, sOnA);
                if (useABD)
                    forceFillSlot(2, s, sOnA);
            }
        } else {
            fillSlot(0, support[0], supportOnA[0]);
            fillSlot(1, support[0], supportOnA[0]);
            fillSlot(2, support[0], supportOnA[0]);
        }
        ab.sub(support[1], support[0]);
        ca.sub(support[0], support[2]);
        bc.sub(support[2], support[1]);
        triangleNormal.cross(ab, ca);
        float triangleNormalLengthSquared = triangleNormal.lengthSquared();
        // Plane sign tests (unscaled barycentric weights).
        targetToA.sub(support[0], searchTarget);
        targetToC.sub(support[2], searchTarget);
        float abPlaneTest = t0.cross(ab, targetToA).dot(triangleNormal);
        float caPlaneTest = t0.cross(ca, targetToC).dot(triangleNormal);
        float bcPlaneTest = triangleNormalLengthSquared - caPlaneTest - abPlaneTest;
        boolean outsideAB = abPlaneTest < 0;
        boolean outsideBC = bcPlaneTest < 0;
        boolean outsideCA = caPlaneTest < 0;
        float abLengthSquared = ab.lengthSquared();
        float bcLengthSquared = bc.lengthSquared();
        float caLengthSquared = ca.lengthSquared();
        float longestEdgeLengthSquared = Math.max(Math.max(abLengthSquared, bcLengthSquared), caLengthSquared);
        boolean simplexDegenerate = triangleNormalLengthSquared <= longestEdgeLengthSquared * 1e-10f;
        boolean simplexIsAVertex = longestEdgeLengthSquared < 1e-14f;
        boolean simplexIsAnEdge = simplexDegenerate && !simplexIsAVertex;
        if (triangleNormal.dot(bestNormal) < 0)
            triangleNormal.negate();
        boolean targetOutsideTriangleEdges = outsideAB || outsideBC || outsideCA;
        // Direction from the closest point on the simplex to the target; the vertex case uses the first entry.
        triangleToTarget.set(targetToA).negate();
        int relevantFeatures = 1;
        if (!terminated) {
            weight[0] = 1;
            weight[1] = 0;
            weight[2] = 0;
            weightDenominator = 1;
        }
        // A vertex simplex sitting on the target: done.
        if (simplexIsAVertex && targetToA.lengthSquared() < terminationEpsilonSquared)
            terminated = true;
        boolean useEdge = (targetOutsideTriangleEdges || simplexIsAnEdge) && !terminated;
        if (useEdge) {
            // Choose the edge closest to the search target.
            targetToB.sub(support[1], searchTarget);
            float abScaledT = Math.max(0, Math.min(abLengthSquared, -targetToA.dot(ab)));
            float bcScaledT = Math.max(0, Math.min(bcLengthSquared, -targetToB.dot(bc)));
            float caScaledT = Math.max(0, Math.min(caLengthSquared, -targetToC.dot(ca)));
            float abT = abScaledT / abLengthSquared;
            float bcT = bcScaledT / bcLengthSquared;
            float caT = caScaledT / caLengthSquared;
            float abDistanceSquared = t0.set(targetToA).addScaled(ab, abT).lengthSquared();
            float bcDistanceSquared = t0.set(targetToB).addScaled(bc, bcT).lengthSquared();
            float caDistanceSquared = t0.set(targetToC).addScaled(ca, caT).lengthSquared();
            boolean bcDegenerate = bcLengthSquared == 0;
            boolean caDegenerate = caLengthSquared == 0;
            boolean abCloserThanBC = bcDegenerate || abDistanceSquared < bcDistanceSquared;
            boolean abCloserThanCA = caDegenerate || abDistanceSquared < caDistanceSquared;
            boolean bcCloserThanCA = caDegenerate || bcDistanceSquared < caDistanceSquared;
            boolean useAB = abCloserThanBC && abCloserThanCA;
            boolean useBC = bcCloserThanCA && !useAB;
            float bestDistanceSquared = useAB ? abDistanceSquared : useBC ? bcDistanceSquared : caDistanceSquared;
            // The target is on the edge: done. (The edge result is still recorded so the witness is accurate.)
            if (bestDistanceSquared <= terminationEpsilonSquared)
                terminated = true;
            float t = useAB ? abT : useBC ? bcT : caT;
            Vector3 edgeOffset = useAB ? ab : useBC ? bc : ca;
            Vector3 edgeStart = useAB ? targetToA : useBC ? targetToB : targetToC;
            triangleToTarget.scale(edgeOffset, -t).sub(edgeStart);
            boolean originNearestStart = t == 0;
            boolean originNearestEnd = t == 1;
            int featureForAB = originNearestStart ? 1 : originNearestEnd ? 2 : 1 + 2;
            int featureForBC = originNearestStart ? 2 : originNearestEnd ? 4 : 2 + 4;
            int featureForCA = originNearestStart ? 4 : originNearestEnd ? 1 : 4 + 1;
            relevantFeatures = useAB ? featureForAB : useBC ? featureForBC : featureForCA;
            float weightEdgeStart = 1 - t;
            weight[0] = useAB ? weightEdgeStart : useBC ? 0 : t;
            weight[1] = useAB ? t : useBC ? weightEdgeStart : 0;
            weight[2] = useAB ? 0 : useBC ? t : weightEdgeStart;
            weightDenominator = 1;
        }
        // Face case.
        boolean targetContainedInEdgePlanes = !targetOutsideTriangleEdges && !simplexDegenerate && !terminated;
        if (targetContainedInEdgePlanes) {
            // Distance from the target to the triangle plane, compared without a division.
            float targetToADot = targetToA.dot(triangleNormal);
            if (targetToADot * targetToADot < terminationEpsilonSquared * triangleNormalLengthSquared)
                terminated = true;
            triangleToTarget.set(triangleNormal);
            relevantFeatures = 1 + 2 + 4;
            weight[0] = bcPlaneTest;
            weight[1] = caPlaneTest;
            weight[2] = abPlaneTest;
            weightDenominator = triangleNormalLengthSquared;
        }
        exists[0] = (relevantFeatures & 1) != 0;
        exists[1] = (relevantFeatures & 2) != 0;
        exists[2] = (relevantFeatures & 4) != 0;
        if (!terminated) {
            // Near penetrating convergence the offset can point nearly 90 degrees away from the previous best; tilt
            // the normal with the offset rather than using it directly.
            if (!(bestDepth <= 0 || targetContainedInEdgePlanes))
                triangleToTarget.scale(4).add(searchTarget);
            nextNormal.scale(triangleToTarget, 1f / triangleToTarget.length());
        }
    }

    /**
     * Searches for the minimum depth direction starting from the (unit length) initial normal.
     * Results are in {@link #depth}, {@link #normal} and {@link #witnessOnA}.
     *
     * @param convergenceThreshold  search stops when the improvement falls below this distance
     * @param minimumDepthThreshold search stops as soon as the depth is known to be below this (e.g. -speculativeMargin)
     */
    public void findMinimumDepth(A a, B b, Vector3 localOffsetB, Matrix3x3 localOrientationB, Vector3 initialNormal,
                                 float convergenceThreshold, float minimumDepthThreshold, int maximumIterations) {
        findSupport(a, b, localOffsetB, localOrientationB, initialNormal, newSupport, newSupportOnA);
        float initialDepth = newSupport.dot(initialNormal);
        // Create the simplex: one real vertex, the others duplicates.
        for (int i = 0; i < 3; ++i) {
            support[i].set(newSupport);
            supportOnA[i].set(newSupportOnA);
            exists[i] = i == 0;
            weight[i] = i == 0 ? 1 : 0;
        }
        weightDenominator = 1;

        float depthThreshold = minimumDepthThreshold;
        if (supportFinderA.hasMargin())
            depthThreshold -= supportFinderA.margin(a);
        if (supportFinderB.hasMargin())
            depthThreshold -= supportFinderB.margin(b);
        terminated = initialDepth < depthThreshold;
        normal.set(initialNormal);
        depth = initialDepth;
        if (terminated) {
            witnessOnA.set(0, 0, 0);
            addMargins(a, b);
            return;
        }
        getNextNormal(false, null, null, normal, depth, convergenceThreshold);
        for (int i = 0; i < maximumIterations; ++i) {
            if (terminated)
                break;
            findSupport(a, b, localOffsetB, localOrientationB, nextNormal, newSupport, newSupportOnA);
            float sampleDepth = newSupport.dot(nextNormal);
            if (sampleDepth < depth) {
                depth = sampleDepth;
                normal.set(nextNormal);
            }
            if (depth <= depthThreshold) {
                terminated = true;
                break;
            }
            getNextNormal(true, newSupport, newSupportOnA, normal, depth, convergenceThreshold);
        }
        addMargins(a, b);
        // Triangle states defer the division converting plane tests to barycentric coordinates until now.
        float inverseDenominator = 1f / weightDenominator;
        witnessOnA.scale(supportOnA[0], weight[0] * inverseDenominator)
                .addScaled(supportOnA[1], weight[1] * inverseDenominator)
                .addScaled(supportOnA[2], weight[2] * inverseDenominator);
        if (supportFinderA.hasMargin())
            witnessOnA.addScaled(normal, supportFinderA.margin(a));
    }

    private void addMargins(A a, B b) {
        if (supportFinderA.hasMargin())
            depth += supportFinderA.margin(a);
        if (supportFinderB.hasMargin())
            depth += supportFinderB.margin(b);
    }
}
