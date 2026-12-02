package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.PoseIntegration;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Sweep between two convex shapes. Port of bepu's {@code ConvexPairSweepTask} (ConvexSweepTaskCommon.cs): a
 * conservative advancement root finder that takes {@link DistanceLanes#COUNT} samples per iteration, narrowing the
 * interval [t0, t1] from both ends using each sample's distance and normal, and pulling t1 to the first intersecting
 * sample. The modifier for children with local poses (bepu's {@code OffsetSweep}) is included; without local poses
 * it behaves like {@code UnoffsetSweep}.
 */
public final class ConvexPairSweepTask extends SweepTask {
    private static final int COUNT = DistanceLanes.COUNT;

    private final PairDistanceTester tester;
    private final DistanceLanes lanes = new DistanceLanes();
    private final float[] samples = new float[COUNT];
    private final float[] safeIntervalStart = new float[COUNT], safeIntervalEnd = new float[COUNT], forcedIntervalEnd = new float[COUNT];

    // Sweep modifier state. With offset == false (UnoffsetSweep), the nonlinear contributions are zero.
    private boolean offset;
    private final RigidPose localPoseA = new RigidPose(), localPoseB = new RigidPose();
    private float tangentSpeedA, tangentSpeedB, twiceRadiusA, twiceRadiusB;
    private final Vector3 angularVelocityDirectionA = new Vector3(), angularVelocityDirectionB = new Vector3();

    // Scratch.
    private final Vector3 linearVelocityB = new Vector3(), scratch = new Vector3(), rA = new Vector3(), rB = new Vector3();
    private final Quaternion integratedA = new Quaternion(), integratedB = new Quaternion();
    private final Vector3 childPositionA = new Vector3(), childPositionB = new Vector3();

    @Override
    public SweepTask createWorkerCopy() {
        return new ConvexPairSweepTask(shapeTypeIndexA, shapeTypeIndexB, tester.createWorkerCopy());
    }

    public ConvexPairSweepTask(int shapeTypeA, int shapeTypeB, PairDistanceTester tester) {
        shapeTypeIndexA = shapeTypeA;
        shapeTypeIndexB = shapeTypeB;
        this.tester = tester;
    }

    @Override
    protected boolean preorderedTypeSweep(IShape a, RigidPose localPoseA, Quaternion orientationA, BodyVelocity velocityA,
                                          IShape b, RigidPose localPoseB, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
                                          float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount, SweepResult result) {
        offset = true;
        this.localPoseA.set(localPoseA);
        this.localPoseB.set(localPoseB);
        return sweep((IConvexShape) a, orientationA, velocityA, (IConvexShape) b, offsetB, orientationB, velocityB,
                maximumT, minimumProgression, convergenceThreshold, maximumIterationCount, result);
    }

    @Override
    protected boolean preorderedTypeSweep(IShape a, Quaternion orientationA, BodyVelocity velocityA,
                                          IShape b, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
                                          float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount,
                                          boolean flipRequired, SweepFilter filter, Shapes shapes, SweepTaskRegistry sweepTasks, SweepResult result) {
        offset = false;
        return sweep((IConvexShape) a, orientationA, velocityA, (IConvexShape) b, offsetB, orientationB, velocityB,
                maximumT, minimumProgression, convergenceThreshold, maximumIterationCount, result);
    }

    /** Port of {@code GetSphereCastInterval}: the interval over which a ray from origin hits a sphere at zero. Writes t0/t1 into result. */
    private static boolean getSphereCastInterval(Vector3 origin, Vector3 direction, float radius, SweepResult result) {
        float dLength = direction.length();
        if (dLength == 0) {
            result.t0 = 0;
            result.t1 = Float.MAX_VALUE;
            return origin.lengthSquared() <= radius * radius;
        }
        float inverseDLength = 1f / dLength;
        float dx = direction.x * inverseDLength, dy = direction.y * inverseDLength, dz = direction.z * inverseDLength;
        // Move the origin up to the earliest possible impact time to avoid numerical problems.
        float tOffset = -(origin.x * dx + origin.y * dy + origin.z * dz) - radius;
        if (tOffset < 0)
            tOffset = 0;
        float ox = origin.x + dx * tOffset, oy = origin.y + dy * tOffset, oz = origin.z + dz * tOffset;
        float b = ox * dx + oy * dy + oz * dz;
        float c = (ox * ox + oy * oy + oz * oz) - radius * radius;
        if (b > 0 && c > 0) {
            result.t0 = result.t1 = 0;
            return false;
        }
        float discriminant = b * b - c;
        if (discriminant < 0) {
            result.t0 = result.t1 = 0;
            return false;
        }
        float intervalRadius = (float) Math.sqrt(discriminant);
        result.t0 = (tOffset - intervalRadius - b) * inverseDLength;
        result.t1 = (tOffset + intervalRadius - b) * inverseDLength;
        return true;
    }

    /** System.Numerics Vector3.Normalize: division by the length. */
    private static void normalizeByDivision(Vector3 v) {
        float length = (float) Math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        v.set(v.x / length, v.y / length, v.z / length);
    }

    private boolean getSphereCastInterval(Vector3 offsetB, Vector3 linearVelocityB, float maximumT, float maximumRadiusA, float maximumRadiusB,
                                          Quaternion orientationA, Vector3 angularVelocityA, float angularSpeedA,
                                          Quaternion orientationB, Vector3 angularVelocityB, float angularSpeedB, SweepResult result) {
        Vector3 hitLocation = result.hitLocation, hitNormal = result.hitNormal;
        if (!offset) {
            boolean hit = getSphereCastInterval(offsetB, linearVelocityB, maximumRadiusA + maximumRadiusB, result);
            hitLocation.set(offsetB.x + linearVelocityB.x * result.t0, offsetB.y + linearVelocityB.y * result.t0, offsetB.z + linearVelocityB.z * result.t0);
            hitNormal.negate(hitLocation);
            normalizeByDivision(hitNormal);
            hitLocation.addScaled(hitNormal, maximumRadiusB);
            return hit;
        }
        // The tangent speeds bound the contribution of the child offsets; they don't change over the sweep.
        Quaternion.transform(localPoseA.position, orientationA, rA);
        tangentSpeedA = scratch.cross(rA, angularVelocityA).length();
        Quaternion.transform(localPoseB.position, orientationB, rB);
        tangentSpeedB = scratch.cross(rB, angularVelocityB).length();
        twiceRadiusA = 2 * localPoseA.position.length();
        twiceRadiusB = 2 * localPoseB.position.length();
        if (angularSpeedA > 1e-8f)
            angularVelocityDirectionA.set(angularVelocityA.x / angularSpeedA, angularVelocityA.y / angularSpeedA, angularVelocityA.z / angularSpeedA);
        else
            angularVelocityDirectionA.setZero();
        if (angularSpeedB > 1e-8f)
            angularVelocityDirectionB.set(angularVelocityB.x / angularSpeedB, angularVelocityB.y / angularSpeedB, angularVelocityB.z / angularSpeedB);
        else
            angularVelocityDirectionB.setZero();
        // Angular motion moves a point at most 2 * radius; for short sweeps, extrapolate the tangent speed instead.
        float nonlinearExpansion = Math.min(maximumT * (tangentSpeedA + tangentSpeedB), twiceRadiusA + twiceRadiusB);
        Vector3 offsetBIncludingChildPoses = new Vector3().add(offsetB, rB).sub(rA);
        boolean hit = getSphereCastInterval(offsetBIncludingChildPoses, linearVelocityB, maximumRadiusA + maximumRadiusB + nonlinearExpansion, result);
        hitLocation.set(offsetBIncludingChildPoses.x + linearVelocityB.x * result.t0, offsetBIncludingChildPoses.y + linearVelocityB.y * result.t0,
                offsetBIncludingChildPoses.z + linearVelocityB.z * result.t0);
        hitNormal.negate(hitLocation);
        normalizeByDivision(hitNormal);
        hitLocation.addScaled(hitNormal, maximumRadiusB + nonlinearExpansion);
        return hit;
    }

    private void constructSamples(float t0, float t1, Vector3 initialOffsetB, Quaternion initialOrientationA, Quaternion initialOrientationB,
                                  Vector3 angularA, Vector3 angularB) {
        float sampleSpacing = (t1 - t0) * (1f / (COUNT - 1));
        for (int i = 0; i < COUNT; ++i) {
            float sample = t0 + i * sampleSpacing;
            samples[i] = sample;
            lanes.offsetB[i].set(initialOffsetB.x + linearVelocityB.x * sample, initialOffsetB.y + linearVelocityB.y * sample,
                    initialOffsetB.z + linearVelocityB.z * sample);
            float halfSample = sample * 0.5f;
            if (!offset) {
                PoseIntegration.integrateHalfDt(initialOrientationA, angularA, halfSample, lanes.orientationA[i]);
                PoseIntegration.integrateHalfDt(initialOrientationB, angularB, halfSample, lanes.orientationB[i]);
            } else {
                // The initial orientations belong to the bodies; a child's orientation is localOrientation * bodyOrientation.
                PoseIntegration.integrateHalfDt(initialOrientationA, angularA, halfSample, integratedA);
                Quaternion.concatenate(localPoseA.orientation, integratedA, lanes.orientationA[i]);
                Quaternion.transform(localPoseA.position, integratedA, childPositionA);
                PoseIntegration.integrateHalfDt(initialOrientationB, angularB, halfSample, integratedB);
                Quaternion.concatenate(localPoseB.orientation, integratedB, lanes.orientationB[i]);
                Quaternion.transform(localPoseB.position, integratedB, childPositionB);
                Vector3 sampleOffset = lanes.offsetB[i];
                sampleOffset.set(sampleOffset.x + (childPositionB.x - childPositionA.x), sampleOffset.y + (childPositionB.y - childPositionA.y),
                        sampleOffset.z + (childPositionB.z - childPositionA.z));
            }
        }
    }

    private boolean sweep(IConvexShape a, Quaternion orientationA, BodyVelocity velocityA,
                          IConvexShape b, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
                          float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount, SweepResult result) {
        // Initialize the interval to the tighter of [0, maximumT] and the swept impact interval of the shapes' bounding
        // spheres (a ray cast against a sphere with the combined radius), expanded for angular motion.
        linearVelocityB.sub(velocityB.linear, velocityA.linear);
        float maximumRadiusA = a.maximumRadius(), maximumAngularExpansionA = a.computeAngularExpansion();
        float maximumRadiusB = b.maximumRadius(), maximumAngularExpansionB = b.computeAngularExpansion();
        float angularSpeedA = velocityA.angular.length();
        float angularSpeedB = velocityB.angular.length();
        if (!getSphereCastInterval(offsetB, linearVelocityB, maximumT, maximumRadiusA, maximumRadiusB,
                orientationA, velocityA.angular, angularSpeedA, orientationB, velocityB.angular, angularSpeedB, result)
                || result.t0 > maximumT || result.t1 < 0) {
            result.hitLocation.setZero();
            result.hitNormal.setZero();
            return false;
        }
        // Clamp the interval to the search space.
        float t0 = result.t0;
        float t1 = result.t1;
        if (t0 < 0)
            t0 = 0;
        if (t1 > maximumT)
            t1 = maximumT;
        Vector3 hitLocation = result.hitLocation, hitNormal = result.hitNormal;

        // Conservative advancement from both ends, with samples pushed out speculatively and validated afterwards, and a
        // forced minimum progression so glancing intersections can't stall the search.
        float tangentSpeedAOfShape = maximumRadiusA * angularSpeedA;
        float tangentSpeedBOfShape = maximumRadiusB * angularSpeedB;

        float next0 = t0;
        float next1 = t1;
        constructSamples(t0, t1, offsetB, orientationA, orientationB, velocityA.angular, velocityB.angular);
        boolean intersectionEncountered = false;
        int iterationIndex = 0;
        float divisionGuard = 1e-15f;
        while (true) {
            tester.test(a, b, lanes);
            for (int i = 0; i < COUNT; ++i) {
                Vector3 normal = lanes.normal[i];
                float distance = lanes.distance[i];
                float linearVelocityAlongNormal = normal.x * linearVelocityB.x + normal.y * linearVelocityB.y + normal.z * linearVelocityB.z;
                float nonlinearVelocityContributionA = 0, nonlinearMaximumDisplacementA = 0, nonlinearVelocityContributionB = 0, nonlinearMaximumDisplacementB = 0;
                if (offset) {
                    // Constant angular velocity moves an offset point on a plane perpendicular to the angular velocity, which
                    // bounds the motion of the child offset along the normal.
                    float dotA = normal.x * angularVelocityDirectionA.x + normal.y * angularVelocityDirectionA.y + normal.z * angularVelocityDirectionA.z;
                    float scaleA = (float) Math.sqrt(Math.max(0, 1 - dotA * dotA));
                    nonlinearVelocityContributionA = tangentSpeedA * scaleA;
                    nonlinearMaximumDisplacementA = twiceRadiusA * scaleA;
                    float dotB = normal.x * angularVelocityDirectionB.x + normal.y * angularVelocityDirectionB.y + normal.z * angularVelocityDirectionB.z;
                    float scaleB = (float) Math.sqrt(Math.max(0, 1 - dotB * dotB));
                    nonlinearVelocityContributionB = tangentSpeedB * scaleB;
                    nonlinearMaximumDisplacementB = twiceRadiusB * scaleB;
                }
                // Displacement of any point is bounded over any timespan. Worst cases for A, for B and for both are
                // constructed and the most aggressive safe step is taken (see bepu's derivation).
                float aWorstCaseDistances = Math.max(0, distance - maximumAngularExpansionA - nonlinearMaximumDisplacementA);
                float angularDisplacementB = maximumAngularExpansionB + nonlinearMaximumDisplacementB;
                float bWorstCaseDistances = Math.max(0, distance - angularDisplacementB);
                float bothWorstCaseDistances = Math.max(0, aWorstCaseDistances - angularDisplacementB);
                float bothWorstCaseNextTime = bothWorstCaseDistances / Math.max(divisionGuard, linearVelocityAlongNormal);
                float angularContributionA = nonlinearVelocityContributionA + tangentSpeedAOfShape;
                float angularContributionB = nonlinearVelocityContributionB + tangentSpeedBOfShape;
                float aWorstCaseNextTime = aWorstCaseDistances / Math.max(divisionGuard, linearVelocityAlongNormal + angularContributionB);
                float bWorstCaseNextTime = bWorstCaseDistances / Math.max(divisionGuard, linearVelocityAlongNormal + angularContributionA);
                float bestCaseNextTime = distance / Math.max(divisionGuard, linearVelocityAlongNormal + angularContributionA + angularContributionB);
                float timeToNext = Math.max(Math.max(bothWorstCaseNextTime, aWorstCaseNextTime), Math.max(bWorstCaseNextTime, bestCaseNextTime));
                float aWorstCasePreviousTime = aWorstCaseDistances / Math.max(divisionGuard, angularContributionB - linearVelocityAlongNormal);
                float bWorstCasePreviousTime = bWorstCaseDistances / Math.max(divisionGuard, angularContributionA - linearVelocityAlongNormal);
                float bestCasePreviousTime = distance / Math.max(divisionGuard, angularContributionA + angularContributionB - linearVelocityAlongNormal);
                float timeToPrevious = Math.max(Math.max(-bothWorstCaseNextTime, aWorstCasePreviousTime), Math.max(bWorstCasePreviousTime, bestCasePreviousTime));
                safeIntervalStart[i] = samples[i] - timeToPrevious;
                safeIntervalEnd[i] = samples[i] + timeToNext;
                forcedIntervalEnd[i] = samples[i] + Math.max(timeToNext, minimumProgression);
            }
            if (lanes.intersected[0]) {
                // The first sample intersects; nothing can be done with the rest of the interval this iteration.
                next1 = samples[0];
                intersectionEncountered = true;
            } else {
                int firstIntersectingIndex = COUNT;
                for (int i = 0; i < COUNT; ++i) {
                    if (lanes.intersected[i]) {
                        firstIntersectingIndex = i;
                        next1 = samples[i];
                        intersectionEncountered = true;
                        break;
                    }
                }
                int lastSafeIndex = 0;
                for (int i = 0; i < firstIntersectingIndex; ++i) {
                    lastSafeIndex = i;
                    int nextIndex = i + 1;
                    // The forced interval lets the root finder skip small intersections.
                    if (nextIndex < firstIntersectingIndex && safeIntervalStart[i + 1] > forcedIntervalEnd[i])
                        break;
                }
                next0 = safeIntervalEnd[lastSafeIndex];
                hitNormal.set(lanes.normal[lastSafeIndex]);
                hitLocation.set(lanes.closestA[lastSafeIndex]);
                if (!intersectionEncountered) {
                    // No intersection yet, so t1 can be pulled forward too.
                    for (int i = COUNT - 1; i >= 0; --i) {
                        next1 = safeIntervalStart[i];
                        if (i > 0 && forcedIntervalEnd[i - 1] < next1)
                            break;
                    }
                }
            }

            float sample0 = t0 + minimumProgression;
            float sample1 = t1 - minimumProgression;
            float previousIntervalSpan = t1 - t0;
            // Advancing all the way to the conservative bound can land in intersection in pure linear casts; stopping just
            // short forces another iteration with a better normal and closest point.
            t0 += (next0 - t0) * 0.9999f;
            t1 = next1;
            float intervalSpan = t1 - t0;
            // Stop when a safe path covers the whole interval (inversion), the intersection interval converged, the
            // interval stopped shrinking (precision exhausted), or iterations ran out.
            if (intervalSpan < 0 || (intersectionEncountered && intervalSpan < convergenceThreshold) || intervalSpan >= previousIntervalSpan
                    || ++iterationIndex >= maximumIterationCount)
                break;
            // Keep the aggressive sampling interval inside the conservative one.
            if (sample0 < t0)
                sample0 = t0;
            else if (sample0 > t1)
                sample0 = t1;
            if (sample1 < t0)
                sample1 = t0;
            else if (sample1 > t1)
                sample1 = t1;
            float minimumSpan = minimumProgression * (COUNT - 1);
            float sampleSpan = sample1 - sample0;
            if (sampleSpan < minimumSpan) {
                // Samples are crowded below the minimum progression; push sample 0 back, then sample 1 up (at most halfway to t1).
                sample0 -= (minimumSpan - sampleSpan);
                if (sample0 < t0)
                    sample0 = t0;
                sampleSpan = sample1 - sample0;
                if (sampleSpan < minimumSpan)
                    sample1 += Math.min(minimumSpan - sampleSpan, (t1 - sample1) * 0.5f);
            }
            constructSamples(sample0, sample1, offsetB, orientationA, orientationB, velocityA.angular, velocityB.angular);
        }
        // Move the hit location from the sample's frame to A's position at time zero.
        if (!offset) {
            hitLocation.addScaled(velocityA.linear, t0);
        } else {
            // PoseIntegration.Integrate(new RigidPose { Orientation = orientationA }, velocityA, t0).
            PoseIntegration.integrate(orientationA, velocityA.angular, t0, integratedA);
            Quaternion.transform(localPoseA.position, integratedA, childPositionA);
            hitLocation.set(hitLocation.x + velocityA.linear.x * t0 + childPositionA.x, hitLocation.y + velocityA.linear.y * t0 + childPositionA.y,
                    hitLocation.z + velocityA.linear.z * t0 + childPositionA.z);
        }
        result.t0 = t0;
        result.t1 = t1;
        return intersectionEncountered;
    }
}
