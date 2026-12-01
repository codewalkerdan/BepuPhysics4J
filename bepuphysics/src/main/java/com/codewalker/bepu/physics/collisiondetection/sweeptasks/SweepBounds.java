package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.PoseIntegration;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of bepu's {@code BoundingBoxHelpers.GetLocalBoundingBoxForSweep} overloads: A's bounds in B's local space, plus the sweep of A relative to B. */
final class SweepBounds {
    /**
     * Ray parameter covering the whole sweep in the children's overlap queries. Deviation: the sweep vectors computed
     * here are full displacements (relative velocity * dt), but bepu's overlap finders cast them with maximumT = dt, so
     * the query only covers dt of the motion (1/60 of it at 60 Hz) and continuous compounds and meshes still tunnel
     * (confirmed in bepu: a 300 u/s continuous compound passes a thin wall). The port casts over the full displacement.
     */
    static final float OVERLAP_QUERY_T = 1;

    private SweepBounds() {
    }

    /** Port of the convex overload; A is a convex at its body's position. */
    static void getLocalBoundingBoxForSweep(IConvexShape shape, Quaternion orientationA, BodyVelocity velocityA,
                                            Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB, float dt,
                                            Vector3 sweep, Vector3 min, Vector3 max) {
        Quaternion inverseOrientationB = Quaternion.conjugate(orientationB, new Quaternion());
        Vector3 relativeDisplacement = new Vector3((velocityA.linear.x - velocityB.linear.x) * dt, (velocityA.linear.y - velocityB.linear.y) * dt,
                (velocityA.linear.z - velocityB.linear.z) * dt);
        Quaternion.transform(relativeDisplacement, inverseOrientationB, sweep);
        Vector3 localOffsetB = Quaternion.transform(offsetB, inverseOrientationB, new Vector3());
        Quaternion localOrientationA = Quaternion.concatenate(orientationA, inverseOrientationB, new Quaternion());
        float maximumRadiusA = shape.maximumRadius(), maximumAngularExpansionA = shape.computeAngularExpansion();
        float angularExpansionA = PoseIntegration.getAngularBoundsExpansion(velocityA.angular.length(), dt, maximumRadiusA, maximumAngularExpansionA);
        float worstCaseRadiusB = sweep.length() + localOffsetB.length();
        float angularExpansionB = PoseIntegration.getAngularBoundsExpansion(velocityB.angular.length(), dt, worstCaseRadiusB + maximumRadiusA,
                worstCaseRadiusB + maximumAngularExpansionA);
        float combinedAngularExpansion = angularExpansionA + angularExpansionB;
        shape.computeBounds(localOrientationA, min, max);
        min.set(min.x - localOffsetB.x - combinedAngularExpansion, min.y - localOffsetB.y - combinedAngularExpansion, min.z - localOffsetB.z - combinedAngularExpansion);
        max.set(max.x - localOffsetB.x + combinedAngularExpansion, max.y - localOffsetB.y + combinedAngularExpansion, max.z - localOffsetB.z + combinedAngularExpansion);
    }

    /** Port of the compound child overload; A is a convex child at a local pose within its body. */
    static void getLocalBoundingBoxForSweep(IConvexShape shape, RigidPose shapePoseLocalToA, Quaternion orientationA, BodyVelocity velocityA,
                                            Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB, float dt,
                                            Vector3 sweep, Vector3 min, Vector3 max) {
        Quaternion inverseOrientationB = Quaternion.conjugate(orientationB, new Quaternion());
        Vector3 relativeDisplacement = new Vector3((velocityA.linear.x - velocityB.linear.x) * dt, (velocityA.linear.y - velocityB.linear.y) * dt,
                (velocityA.linear.z - velocityB.linear.z) * dt);
        Quaternion.transform(relativeDisplacement, inverseOrientationB, sweep);
        Vector3 localOffsetB = Quaternion.transform(offsetB, inverseOrientationB, new Vector3());
        Quaternion orientationALocalToB = Quaternion.concatenate(orientationA, inverseOrientationB, new Quaternion());
        Vector3 rotatedPosition = new Vector3();
        Quaternion rotatedOrientation = new Quaternion();
        CompoundChild.getRotatedChildPose(shapePoseLocalToA.position, shapePoseLocalToA.orientation, orientationALocalToB, rotatedPosition, rotatedOrientation);
        float localOriginToAX = rotatedPosition.x - localOffsetB.x, localOriginToAY = rotatedPosition.y - localOffsetB.y, localOriginToAZ = rotatedPosition.z - localOffsetB.z;
        shape.computeBounds(rotatedOrientation, min, max);
        float maximumRadiusA = shape.maximumRadius(), maximumAngularExpansionA = shape.computeAngularExpansion();
        float worstCaseRadiusA = shapePoseLocalToA.position.length();
        float angularExpansionA = PoseIntegration.getAngularBoundsExpansion(velocityA.angular.length(), dt, worstCaseRadiusA + maximumRadiusA,
                worstCaseRadiusA + maximumAngularExpansionA);
        float worstCaseRadiusB = sweep.length() + localOffsetB.length() + worstCaseRadiusA;
        float angularExpansionB = PoseIntegration.getAngularBoundsExpansion(velocityB.angular.length(), dt, worstCaseRadiusB + maximumRadiusA,
                worstCaseRadiusB + maximumAngularExpansionA);
        float combinedAngularExpansion = angularExpansionA + angularExpansionB;
        min.set(localOriginToAX + min.x - combinedAngularExpansion, localOriginToAY + min.y - combinedAngularExpansion, localOriginToAZ + min.z - combinedAngularExpansion);
        max.set(localOriginToAX + max.x + combinedAngularExpansion, localOriginToAY + max.y + combinedAngularExpansion, localOriginToAZ + max.z + combinedAngularExpansion);
    }

    /** CompoundChild.AsPose. */
    static RigidPose asPose(CompoundChild child, RigidPose target) {
        target.position.set(child.localPosition);
        target.orientation.set(child.localOrientation);
        return target;
    }
}
