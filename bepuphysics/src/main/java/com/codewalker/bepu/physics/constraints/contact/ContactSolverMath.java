package com.codewalker.bepu.physics.constraints.contact;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Scalar ports of PenetrationLimit, TangentFriction and TwistFriction (two body versions; the one body versions are
 * the same math with body B's inverse mass and inertia set to zero, which the caller arranges).
 * Instances hold scratch vectors and must not be shared between threads.
 */
final class ContactSolverMath {
    private final Vector3 angularA = new Vector3();
    private final Vector3 angularB = new Vector3();
    private final Vector3 scratch = new Vector3();
    private final Vector3 scratch2 = new Vector3();
    // Tangent friction jacobian rows.
    private final Vector3 angularAX = new Vector3();
    private final Vector3 angularAY = new Vector3();
    private final Vector3 angularBX = new Vector3();
    private final Vector3 angularBY = new Vector3();

    // ---------------------------------------------------------------------------------------------------------------
    // PenetrationLimit
    // ---------------------------------------------------------------------------------------------------------------

    /** Returns the updated depth. Port of PenetrationLimit.UpdatePenetrationDepth. */
    float updatePenetrationDepth(float dt, Vector3 contactOffsetA, Vector3 offsetB, Vector3 normal, BodyVelocity velocityA, BodyVelocity velocityB, float penetrationDepth) {
        // contactVelocityA = wA x offsetA + vA
        Vector3 wxra = scratch.cross(velocityA.angular, contactOffsetA).add(velocityA.linear);
        // contactOffsetB = offsetA - offsetB; contactVelocityB = wB x contactOffsetB + vB
        Vector3 contactOffsetB = scratch2.sub(contactOffsetA, offsetB);
        contactOffsetB.cross(velocityB.angular, contactOffsetB).add(velocityB.linear);
        float estimatedDepthChangeVelocity = normal.x * (wxra.x - contactOffsetB.x) + normal.y * (wxra.y - contactOffsetB.y) + normal.z * (wxra.z - contactOffsetB.z);
        return penetrationDepth - estimatedDepthChangeVelocity * dt;
    }

    private static void applyPenetrationImpulse(BodyInertia inertiaA, BodyInertia inertiaB, Vector3 normal, Vector3 angularA, Vector3 angularB,
                                                float correctiveImpulse, BodyVelocity wsvA, BodyVelocity wsvB) {
        float linearVelocityChangeA = correctiveImpulse * inertiaA.inverseMass;
        float linearVelocityChangeB = correctiveImpulse * inertiaB.inverseMass;
        Symmetric3x3 ia = inertiaA.inverseInertiaTensor, ib = inertiaB.inverseInertiaTensor;
        float ax = angularA.x * correctiveImpulse, ay = angularA.y * correctiveImpulse, az = angularA.z * correctiveImpulse;
        float bx = angularB.x * correctiveImpulse, by = angularB.y * correctiveImpulse, bz = angularB.z * correctiveImpulse;
        wsvA.linear.addScaled(normal, linearVelocityChangeA);
        wsvA.angular.add(ax * ia.xx + ay * ia.yx + az * ia.zx, ax * ia.yx + ay * ia.yy + az * ia.zy, ax * ia.zx + ay * ia.zy + az * ia.zz);
        wsvB.linear.addScaled(normal, -linearVelocityChangeB);
        wsvB.angular.add(bx * ib.xx + by * ib.yx + bz * ib.zx, bx * ib.yx + by * ib.yy + bz * ib.zy, bx * ib.zx + by * ib.zy + bz * ib.zz);
    }

    void penetrationWarmStart(BodyInertia inertiaA, BodyInertia inertiaB, Vector3 normal, Vector3 contactOffsetA, Vector3 contactOffsetB,
                              float accumulatedImpulse, BodyVelocity wsvA, BodyVelocity wsvB) {
        angularA.cross(contactOffsetA, normal);
        angularB.cross(normal, contactOffsetB);
        applyPenetrationImpulse(inertiaA, inertiaB, normal, angularA, angularB, accumulatedImpulse, wsvA, wsvB);
    }

    /** Returns the new accumulated impulse. Port of PenetrationLimit.Solve. */
    float penetrationSolve(BodyInertia inertiaA, BodyInertia inertiaB, Vector3 normal, Vector3 contactOffsetA, Vector3 contactOffsetB,
                           float depth, float positionErrorToVelocity, float effectiveMassCFMScale, float maximumRecoveryVelocity, float inverseDt, float softnessImpulseScale,
                           float accumulatedImpulse, BodyVelocity wsvA, BodyVelocity wsvB) {
        angularA.cross(contactOffsetA, normal);
        angularB.cross(normal, contactOffsetB);
        float angularA0 = Symmetric3x3.vectorSandwich(angularA, inertiaA.inverseInertiaTensor);
        float angularB0 = Symmetric3x3.vectorSandwich(angularB, inertiaB.inverseInertiaTensor);
        float linear = inertiaA.inverseMass + inertiaB.inverseMass;
        float effectiveMass = effectiveMassCFMScale / (linear + angularA0 + angularB0);
        float biasVelocity = Math.min(depth * inverseDt, Math.min(depth * positionErrorToVelocity, maximumRecoveryVelocity));
        // ComputeCorrectiveImpulse
        float csvaLinear = Vector3.dot(wsvA.linear, normal);
        float csvaAngular = Vector3.dot(wsvA.angular, angularA);
        float negatedCSVBLinear = Vector3.dot(wsvB.linear, normal);
        float csvbAngular = Vector3.dot(wsvB.angular, angularB);
        float negatedCSI = accumulatedImpulse * softnessImpulseScale + (csvaLinear - negatedCSVBLinear + csvaAngular + csvbAngular - biasVelocity) * effectiveMass;
        float previousAccumulated = accumulatedImpulse;
        accumulatedImpulse = Math.max(0, accumulatedImpulse - negatedCSI);
        float correctiveCSI = accumulatedImpulse - previousAccumulated;
        applyPenetrationImpulse(inertiaA, inertiaB, normal, angularA, angularB, correctiveCSI, wsvA, wsvB);
        return accumulatedImpulse;
    }

    // ---------------------------------------------------------------------------------------------------------------
    // TangentFriction
    // ---------------------------------------------------------------------------------------------------------------

    private void computeTangentJacobians(Vector3 tangentX, Vector3 tangentY, Vector3 offsetA, Vector3 offsetB) {
        angularAX.cross(offsetA, tangentX);
        angularAY.cross(offsetA, tangentY);
        angularBX.cross(tangentX, offsetB);
        angularBY.cross(tangentY, offsetB);
    }

    private void applyTangentImpulse(Vector3 tangentX, Vector3 tangentY, BodyInertia inertiaA, BodyInertia inertiaB, float impulseX, float impulseY,
                                     BodyVelocity wsvA, BodyVelocity wsvB) {
        float lx = impulseX * tangentX.x + impulseY * tangentY.x;
        float ly = impulseX * tangentX.y + impulseY * tangentY.y;
        float lz = impulseX * tangentX.z + impulseY * tangentY.z;
        float aax = impulseX * angularAX.x + impulseY * angularAY.x;
        float aay = impulseX * angularAX.y + impulseY * angularAY.y;
        float aaz = impulseX * angularAX.z + impulseY * angularAY.z;
        float abx = impulseX * angularBX.x + impulseY * angularBY.x;
        float aby = impulseX * angularBX.y + impulseY * angularBY.y;
        float abz = impulseX * angularBX.z + impulseY * angularBY.z;
        Symmetric3x3 ia = inertiaA.inverseInertiaTensor, ib = inertiaB.inverseInertiaTensor;
        float ma = inertiaA.inverseMass, mb = inertiaB.inverseMass;
        wsvA.linear.add(lx * ma, ly * ma, lz * ma);
        wsvA.angular.add(aax * ia.xx + aay * ia.yx + aaz * ia.zx, aax * ia.yx + aay * ia.yy + aaz * ia.zy, aax * ia.zx + aay * ia.zy + aaz * ia.zz);
        wsvB.linear.add(-lx * mb, -ly * mb, -lz * mb);
        wsvB.angular.add(abx * ib.xx + aby * ib.yx + abz * ib.zx, abx * ib.yx + aby * ib.yy + abz * ib.zy, abx * ib.zx + aby * ib.zy + abz * ib.zz);
    }

    void tangentWarmStart(Vector3 tangentX, Vector3 tangentY, Vector3 offsetToManifoldCenterA, Vector3 offsetToManifoldCenterB,
                          BodyInertia inertiaA, BodyInertia inertiaB, float impulseX, float impulseY, BodyVelocity wsvA, BodyVelocity wsvB) {
        computeTangentJacobians(tangentX, tangentY, offsetToManifoldCenterA, offsetToManifoldCenterB);
        applyTangentImpulse(tangentX, tangentY, inertiaA, inertiaB, impulseX, impulseY, wsvA, wsvB);
    }

    private static float sandwich(Vector3 a, Symmetric3x3 m, Vector3 b) {
        float x = a.x * m.xx + a.y * m.yx + a.z * m.zx;
        float y = a.x * m.yx + a.y * m.yy + a.z * m.zy;
        float z = a.x * m.zx + a.y * m.zy + a.z * m.zz;
        return x * b.x + y * b.y + z * b.z;
    }

    /** Solves tangent friction; accumulated impulse is read from and written to impulses[offset], impulses[offset + 1]. */
    void tangentSolve(Vector3 tangentX, Vector3 tangentY, Vector3 offsetToManifoldCenterA, Vector3 offsetToManifoldCenterB,
                      BodyInertia inertiaA, BodyInertia inertiaB, float maximumImpulse, float[] impulses, int offset, BodyVelocity wsvA, BodyVelocity wsvB) {
        computeTangentJacobians(tangentX, tangentY, offsetToManifoldCenterA, offsetToManifoldCenterB);
        // Effective mass: J * M^-1 * JT as a symmetric 2x2.
        float massSum = inertiaA.inverseMass + inertiaB.inverseMass;
        Symmetric3x3 ia = inertiaA.inverseInertiaTensor, ib = inertiaB.inverseInertiaTensor;
        float xx = Vector3.dot(tangentX, tangentX) * massSum + sandwich(angularAX, ia, angularAX) + sandwich(angularBX, ib, angularBX);
        float yx = Vector3.dot(tangentY, tangentX) * massSum + sandwich(angularAY, ia, angularAX) + sandwich(angularBY, ib, angularBX);
        float yy = Vector3.dot(tangentY, tangentY) * massSum + sandwich(angularAY, ia, angularAY) + sandwich(angularBY, ib, angularBY);
        // Symmetric2x2Wide.InvertWithoutOverlap
        float denom = 1f / (yx * yx - xx * yy);
        float exx = -yy * denom;
        float eyx = yx * denom;
        float eyy = -xx * denom;
        // ComputeCorrectiveImpulse
        float csvaLinearX = Vector3.dot(wsvA.linear, tangentX), csvaLinearY = Vector3.dot(wsvA.linear, tangentY);
        float csvaAngularX = Vector3.dot(wsvA.angular, angularAX), csvaAngularY = Vector3.dot(wsvA.angular, angularAY);
        float csvbLinearX = Vector3.dot(wsvB.linear, tangentX), csvbLinearY = Vector3.dot(wsvB.linear, tangentY);
        float csvbAngularX = Vector3.dot(wsvB.angular, angularBX), csvbAngularY = Vector3.dot(wsvB.angular, angularBY);
        float csvX = (csvbLinearX - csvaLinearX) - (csvaAngularX + csvbAngularX);
        float csvY = (csvbLinearY - csvaLinearY) - (csvaAngularY + csvbAngularY);
        float csiX = csvX * exx + csvY * eyx;
        float csiY = csvX * eyx + csvY * eyy;
        float previousX = impulses[offset], previousY = impulses[offset + 1];
        float accumulatedX = previousX + csiX, accumulatedY = previousY + csiY;
        float accumulatedMagnitude = (float) Math.sqrt(accumulatedX * accumulatedX + accumulatedY * accumulatedY);
        float scale = Math.min(1f, maximumImpulse / Math.max(1e-16f, accumulatedMagnitude));
        accumulatedX *= scale;
        accumulatedY *= scale;
        impulses[offset] = accumulatedX;
        impulses[offset + 1] = accumulatedY;
        applyTangentImpulse(tangentX, tangentY, inertiaA, inertiaB, accumulatedX - previousX, accumulatedY - previousY, wsvA, wsvB);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // TwistFriction
    // ---------------------------------------------------------------------------------------------------------------

    private static void applyTwistImpulse(Vector3 angularJacobianA, BodyInertia inertiaA, BodyInertia inertiaB, float correctiveImpulse, BodyVelocity wsvA, BodyVelocity wsvB) {
        float x = angularJacobianA.x * correctiveImpulse, y = angularJacobianA.y * correctiveImpulse, z = angularJacobianA.z * correctiveImpulse;
        Symmetric3x3 ia = inertiaA.inverseInertiaTensor, ib = inertiaB.inverseInertiaTensor;
        wsvA.angular.add(x * ia.xx + y * ia.yx + z * ia.zx, x * ia.yx + y * ia.yy + z * ia.zy, x * ia.zx + y * ia.zy + z * ia.zz);
        wsvB.angular.add(-(x * ib.xx + y * ib.yx + z * ib.zx), -(x * ib.yx + y * ib.yy + z * ib.zy), -(x * ib.zx + y * ib.zy + z * ib.zz));
    }

    void twistWarmStart(Vector3 normal, BodyInertia inertiaA, BodyInertia inertiaB, float accumulatedImpulse, BodyVelocity wsvA, BodyVelocity wsvB) {
        applyTwistImpulse(normal, inertiaA, inertiaB, accumulatedImpulse, wsvA, wsvB);
    }

    float twistSolve(Vector3 normal, BodyInertia inertiaA, BodyInertia inertiaB, float maximumImpulse, float accumulatedImpulse, BodyVelocity wsvA, BodyVelocity wsvB) {
        float angularA = Symmetric3x3.vectorSandwich(normal, inertiaA.inverseInertiaTensor);
        float angularB = Symmetric3x3.vectorSandwich(normal, inertiaB.inverseInertiaTensor);
        float inverseEffectiveMass = angularA + angularB;
        float effectiveMass = inverseEffectiveMass == 0 ? 0 : 1f / inverseEffectiveMass;
        float csvA = Vector3.dot(wsvA.angular, normal);
        float negatedCSVB = Vector3.dot(wsvB.angular, normal);
        float negatedCSI = (csvA - negatedCSVB) * effectiveMass;
        float previousAccumulated = accumulatedImpulse;
        accumulatedImpulse = Math.min(maximumImpulse, Math.max(-maximumImpulse, accumulatedImpulse - negatedCSI));
        applyTwistImpulse(normal, inertiaA, inertiaB, accumulatedImpulse - previousAccumulated, wsvA, wsvB);
        return accumulatedImpulse;
    }
}
