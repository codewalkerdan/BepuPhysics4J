package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodySet;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.constraints.IConstraintDescription;
import com.codewalker.bepu.physics.constraints.OneBodyTypeProcessor;
import com.codewalker.bepu.physics.constraints.Prestep;
import com.codewalker.bepu.physics.constraints.TwoBodyTypeProcessor;
import com.codewalker.bepu.physics.constraints.TypeBatch;
import com.codewalker.bepu.physics.constraints.TypeProcessor;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * The character's motion constraint, a custom constraint type registered with the solver: it drives the character's
 * horizontal velocity along its support surface toward a target (with a maximum force) and glues it to the support
 * vertically (pulling only, with a maximum force). One version supports against statics, the other against bodies,
 * which get the opposite impulses. Port of bepu's CharacterMotionConstraint.cs (type ids 50 and 51 as in bepu).
 * <p>
 * Prestep layout: surface basis (quaternion; Y is the support normal), maximum horizontal force, maximum vertical
 * force, depth, target velocity (x, y), offset from the character to the support point, and for the dynamic version the
 * offset from the support to the support point. Accumulated impulses: horizontal (x, y), vertical.
 */
final class CharacterMotionConstraints {
    private CharacterMotionConstraints() {
    }

    static final int STATIC_TYPE_ID = 50, DYNAMIC_TYPE_ID = 51;
    private static final int STATIC_PRESTEP_STRIDE = 12, DYNAMIC_PRESTEP_STRIDE = 15, IMPULSE_STRIDE = 3;
    private static final int MAXIMUM_HORIZONTAL_FORCE = 4, MAXIMUM_VERTICAL_FORCE = 5, DEPTH = 6, TARGET_VELOCITY = 7, OFFSET_FROM_CHARACTER = 9,
            OFFSET_FROM_SUPPORT = 12;

    /** Description fields shared by both versions. */
    abstract static class Description implements IConstraintDescription {
        float maximumHorizontalForce, maximumVerticalForce;
        /** Target velocity in the surface basis: x along the basis X axis, y along -Z (forward). */
        float targetVelocityX, targetVelocityY;
        float depth;
        final Quaternion surfaceBasis = new Quaternion();
        final Vector3 offsetFromCharacterToSupportPoint = new Vector3();

        void write(float[] p, int o) {
            Prestep.put(p, o, surfaceBasis);
            p[o + MAXIMUM_HORIZONTAL_FORCE] = maximumHorizontalForce;
            p[o + MAXIMUM_VERTICAL_FORCE] = maximumVerticalForce;
            p[o + DEPTH] = depth;
            p[o + TARGET_VELOCITY] = targetVelocityX;
            p[o + TARGET_VELOCITY + 1] = targetVelocityY;
            Prestep.put(p, o + OFFSET_FROM_CHARACTER, offsetFromCharacterToSupportPoint);
        }

        void read(float[] p, int o) {
            Prestep.get(p, o, surfaceBasis);
            maximumHorizontalForce = p[o + MAXIMUM_HORIZONTAL_FORCE];
            maximumVerticalForce = p[o + MAXIMUM_VERTICAL_FORCE];
            depth = p[o + DEPTH];
            targetVelocityX = p[o + TARGET_VELOCITY];
            targetVelocityY = p[o + TARGET_VELOCITY + 1];
            Prestep.get(p, o + OFFSET_FROM_CHARACTER, offsetFromCharacterToSupportPoint);
        }
    }

    /** Motion constraint against a static support. */
    static final class StaticDescription extends Description {
        @Override
        public int constraintTypeId() {
            return STATIC_TYPE_ID;
        }

        @Override
        public TypeProcessor createTypeProcessor() {
            return new StaticProcessor();
        }

        @Override
        public void applyDescription(TypeBatch batch, int index) {
            write(batch.prestep, index * STATIC_PRESTEP_STRIDE);
        }

        @Override
        public void buildDescription(TypeBatch batch, int index) {
            read(batch.prestep, index * STATIC_PRESTEP_STRIDE);
        }
    }

    /** Motion constraint against a body; the support receives the opposite impulses. */
    static final class DynamicDescription extends Description {
        final Vector3 offsetFromSupportToSupportPoint = new Vector3();

        @Override
        public int constraintTypeId() {
            return DYNAMIC_TYPE_ID;
        }

        @Override
        public TypeProcessor createTypeProcessor() {
            return new DynamicProcessor();
        }

        @Override
        public void applyDescription(TypeBatch batch, int index) {
            int o = index * DYNAMIC_PRESTEP_STRIDE;
            write(batch.prestep, o);
            Prestep.put(batch.prestep, o + OFFSET_FROM_SUPPORT, offsetFromSupportToSupportPoint);
        }

        @Override
        public void buildDescription(TypeBatch batch, int index) {
            int o = index * DYNAMIC_PRESTEP_STRIDE;
            read(batch.prestep, o);
            Prestep.get(batch.prestep, o + OFFSET_FROM_SUPPORT, offsetFromSupportToSupportPoint);
        }
    }

    /**
     * The shared math, for a character A and an optional support B (null inertia for statics). Scratch lives in fields,
     * so each solver worker has its own copy through its processor.
     */
    private static final class Functions {
        final Quaternion basisQuaternion = new Quaternion();
        final Matrix3x3 basis = new Matrix3x3();
        final Vector3 offsetA = new Vector3(), offsetB = new Vector3();
        // Angular jacobians: horizontal X and Y rows, and the vertical row, for each body.
        final Vector3 hAX = new Vector3(), hAY = new Vector3(), vA = new Vector3(), hBX = new Vector3(), hBY = new Vector3(), vB = new Vector3();
        final Vector3 linear = new Vector3(), angular = new Vector3(), change = new Vector3(), scratch = new Vector3(), normal = new Vector3();

        void load(float[] p, int o, boolean twoBody) {
            Prestep.get(p, o, basisQuaternion);
            Matrix3x3.createFromQuaternion(basisQuaternion, basis);
            Prestep.get(p, o + OFFSET_FROM_CHARACTER, offsetA);
            hAX.cross(offsetA, basis.x);
            vA.cross(offsetA, basis.y);
            hAY.cross(offsetA, basis.z);
            if (twoBody) {
                Prestep.get(p, o + OFFSET_FROM_SUPPORT, offsetB);
                hBX.cross(basis.x, offsetB);
                vB.cross(basis.y, offsetB);
                hBY.cross(basis.z, offsetB);
            }
        }

        private void applyAngular(Vector3 angularImpulse, BodyInertia inertia, BodyVelocity velocity) {
            Symmetric3x3.transform(angularImpulse, inertia.inverseInertiaTensor, change);
            velocity.angular.add(change);
        }

        void applyHorizontalImpulse(float ix, float iy, BodyInertia inertiaA, BodyVelocity velocityA, BodyInertia inertiaB, BodyVelocity velocityB) {
            linear.set(basis.x).scale(ix).addScaled(basis.z, iy);
            velocityA.linear.addScaled(linear, inertiaA.inverseMass);
            applyAngular(angular.set(hAX).scale(ix).addScaled(hAY, iy), inertiaA, velocityA);
            if (inertiaB != null) {
                // B's linear jacobians are A's negated.
                velocityB.linear.addScaled(linear, -inertiaB.inverseMass);
                applyAngular(angular.set(hBX).scale(ix).addScaled(hBY, iy), inertiaB, velocityB);
            }
        }

        void applyVerticalImpulse(float impulse, BodyInertia inertiaA, BodyVelocity velocityA, BodyInertia inertiaB, BodyVelocity velocityB) {
            linear.set(basis.y).scale(impulse);
            velocityA.linear.addScaled(linear, inertiaA.inverseMass);
            applyAngular(angular.set(vA).scale(impulse), inertiaA, velocityA);
            if (inertiaB != null) {
                velocityB.linear.addScaled(linear, -inertiaB.inverseMass);
                applyAngular(angular.set(vB).scale(impulse), inertiaB, velocityB);
            }
        }

        void warmStart(float[] p, int pi, float[] a, int ai, BodyInertia inertiaA, BodyVelocity velocityA, BodyInertia inertiaB, BodyVelocity velocityB) {
            load(p, pi, inertiaB != null);
            applyHorizontalImpulse(a[ai], a[ai + 1], inertiaA, velocityA, inertiaB, velocityB);
            applyVerticalImpulse(a[ai + 2], inertiaA, velocityA, inertiaB, velocityB);
        }

        /** v^T * S * w for symmetric S. */
        private float sandwich(Vector3 v, Symmetric3x3 s, Vector3 w) {
            Symmetric3x3.transform(w, s, scratch);
            return v.dot(scratch);
        }

        void solve(float[] p, int pi, float[] a, int ai, float dt, float inverseDt, BodyInertia inertiaA, BodyVelocity velocityA, BodyInertia inertiaB,
                   BodyVelocity velocityB) {
            boolean twoBody = inertiaB != null;
            load(p, pi, twoBody);
            // Horizontal: drive the tangent velocity at the support point toward the target, within the maximum force.
            float horizontalVelocityX = basis.x.dot(velocityA.linear) + velocityA.angular.dot(hAX);
            float horizontalVelocityY = basis.z.dot(velocityA.linear) + velocityA.angular.dot(hAY);
            Symmetric3x3 inverseInertiaA = inertiaA.inverseInertiaTensor;
            float xx = sandwich(hAX, inverseInertiaA, hAX), yx = sandwich(hAY, inverseInertiaA, hAX), yy = sandwich(hAY, inverseInertiaA, hAY);
            float linearContribution = inertiaA.inverseMass;
            if (twoBody) {
                horizontalVelocityX += -basis.x.dot(velocityB.linear) + velocityB.angular.dot(hBX);
                horizontalVelocityY += -basis.z.dot(velocityB.linear) + velocityB.angular.dot(hBY);
                Symmetric3x3 inverseInertiaB = inertiaB.inverseInertiaTensor;
                xx += sandwich(hBX, inverseInertiaB, hBX);
                yx += sandwich(hBY, inverseInertiaB, hBX);
                yy += sandwich(hBY, inverseInertiaB, hBY);
                linearContribution += inertiaB.inverseMass;
            }
            xx += linearContribution;
            yy += linearContribution;
            // Invert the 2x2 symmetric inverse effective mass.
            float inverseDeterminant = 1f / (xx * yy - yx * yx);
            float effectiveXX = yy * inverseDeterminant, effectiveYX = -yx * inverseDeterminant, effectiveYY = xx * inverseDeterminant;
            float changeX = p[pi + TARGET_VELOCITY] - horizontalVelocityX;
            float changeY = -p[pi + TARGET_VELOCITY + 1] - horizontalVelocityY;
            float correctiveX = changeX * effectiveXX + changeY * effectiveYX;
            float correctiveY = changeX * effectiveYX + changeY * effectiveYY;
            float previousX = a[ai], previousY = a[ai + 1];
            float accumulatedX = previousX + correctiveX, accumulatedY = previousY + correctiveY;
            float horizontalImpulseMagnitude = (float) Math.sqrt(accumulatedX * accumulatedX + accumulatedY * accumulatedY);
            float maximumHorizontalImpulse = p[pi + MAXIMUM_HORIZONTAL_FORCE] * dt;
            float scale = Math.min(1, maximumHorizontalImpulse / Math.max(1e-16f, horizontalImpulseMagnitude));
            accumulatedX *= scale;
            accumulatedY *= scale;
            a[ai] = accumulatedX;
            a[ai + 1] = accumulatedY;
            applyHorizontalImpulse(accumulatedX - previousX, accumulatedY - previousY, inertiaA, velocityA, inertiaB, velocityB);

            // Vertical: pull the character toward the support (never push), within the maximum glue force.
            float verticalVelocity = basis.y.dot(velocityA.linear) + velocityA.angular.dot(vA);
            float inverseVerticalEffectiveMass = Symmetric3x3.vectorSandwich(vA, inverseInertiaA) + linearContribution;
            if (twoBody) {
                verticalVelocity += -basis.y.dot(velocityB.linear) + velocityB.angular.dot(vB);
                inverseVerticalEffectiveMass += Symmetric3x3.vectorSandwich(vB, inertiaB.inverseInertiaTensor);
            }
            float verticalBiasVelocity = Math.max(0, p[pi + DEPTH] * inverseDt);
            float verticalCorrectiveImpulse = (verticalBiasVelocity - verticalVelocity) / inverseVerticalEffectiveMass;
            float previousVertical = a[ai + 2];
            float maximumVerticalImpulse = p[pi + MAXIMUM_VERTICAL_FORCE] * dt;
            a[ai + 2] = Math.min(0, Math.max(previousVertical + verticalCorrectiveImpulse, -maximumVerticalImpulse));
            applyVerticalImpulse(a[ai + 2] - previousVertical, inertiaA, velocityA, inertiaB, velocityB);
        }

        /** Estimates the depth change over a substep from the velocity at the support point along the normal. */
        void incrementallyUpdateForSubstep(float dt, BodyVelocity velocityA, BodyVelocity velocityB, float[] p, int pi) {
            Prestep.get(p, pi, basisQuaternion);
            Quaternion.transformUnitY(basisQuaternion, normal);
            Prestep.get(p, pi + OFFSET_FROM_CHARACTER, offsetA);
            scratch.cross(velocityA.angular, offsetA);
            scratch.add(velocityA.linear);
            if (velocityB != null) {
                Prestep.get(p, pi + OFFSET_FROM_SUPPORT, offsetB);
                change.cross(velocityB.angular, offsetB);
                change.add(velocityB.linear);
                scratch.sub(change);
            }
            p[pi + DEPTH] -= normal.dot(scratch) * dt;
        }
    }

    static final class StaticProcessor extends OneBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new StaticProcessor();
        }

        private final Functions functions = new Functions();

        StaticProcessor() {
            super(STATIC_TYPE_ID, STATIC_PRESTEP_STRIDE, IMPULSE_STRIDE);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose pose, BodyInertia inertia, BodyVelocity wsv) {
            functions.warmStart(p, pi, a, ai, inertia, wsv, null, null);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose pose, BodyInertia inertia, float dt, float inverseDt, BodyVelocity wsv) {
            functions.solve(p, pi, a, ai, dt, inverseDt, inertia, wsv, null, null);
        }

        @Override
        public boolean requiresIncrementalSubstepUpdates() {
            return true;
        }

        @Override
        public void incrementallyUpdateForSubstep(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
            int[] refs = typeBatch.bodyReferences;
            for (int i = start; i < end; ++i)
                functions.incrementallyUpdateForSubstep(dt, bodies.velocities[refs[i]], null, typeBatch.prestep, i * prestepStride);
        }
    }

    static final class DynamicProcessor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new DynamicProcessor();
        }

        private final Functions functions = new Functions();

        DynamicProcessor() {
            super(DYNAMIC_TYPE_ID, DYNAMIC_PRESTEP_STRIDE, IMPULSE_STRIDE);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                                 BodyVelocity wsvA, BodyVelocity wsvB) {
            functions.warmStart(p, pi, a, ai, inertiaA, wsvA, inertiaB, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, float dt,
                             float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            functions.solve(p, pi, a, ai, dt, inverseDt, inertiaA, wsvA, inertiaB, wsvB);
        }

        @Override
        public boolean requiresIncrementalSubstepUpdates() {
            return true;
        }

        @Override
        protected void incrementallyUpdateForSubstep(float dt, BodyVelocity wsvA, BodyVelocity wsvB, float[] p, int pi) {
            functions.incrementallyUpdateForSubstep(dt, wsvA, wsvB, p, pi);
        }
    }
}
