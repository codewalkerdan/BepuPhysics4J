package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.MathHelper;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Restricts two bodies to rotate around a shared axis (2 angular degrees of freedom).
 * Port of BepuPhysics.Constraints.AngularHinge.
 */
public final class AngularHinge implements IConstraintDescription {
    public static final int TYPE_ID = 23;
    static final int PRESTEP_STRIDE = 8;

    /** Hinge axis in body A's local space. */
    public final Vector3 localHingeAxisA = new Vector3();
    /** Hinge axis in body B's local space. */
    public final Vector3 localHingeAxisB = new Vector3();
    public final SpringSettings springSettings = new SpringSettings();

    public AngularHinge() {
    }

    public AngularHinge(Vector3 localHingeAxisA, Vector3 localHingeAxisB, SpringSettings springSettings) {
        this.localHingeAxisA.set(localHingeAxisA);
        this.localHingeAxisB.set(localHingeAxisB);
        this.springSettings.set(springSettings);
    }

    @Override
    public int constraintTypeId() {
        return TYPE_ID;
    }

    @Override
    public TypeProcessor createTypeProcessor() {
        return new Processor();
    }

    @Override
    public void applyDescription(TypeBatch batch, int index) {
        Prestep.checkType(batch, TYPE_ID);
        int o = index * PRESTEP_STRIDE;
        o = Prestep.put(batch.prestep, o, localHingeAxisA);
        o = Prestep.put(batch.prestep, o, localHingeAxisB);
        Prestep.put(batch.prestep, o, springSettings);
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        int o = index * PRESTEP_STRIDE;
        Prestep.get(batch.prestep, o, localHingeAxisA);
        Prestep.get(batch.prestep, o + 3, localHingeAxisB);
        Prestep.get(batch.prestep, o + 6, springSettings);
    }

    /**
     * Port of AngularHingeFunctions.GetErrorAngles: the angles of hinge axis B away from hinge axis A around the two
     * jacobian axes. Writes {x, y} into errorAngles.
     */
    static void getErrorAngles(Vector3 hingeAxisA, Vector3 hingeAxisB, Vector3 jacobianX, Vector3 jacobianY, Vector3 scratchX, Vector3 scratchY, float[] errorAngles) {
        float bDotX = hingeAxisB.dot(jacobianX);
        float bDotY = hingeAxisB.dot(jacobianY);
        // Hinge axis B projected onto the planes perpendicular to X and Y.
        scratchX.set(hingeAxisB).addScaled(jacobianX, -bDotX);
        scratchY.set(hingeAxisB).addScaled(jacobianY, -bDotY);
        float xLength = scratchX.length();
        float yLength = scratchY.length();
        if (xLength < 1e-7f)
            scratchX.set(hingeAxisA);
        else
            scratchX.scale(1f / xLength);
        if (yLength < 1e-7f)
            scratchY.set(hingeAxisA);
        else
            scratchY.scale(1f / yLength);
        float angleX = MathHelper.acos(scratchX.dot(hingeAxisA));
        float angleY = MathHelper.acos(scratchY.dot(hingeAxisA));
        errorAngles[0] = scratchX.dot(jacobianY) < 0 ? angleX : -angleX;
        errorAngles[1] = scratchY.dot(jacobianX) < 0 ? -angleY : angleY;
    }

    /** Shared scratch and jacobian computation for the 2 DOF angular hinge rows. */
    static final class HingeJacobian {
        final Vector3 localX = new Vector3(), localY = new Vector3(), local = new Vector3();
        final Vector3 hingeAxisA = new Vector3(), jacobianX = new Vector3(), jacobianY = new Vector3();
        final Vector3 toVelocityAX = new Vector3(), toVelocityAY = new Vector3(), toVelocityBX = new Vector3(), toVelocityBY = new Vector3();
        // Symmetric 2x2 effective mass.
        float m00, m10, m11;

        void compute(Vector3 localHingeAxisA, Quaternion orientationA) {
            Helpers.buildOrthonormalBasis(localHingeAxisA, localX, localY);
            Quaternion.transform(localHingeAxisA, orientationA, hingeAxisA);
            Quaternion.transform(localX, orientationA, jacobianX);
            Quaternion.transform(localY, orientationA, jacobianY);
        }

        void impulseToVelocity(BodyInertia inertiaA, BodyInertia inertiaB) {
            Symmetric3x3.transform(jacobianX, inertiaA.inverseInertiaTensor, toVelocityAX);
            Symmetric3x3.transform(jacobianY, inertiaA.inverseInertiaTensor, toVelocityAY);
            Symmetric3x3.transform(jacobianX, inertiaB.inverseInertiaTensor, toVelocityBX);
            Symmetric3x3.transform(jacobianY, inertiaB.inverseInertiaTensor, toVelocityBY);
        }

        /** Inverts the 2x2 inverse effective mass; call after {@link #impulseToVelocity}. */
        void effectiveMass() {
            float i00 = toVelocityAX.dot(jacobianX) + toVelocityBX.dot(jacobianX);
            float i10 = toVelocityAY.dot(jacobianX) + toVelocityBY.dot(jacobianX);
            float i11 = toVelocityAY.dot(jacobianY) + toVelocityBY.dot(jacobianY);
            float inverseDeterminant = 1f / (i00 * i11 - i10 * i10);
            m00 = i11 * inverseDeterminant;
            m10 = -i10 * inverseDeterminant;
            m11 = i00 * inverseDeterminant;
        }

        void apply(float x, float y, BodyVelocity a, BodyVelocity b) {
            a.angular.addScaled(toVelocityAX, x).addScaled(toVelocityAY, y);
            b.angular.addScaled(toVelocityBX, -x).addScaled(toVelocityBY, -y);
        }
    }

    public static final class Processor extends TwoBodyTypeProcessor {
        @Override
        public TypeProcessor createWorkerCopy() {
            return new Processor();
        }

        private final HingeJacobian j = new HingeJacobian();
        private final Vector3 hingeAxisB = new Vector3(), scratchX = new Vector3(), scratchY = new Vector3(), difference = new Vector3();
        private final float[] errorAngles = new float[2];
        private final ConstraintMath.Softness softness = new ConstraintMath.Softness();

        public Processor() {
            super(TYPE_ID, PRESTEP_STRIDE, 2);
        }

        @Override
        protected void warmStart(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB, BodyVelocity wsvA, BodyVelocity wsvB) {
            j.compute(Prestep.get(p, pi, j.local), poseA.orientation);
            j.impulseToVelocity(inertiaA, inertiaB);
            j.apply(a[ai], a[ai + 1], wsvA, wsvB);
        }

        @Override
        protected void solve(float[] p, int pi, float[] a, int ai, RigidPose poseA, BodyInertia inertiaA, RigidPose poseB, BodyInertia inertiaB,
                             float dt, float inverseDt, BodyVelocity wsvA, BodyVelocity wsvB) {
            j.compute(Prestep.get(p, pi, j.local), poseA.orientation);
            Quaternion.transform(Prestep.get(p, pi + 3, hingeAxisB), poseB.orientation, hingeAxisB);
            j.impulseToVelocity(inertiaA, inertiaB);
            j.effectiveMass();
            softness.spring(p[pi + 6], p[pi + 7], dt);
            getErrorAngles(j.hingeAxisA, hingeAxisB, j.jacobianX, j.jacobianY, scratchX, scratchY, errorAngles);
            float biasX = -errorAngles[0] * softness.positionErrorToVelocity;
            float biasY = -errorAngles[1] * softness.positionErrorToVelocity;
            // Bepu does not scale the bias impulse by effectiveMassCFMScale here (unlike Hinge); ported as is.
            float biasImpulseX = biasX * j.m00 + biasY * j.m10;
            float biasImpulseY = biasX * j.m10 + biasY * j.m11;
            difference.sub(wsvA.angular, wsvB.angular);
            float csvX = difference.dot(j.jacobianX), csvY = difference.dot(j.jacobianY);
            float csiX = (csvX * j.m00 + csvY * j.m10) * softness.effectiveMassCFMScale + a[ai] * softness.softnessImpulseScale;
            float csiY = (csvX * j.m10 + csvY * j.m11) * softness.effectiveMassCFMScale + a[ai + 1] * softness.softnessImpulseScale;
            csiX = biasImpulseX - csiX;
            csiY = biasImpulseY - csiY;
            a[ai] += csiX;
            a[ai + 1] += csiY;
            j.apply(csiX, csiY, wsvA, wsvB);
        }
    }
}
