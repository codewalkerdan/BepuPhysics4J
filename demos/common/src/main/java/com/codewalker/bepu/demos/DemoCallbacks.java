package com.codewalker.bepu.demos;

import com.codewalker.bepu.physics.AngularIntegrationMode;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.IPoseIntegratorCallbacks;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Ports of the bepu demos' DemoNarrowPhaseCallbacks and DemoPoseIntegratorCallbacks. */
public final class DemoCallbacks {
    private DemoCallbacks() {
    }

    public static final class NarrowPhase implements INarrowPhaseCallbacks {
        public final SpringSettings contactSpringiness;
        public float maximumRecoveryVelocity;
        public float frictionCoefficient;

        public NarrowPhase() {
            this(new SpringSettings(30, 1), 2, 1);
        }

        public NarrowPhase(SpringSettings contactSpringiness, float maximumRecoveryVelocity, float frictionCoefficient) {
            this.contactSpringiness = contactSpringiness;
            this.maximumRecoveryVelocity = maximumRecoveryVelocity;
            this.frictionCoefficient = frictionCoefficient;
        }

        @Override
        public void initialize(Simulation simulation) {
        }

        @Override
        public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
            // Generate contacts only if at least one participant is dynamic; kinematic-kinematic and kinematic-static pairs are skipped.
            return a.mobility() == CollidableMobility.DYNAMIC || b.mobility() == CollidableMobility.DYNAMIC;
        }

        @Override
        public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
            pairMaterial.set(frictionCoefficient, maximumRecoveryVelocity, contactSpringiness);
            return true;
        }
    }

    public static final class PoseIntegrator implements IPoseIntegratorCallbacks {
        public final Vector3 gravity = new Vector3();
        public float linearDamping;
        public float angularDamping;
        private float gravityDtX, gravityDtY, gravityDtZ;
        private float linearDampingDt, angularDampingDt;

        public PoseIntegrator(Vector3 gravity) {
            this(gravity, 0.03f, 0.03f);
        }

        public PoseIntegrator(Vector3 gravity, float linearDamping, float angularDamping) {
            this.gravity.set(gravity);
            this.linearDamping = linearDamping;
            this.angularDamping = angularDamping;
        }

        @Override
        public AngularIntegrationMode angularIntegrationMode() {
            return AngularIntegrationMode.NONCONSERVING;
        }

        @Override
        public boolean allowSubstepsForUnconstrainedBodies() {
            return false;
        }

        @Override
        public boolean integrateVelocityForKinematics() {
            return false;
        }

        @Override
        public void initialize(Simulation simulation) {
        }

        @Override
        public void prepareForIntegration(float dt) {
            // Damping as (1 - d)^dt, clamped like the bepu demos.
            linearDampingDt = (float) StrictMath.pow(Math.min(Math.max(1 - linearDamping, 0), 1), dt);
            angularDampingDt = (float) StrictMath.pow(Math.min(Math.max(1 - angularDamping, 0), 1), dt);
            gravityDtX = gravity.x * dt;
            gravityDtY = gravity.y * dt;
            gravityDtZ = gravity.z * dt;
        }

        @Override
        public void integrateVelocity(int bodyIndex, Vector3 position, Quaternion orientation, BodyInertia localInertia, int workerIndex, float dt, BodyVelocity velocity) {
            velocity.linear.add(gravityDtX, gravityDtY, gravityDtZ).scale(linearDampingDt);
            velocity.angular.scale(angularDampingDt);
        }
    }
}
