package com.codewalker.bepu.physics;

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

/** Equivalent of the bepu demos' DemoNarrowPhaseCallbacks / DemoPoseIntegratorCallbacks. */
public final class TestCallbacks {
    private TestCallbacks() {
    }

    static final class NarrowPhase implements INarrowPhaseCallbacks {
        final SpringSettings contactSpringiness = new SpringSettings(30, 1);
        float maximumRecoveryVelocity = 2;
        float frictionCoefficient = 1;
        /** Optional child pair filter for compound and mesh pairs (child indices in pair order). */
        java.util.function.BiPredicate<Integer, Integer> childFilter;
        int childTests;
        /** Optional collidable pair filter, consulted before the default "at least one dynamic" rule. */
        java.util.function.BiPredicate<CollidableReference, CollidableReference> pairFilter;

        @Override
        public boolean allowContactGeneration(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB) {
            ++childTests;
            return childFilter == null || childFilter.test(childIndexA, childIndexB);
        }

        @Override
        public void initialize(Simulation simulation) {
        }

        @Override
        public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
            if (pairFilter != null && !pairFilter.test(a, b))
                return false;
            return a.mobility() == CollidableMobility.DYNAMIC || b.mobility() == CollidableMobility.DYNAMIC;
        }

        @Override
        public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
            pairMaterial.set(frictionCoefficient, maximumRecoveryVelocity, contactSpringiness);
            return true;
        }
    }

    static final class PoseIntegrator implements IPoseIntegratorCallbacks {
        final Vector3 gravity;
        AngularIntegrationMode mode = AngularIntegrationMode.NONCONSERVING;
        /** When set, kinematic velocities are integrated too (damped), exercising the solver's kinematic stage. */
        boolean kinematicVelocities;
        private float gx, gy, gz;

        PoseIntegrator(Vector3 gravity) {
            this.gravity = gravity.copy();
        }

        @Override
        public AngularIntegrationMode angularIntegrationMode() {
            return mode;
        }

        @Override
        public boolean allowSubstepsForUnconstrainedBodies() {
            return false;
        }

        @Override
        public boolean integrateVelocityForKinematics() {
            return kinematicVelocities;
        }

        @Override
        public void initialize(Simulation simulation) {
        }

        @Override
        public void prepareForIntegration(float dt) {
            gx = gravity.x * dt;
            gy = gravity.y * dt;
            gz = gravity.z * dt;
        }

        @Override
        public void integrateVelocity(int bodyIndex, Vector3 position, Quaternion orientation, BodyInertia localInertia, int workerIndex, float dt, BodyVelocity velocity) {
            if (localInertia.inverseMass == 0) {
                velocity.linear.scale(0.995f);
                velocity.angular.scale(0.995f);
            } else {
                velocity.linear.add(gx, gy, gz);
            }
        }
    }

    public static Simulation create(int iterations, int substeps) {
        return create(iterations, substeps, new Vector3(0, -10, 0));
    }

    static Simulation create(int iterations, int substeps, Vector3 gravity) {
        return Simulation.create(new NarrowPhase(), new PoseIntegrator(gravity), new SolveDescription(iterations, substeps));
    }
}
