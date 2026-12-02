package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.AngularIntegrationMode;
import com.codewalker.bepu.physics.Bodies;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.IPoseIntegratorCallbacks;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Each body has its own gravity, looked up by handle in a {@link CollidableProperty} during velocity integration:
 * spheres fall slowly, boxes quickly and capsules in between. Port of bepu's PerBodyGravityDemo (half its grid).
 */
public final class PerBodyGravityScene extends DemoScene {
    static final class PerBodyGravityCallbacks implements IPoseIntegratorCallbacks {
        /** Maps body handles to gravity; handles, unlike body indices, don't change when other bodies move or sleep. */
        final CollidableProperty<Float> bodyGravities;
        private Bodies bodies;

        PerBodyGravityCallbacks(CollidableProperty<Float> bodyGravities) {
            this.bodyGravities = bodyGravities;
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
            // The property wants the simulation, which doesn't exist yet when the callbacks are created.
            bodyGravities.initialize(simulation);
            bodies = simulation.bodies;
        }

        @Override
        public void prepareForIntegration(float dt) {
        }

        @Override
        public void integrateVelocity(int bodyIndex, Vector3 position, Quaternion orientation, BodyInertia localInertia, int workerIndex, float dt, BodyVelocity velocity) {
            int handle = bodies.getActiveSet().indexToHandle[bodyIndex];
            velocity.linear.y += bodyGravities.get(new BodyHandle(handle)) * dt;
        }
    }

    private final CollidableProperty<Float> bodyGravities = new CollidableProperty<>();

    @Override
    public String name() {
        return "Per body gravity";
    }

    @Override
    public String controlsText() {
        return "spheres fall slowly, boxes quickly, capsules in between";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 20, 80);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 20, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(new SpringSettings(30, 1), 2, 1), new PerBodyGravityCallbacks(bodyGravities),
                new SolveDescription(4, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Box(1000, 10, 1000))));
        Sphere sphereShape = new Sphere(1);
        Capsule capsuleShape = new Capsule(1, 1);
        Box boxShape = new Box(1, 1, 1);
        BodyInertia[] inertias = {sphereShape.computeInertia(1), capsuleShape.computeInertia(1), boxShape.computeInertia(1)};
        TypedIndex[] shapes = {simulation.shapes.add(sphereShape), simulation.shapes.add(capsuleShape), simulation.shapes.add(boxShape)};
        float[] gravities = {-0.1f, -3, -10};
        float spacing = 4;
        int length = 20, width = 20, height = 10;
        Vector3 origin = new Vector3(-spacing * length * 0.5f, 40, -spacing * width * 0.5f);
        for (int i = 0; i < length; ++i) {
            for (int j = 0; j < height; ++j) {
                for (int k = 0; k < width; ++k) {
                    int type = (i + k) % 3;
                    BodyHandle handle = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(origin.copy().add(i * spacing, j * spacing, k * spacing)),
                            inertias[type], new CollidableDescription(shapes[type]), new BodyActivityDescription(0.001f)));
                    bodyGravities.set(handle, gravities[type]);
                }
            }
        }
    }
}
