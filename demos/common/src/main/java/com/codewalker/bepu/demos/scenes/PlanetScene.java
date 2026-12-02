package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.AngularIntegrationMode;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.IPoseIntegratorCallbacks;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Custom velocity integration pulling every body toward the center of a planet. The library doesn't prescribe any kind of
 * gravity: the pose integrator callbacks decide how velocities change. Port of bepu's PlanetDemo (a quarter of its 32000
 * orbiters).
 */
public final class PlanetScene extends DemoScene {
    /** Pulls bodies toward the planet's center with an inverse square falloff. */
    static final class PlanetaryGravityCallbacks implements IPoseIntegratorCallbacks {
        final Vector3 planetCenter = new Vector3();
        final float gravity;
        private float gravityDt;

        PlanetaryGravityCallbacks(Vector3 planetCenter, float gravity) {
            this.planetCenter.set(planetCenter);
            this.gravity = gravity;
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
            gravityDt = dt * gravity;
        }

        @Override
        public void integrateVelocity(int bodyIndex, Vector3 position, Quaternion orientation, BodyInertia localInertia, int workerIndex, float dt, BodyVelocity velocity) {
            float x = position.x - planetCenter.x, y = position.y - planetCenter.y, z = position.z - planetCenter.z;
            float distance = (float) Math.sqrt(x * x + y * y + z * z);
            float scale = gravityDt / Math.max(1, distance * distance * distance);
            velocity.linear.add(-x * scale, -y * scale, -z * scale);
        }
    }

    @Override
    public String name() {
        return "Planet (custom gravity)";
    }

    @Override
    public String controlsText() {
        return "every body is pulled toward the planet's center by the pose integrator callbacks";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(110, 40, 160);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 30, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(new SpringSettings(30, 1), 2, 1), new PlanetaryGravityCallbacks(new Vector3(), 100000),
                new SolveDescription(4, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Sphere(50))));
        Sphere orbiter = new Sphere(1);
        BodyInertia inertia = orbiter.computeInertia(1);
        TypedIndex orbiterShapeIndex = simulation.shapes.add(orbiter);
        float spacing = 5;
        int length = 20, height = 10, width = 40;
        Vector3 origin = new Vector3(-50 - spacing * length * 0.5f, 95, -spacing * width * 0.5f);
        for (int i = 0; i < length; ++i)
            for (int j = 0; j < height; ++j)
                for (int k = 0; k < width; ++k)
                    simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(origin.copy().add(i * spacing, j * spacing, k * spacing)),
                            new BodyVelocity(new Vector3(30, 0, 0)), inertia, new CollidableDescription(orbiterShapeIndex), new BodyActivityDescription(0.01f)));
    }
}
