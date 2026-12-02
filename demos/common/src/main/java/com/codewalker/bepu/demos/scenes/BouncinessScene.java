package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Bounciness from contact springs: balls with an unlimited recovery velocity, whose contact stiffness rises from left
 * to right and damping from back to front. Undamped stiff springs bounce the most. Port of bepu's BouncinessDemo (a
 * 50 x 50 grid instead of 100 x 100).
 */
public final class BouncinessScene extends DemoScene {
    private final MaterialCallbacks callbacks = new MaterialCallbacks();

    @Override
    public String name() {
        return "Bounciness";
    }

    @Override
    public String controlsText() {
        return "contact stiffness rises to the right, damping toward the camera";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 40, 120);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 20, -40);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(callbacks, new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0), 0, 0), new SolveDescription(1, 8));
    }

    @Override
    public void initialize(Simulation simulation) {
        Sphere shape = new Sphere(1);
        BodyDescription ballDescription = BodyDescription.createDynamic(new RigidPose(), shape.computeInertia(1), new CollidableDescription(simulation.shapes.add(shape)),
                new BodyActivityDescription(1e-2f));
        int count = 50;
        for (int i = 0; i < count; ++i) {
            for (int j = 0; j < count; ++j) {
                ballDescription.pose.position.set(i * 3 - (count - 1) * 3f / 2f, 100, j * 3 - 115);
                float frequency = 5 + 0.25f * 100 * i / count, dampingRatio = (j * 100f / count) * (j * 100f / count) / 10000f;
                callbacks.collidableMaterials.set(simulation.bodies.add(ballDescription),
                        new MaterialCallbacks.SimpleMaterial(new SpringSettings(frequency, dampingRatio), 1, Float.MAX_VALUE));
            }
        }
        callbacks.collidableMaterials.set(simulation.statics.add(new StaticDescription(new Vector3(0, -15, 0), simulation.shapes.add(new Box(2500, 30, 2500)))),
                new MaterialCallbacks.SimpleMaterial(new SpringSettings(30, 1), 1, 2));
    }
}
