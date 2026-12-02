package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Vector3;

/**
 * A hundred boxes sliding at 20 m/s with friction from 0 (far) to 0.75 (near), set per body through narrow phase
 * callbacks. Port of bepu's FrictionDemo.
 */
public final class FrictionScene extends DemoScene {
    private final MaterialCallbacks callbacks = new MaterialCallbacks();

    @Override
    public String name() {
        return "Friction";
    }

    @Override
    public String controlsText() {
        return "friction from 0 (far) to 0.75 (near), set per body by the narrow phase callbacks";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 20, 200);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 0, 60);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(callbacks, new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0), 0, 0), new SolveDescription(4, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        Box shape = new Box(1, 1, 1);
        BodyDescription boxDescription = BodyDescription.createDynamic(new RigidPose(), new BodyVelocity(new Vector3(20, 0, 0)), shape.computeInertia(1),
                new CollidableDescription(simulation.shapes.add(shape)), new BodyActivityDescription(1e-2f));
        int boxCount = 100;
        float maximumFriction = 0.75f;
        for (int i = 0; i < boxCount; ++i) {
            boxDescription.pose.position.set(-80, 0.5f, i * 1.2f);
            callbacks.collidableMaterials.set(simulation.bodies.add(boxDescription),
                    new MaterialCallbacks.SimpleMaterial(new SpringSettings(30, 1), maximumFriction * i / (boxCount - 1f), 2));
        }
        callbacks.collidableMaterials.set(simulation.statics.add(new StaticDescription(new Vector3(0, -15, 0), simulation.shapes.add(new Box(2500, 30, 2500)))),
                new MaterialCallbacks.SimpleMaterial(new SpringSettings(30, 1), 1, 2));
    }
}
