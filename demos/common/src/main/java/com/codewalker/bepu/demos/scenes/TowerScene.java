package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** A circular tower of planks, using substepping for stiffer stacking. */
public final class TowerScene extends DemoScene {
    @Override
    public String name() {
        return "Plank tower (4 substeps)";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 12, 30);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 6, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(2, 4));
    }

    @Override
    public void initialize(Simulation simulation) {
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(200, 1, 200))));
        Box plank = new Box(2.5f, 0.5f, 0.5f);
        var plankIndex = simulation.shapes.add(plank);
        var inertia = plank.computeInertia(1);
        final int levels = 24;
        final int plankCount = 12;
        final float radius = 5f; // Chord between neighboring planks (2 * 5 * sin 15deg = 2.59) exceeds the plank length.
        for (int level = 0; level < levels; ++level) {
            float offset = level % 2 == 0 ? 0 : (float) Math.PI / plankCount;
            for (int i = 0; i < plankCount; ++i) {
                float angle = offset + i * 2 * (float) Math.PI / plankCount;
                Vector3 position = new Vector3((float) StrictMath.cos(angle) * radius, 0.25f + level * 0.5f, (float) StrictMath.sin(angle) * radius);
                Quaternion orientation = Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), (float) Math.PI / 2 - angle);
                simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(position, orientation), inertia,
                        new com.codewalker.bepu.physics.collidables.CollidableDescription(plankIndex, 0.1f), BodyDescription.getDefaultActivity(plank)));
            }
        }
    }
}
