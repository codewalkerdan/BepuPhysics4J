package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.utilities.Vector3;

/** Rows of box pyramids. Port of the spirit of bepu's PyramidDemo (scaled down for a scalar solver). */
public final class PyramidScene extends DemoScene {
    @Override
    public String name() {
        return "Pyramids";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(-16, 10, 22);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 5, 0);
    }

    @Override
    public void initialize(Simulation simulation) {
        Box boxShape = new Box(1, 1, 1);
        BodyInertia boxInertia = boxShape.computeInertia(1);
        TypedIndex boxIndex = simulation.shapes.add(boxShape);
        final int pyramidCount = 4;
        final int rowCount = 14;
        for (int pyramidIndex = 0; pyramidIndex < pyramidCount; ++pyramidIndex) {
            for (int rowIndex = 0; rowIndex < rowCount; ++rowIndex) {
                int columnCount = rowCount - rowIndex;
                for (int columnIndex = 0; columnIndex < columnCount; ++columnIndex) {
                    Vector3 position = new Vector3(
                            (-columnCount * 0.5f + columnIndex) * boxShape.getWidth(),
                            (rowIndex + 0.5f) * boxShape.getHeight(),
                            (pyramidIndex - pyramidCount * 0.5f) * (boxShape.getLength() + 4));
                    simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(position), boxInertia,
                            new CollidableDescription(boxIndex, 0.1f), new BodyActivityDescription(0.01f)));
                }
            }
        }
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(500, 1, 500))));
    }
}
