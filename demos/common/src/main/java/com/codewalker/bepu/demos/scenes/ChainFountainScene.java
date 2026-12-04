package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.BallSocket;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.physics.constraints.SwingLimit;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * A 4096 bead chain coiled in a pile on a raised platform; its end is thrown over the edge, and the falling chain pulls
 * the rest out of the pile in an arc above it (the Mould effect). Port of bepu's ChainFountainDemo.
 */
public final class ChainFountainScene extends DemoScene {
    private final CollidableProperty<RopeNarrowPhaseCallbacks.RopeFilter> filters = new CollidableProperty<>();

    @Override
    public String name() {
        return "Chain fountain";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(5.65f, 3, -23);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(2, 1, -15);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new RopeNarrowPhaseCallbacks(filters, new PairMaterialProperties(0.1f, Float.MAX_VALUE, new SpringSettings(240, 0)), 3),
                new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(1, 12));
    }

    @Override
    public void initialize(Simulation simulation) {
        float beadSpacing = 0.3f;
        Capsule beadShape = new Capsule(0.05f, beadSpacing);
        TypedIndex beadShapeIndex = simulation.shapes.add(beadShape);
        BodyDescription beadDescription = BodyDescription.createDynamic(new RigidPose(), beadShape.computeInertia(1), new CollidableDescription(beadShapeIndex),
                new BodyActivityDescription(0.01f));

        int beadCount = 4096;
        BodyHandle[] handles = new BodyHandle[beadCount];
        float radius = 2.5f;
        float anglePerIteration = 2 * (float) StrictMath.asin(beadSpacing / (2 * radius));
        float heightPerIteration = beadShape.radius * 2 / ((float) Math.PI * 2 / anglePerIteration);
        Vector3 currentPosition = new Vector3(), nextPosition = new Vector3(), offset = new Vector3(), cross = new Vector3();
        for (int i = 0; i < beadCount; ++i) {
            float angle = (float) Math.PI + i * anglePerIteration;
            float nextAngle = (float) Math.PI + (i + 1) * anglePerIteration;
            currentPosition.set(2.8f + (float) StrictMath.sin(angle) * radius, 0.5f + heightPerIteration * i, -15 + (float) StrictMath.cos(angle) * radius);
            nextPosition.set(2.8f + (float) StrictMath.sin(nextAngle) * radius, 0.5f + heightPerIteration * (i + 1), -15 + (float) StrictMath.cos(nextAngle) * radius);
            offset.sub(currentPosition, nextPosition).normalize();
            cross.cross(offset, Vector3.unitY());
            float crossLength = cross.length();
            if (crossLength > 1e-8f)
                Quaternion.createFromAxisAngle(cross.scale(1 / crossLength), (float) StrictMath.asin(crossLength), beadDescription.pose.orientation);
            else
                beadDescription.pose.orientation.setIdentity();
            beadDescription.pose.position.set(currentPosition).add(0, 0, i * 0.006f);
            if (i > beadCount - 32)
                beadDescription.velocity.linear.set(20, 0, 0);
            handles[i] = simulation.bodies.add(beadDescription);
            filters.set(handles[i], new RopeNarrowPhaseCallbacks.RopeFilter((short) 1, (short) i));
            if (i > 0) {
                simulation.solver.add(handles[i - 1], handles[i], new BallSocket(new Vector3(0, beadSpacing * 0.5f, 0), new Vector3(0, beadSpacing * -0.5f, 0),
                        new SpringSettings(120, 1)));
                simulation.solver.add(handles[i - 1], handles[i], new SwingLimit(Vector3.unitY(), Vector3.unitY(), (float) Math.PI * 0.05f, new SpringSettings(120, 1)));
            }
        }

        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Box(11.6f, 0.2f, 40))));
        TypedIndex wall = simulation.shapes.add(new Box(0.4f, 1, 40));
        simulation.statics.add(new StaticDescription(new Vector3(5.65f, 0.4f, 0), wall));
        simulation.statics.add(new StaticDescription(new Vector3(-5.65f, 0.4f, 0), wall));
        simulation.statics.add(new StaticDescription(new Vector3(0, -500, 0), simulation.shapes.add(new Box(500, 1, 500))));
    }
}
