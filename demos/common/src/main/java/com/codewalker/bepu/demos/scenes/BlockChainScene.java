package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.BallSocket;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Vector3;

import java.util.Random;

/** Twenty chains of blocks hanging from kinematic anchors; Z sprays 128 coins at them. Port of bepu's BlockChainDemo. */
public final class BlockChainScene extends DemoScene {
    private BodyDescription coinDescription;
    private final Random random = new Random(5);
    private Simulation simulation;

    @Override
    public String name() {
        return "Block chains";
    }

    @Override
    public String controlsText() {
        return "Z sprays coins";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(-30, 8, -60);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 12, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(new SpringSettings(30, 3), 2, 1), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0), 0.03f, 0.2f),
                new SolveDescription(8, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        this.simulation = simulation;
        Box boxShape = new Box(1, 1, 1);
        BodyInertia boxInertia = boxShape.computeInertia(1);
        TypedIndex boxIndex = simulation.shapes.add(boxShape);
        int forkCount = 20, blocksPerChain = 20;
        BodyHandle[] blockHandles = new BodyHandle[blocksPerChain];
        for (int forkIndex = 0; forkIndex < forkCount; ++forkIndex) {
            for (int blockIndex = 0; blockIndex < blocksPerChain; ++blockIndex) {
                blockHandles[blockIndex] = simulation.bodies.add(BodyDescription.createDynamic(
                        new RigidPose(new Vector3(0, 5 + blockIndex * (boxShape.getHeight() + 1), (forkIndex - forkCount * 0.5f) * (boxShape.getLength() + 4))),
                        blockIndex == blocksPerChain - 1 ? new BodyInertia() : boxInertia, new CollidableDescription(boxIndex), new BodyActivityDescription(0.01f)));
            }
            for (int i = 1; i < blocksPerChain; ++i)
                simulation.solver.add(blockHandles[i - 1], blockHandles[i], new BallSocket(new Vector3(0, 1, 0), new Vector3(0, -1, 0), new SpringSettings(30, 5)));
        }
        simulation.statics.add(new StaticDescription(new Vector3(1, -0.5f, 1), simulation.shapes.add(new Box(200, 1, 200))));
        Cylinder coinShape = new Cylinder(1.5f, 0.2f);
        coinDescription = BodyDescription.createDynamic(new RigidPose(), coinShape.computeInertia(1), new CollidableDescription(simulation.shapes.add(coinShape)),
                new BodyActivityDescription(0.03f));
    }

    @Override
    public boolean keyPressed(char key) {
        if (key != 'Z')
            return false;
        Vector3 origin = new Vector3(-30 + 60 * random.nextFloat(), 5 + 30 * random.nextFloat(), -30 + 60 * random.nextFloat());
        Vector3 direction = new Vector3();
        for (int i = 0; i < 128; ++i) {
            direction.set(-1 + 2 * random.nextFloat(), -1 + 2 * random.nextFloat(), -1 + 2 * random.nextFloat());
            float length = direction.length();
            if (length > 1e-7f)
                direction.scale(1 / length);
            else
                direction.set(0, 1, 0);
            coinDescription.pose.position.set(origin).addScaled(direction, 10 * random.nextFloat());
            coinDescription.pose.orientation.set(0.01f + random.nextFloat(), random.nextFloat(), random.nextFloat(), random.nextFloat()).normalize();
            coinDescription.velocity.linear.set(direction).scale(5 + 30 * random.nextFloat());
            simulation.bodies.add(coinDescription);
        }
        return true;
    }
}
