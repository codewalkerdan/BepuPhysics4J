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
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** A colosseum made out of boxes, with Z firing bullets and X a heavy ball. Port of bepu's ColosseumDemo. */
public final class ColosseumScene extends DemoScene {
    private static final float PI = (float) Math.PI;
    private BodyDescription bulletDescription, heavyBallDescription;
    private Simulation simulation;

    @Override
    public String name() {
        return "Colosseum";
    }

    @Override
    public String controlsText() {
        return "Z shoots a bullet, X a heavy ball";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(-30, 40, -30);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 12, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(new SpringSettings(30, 1), 2, 1), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)),
                new SolveDescription(8, 1));
    }

    static void createRingWall(Simulation simulation, Vector3 position, Box ringBoxShape, BodyDescription bodyDescription, int height, float radius) {
        float circumference = PI * 2 * radius;
        int boxCountPerRing = (int) (0.9f * circumference / ringBoxShape.getLength());
        float increment = 2 * PI / boxCountPerRing;
        for (int ringIndex = 0; ringIndex < height; ringIndex++) {
            for (int i = 0; i < boxCountPerRing; i++) {
                float angle = ((ringIndex & 1) == 0 ? i + 0.5f : i) * increment;
                bodyDescription.pose.position.set(position.x - (float) StrictMath.cos(angle) * radius, position.y + (ringIndex + 0.5f) * ringBoxShape.getHeight(),
                        position.z + (float) StrictMath.sin(angle) * radius);
                Quaternion.createFromAxisAngle(Vector3.unitY(), angle, bodyDescription.pose.orientation);
                simulation.bodies.add(bodyDescription);
            }
        }
    }

    static void createRingPlatform(Simulation simulation, Vector3 position, Box ringBoxShape, BodyDescription bodyDescription, float radius) {
        float innerCircumference = PI * 2 * (radius - ringBoxShape.halfLength);
        int boxCount = (int) (0.95f * innerCircumference / ringBoxShape.getHeight());
        float increment = 2 * PI / boxCount;
        for (int i = 0; i < boxCount; i++) {
            float angle = i * increment;
            bodyDescription.pose.position.set(position.x - (float) StrictMath.cos(angle) * radius, position.y + ringBoxShape.halfWidth,
                    position.z + (float) StrictMath.sin(angle) * radius);
            Quaternion.concatenate(Quaternion.createFromAxisAngle(Vector3.unitZ(), PI * 0.5f), Quaternion.createFromAxisAngle(Vector3.unitY(), angle + PI * 0.5f),
                    bodyDescription.pose.orientation);
            simulation.bodies.add(bodyDescription);
        }
    }

    static Vector3 createRing(Simulation simulation, Vector3 position, Box ringBoxShape, BodyDescription bodyDescription, float radius, int heightPerPlatformLevel,
                              int platformLevels) {
        position = position.copy();
        for (int platformIndex = 0; platformIndex < platformLevels; ++platformIndex) {
            float wallOffset = ringBoxShape.halfLength - ringBoxShape.halfWidth;
            createRingWall(simulation, position, ringBoxShape, bodyDescription, heightPerPlatformLevel, radius + wallOffset);
            createRingWall(simulation, position, ringBoxShape, bodyDescription, heightPerPlatformLevel, radius - wallOffset);
            createRingPlatform(simulation, position.copy().add(0, heightPerPlatformLevel * ringBoxShape.getHeight(), 0), ringBoxShape, bodyDescription, radius);
            position.y += heightPerPlatformLevel * ringBoxShape.getHeight() + ringBoxShape.getWidth();
        }
        return position;
    }

    @Override
    public void initialize(Simulation simulation) {
        this.simulation = simulation;
        Box ringBoxShape = new Box(0.5f, 1, 3);
        BodyDescription boxDescription = BodyDescription.createDynamic(new RigidPose(), ringBoxShape.computeInertia(1),
                new CollidableDescription(simulation.shapes.add(ringBoxShape)), new BodyActivityDescription(0.01f));

        Vector3 layerPosition = new Vector3();
        int layerCount = 6;
        float innerRadius = 15;
        int heightPerPlatform = 3;
        int platformsPerLayer = 1;
        float ringSpacing = 0.5f;
        for (int layerIndex = 0; layerIndex < layerCount; ++layerIndex) {
            int ringCount = layerCount - layerIndex;
            for (int ringIndex = 0; ringIndex < ringCount; ++ringIndex) {
                createRing(simulation, layerPosition, ringBoxShape, boxDescription,
                        innerRadius + ringIndex * (ringBoxShape.getLength() + ringSpacing) + layerIndex * (ringBoxShape.getLength() - ringBoxShape.getWidth()),
                        heightPerPlatform, platformsPerLayer);
            }
            layerPosition.y += platformsPerLayer * (ringBoxShape.getHeight() * heightPerPlatform + ringBoxShape.getWidth());
        }
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(500, 1, 500))));

        Sphere bulletShape = new Sphere(0.5f);
        bulletDescription = BodyDescription.createDynamic(new RigidPose(), bulletShape.computeInertia(0.1f),
                new CollidableDescription(simulation.shapes.add(bulletShape)), new BodyActivityDescription(0.01f));
        Sphere heavyBallShape = new Sphere(3);
        heavyBallDescription = BodyDescription.createDynamic(new RigidPose(), heavyBallShape.computeInertia(100),
                new CollidableDescription(simulation.shapes.add(heavyBallShape), 0.1f), new BodyActivityDescription(0.01f));
    }

    @Override
    public boolean keyPressed(char key) {
        BodyDescription description = key == 'Z' ? bulletDescription : key == 'X' ? heavyBallDescription : null;
        if (description == null)
            return false;
        description.pose.position.set(camera.position);
        camera.forward(description.velocity.linear).scale(key == 'Z' ? 400 : 100);
        simulation.bodies.add(description);
        return true;
    }
}
