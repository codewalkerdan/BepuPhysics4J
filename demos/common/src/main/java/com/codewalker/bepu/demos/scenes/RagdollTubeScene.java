package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.demos.SubgroupCollisionFilter;
import com.codewalker.bepu.demos.SubgroupFilteredCallbacks;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.BigCompound;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.CompoundBuilder;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Ragdolls tumbling in a slowly rotating kinematic tube (a big compound of 20 panels and a ridge). High friction and an
 * unlimited recovery velocity with soft contacts. Port of bepu's RagdollTubeDemo (176 ragdolls instead of 704).
 */
public final class RagdollTubeScene extends DemoScene {
    private final CollidableProperty<SubgroupCollisionFilter> filters = new CollidableProperty<>();

    @Override
    public String name() {
        return "Ragdoll tube";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 9, -40);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 8, 0);
    }

    @Override
    public Simulation createSimulation() {
        SubgroupFilteredCallbacks callbacks = new SubgroupFilteredCallbacks(filters);
        callbacks.frictionCoefficient = 2;
        callbacks.maximumRecoveryVelocity = Float.MAX_VALUE;
        callbacks.contactSpringiness.set(new com.codewalker.bepu.physics.constraints.SpringSettings(10, 1));
        return Simulation.create(callbacks, new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(4, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        int ragdollIndex = 0;
        Vector3 spacing = new Vector3(1.7f, 1.8f, 0.5f);
        int width = 4, height = 4, length = 11;
        Vector3 origin = new Vector3(-0.5f * spacing.x * (width - 1), 5, -0.5f * spacing.z * 4 * (length - 1));
        Quaternion orientation = Quaternion.createFromAxisAngle(Vector3.unitY(), (float) Math.PI * 0.05f);
        for (int i = 0; i < width; ++i)
            for (int j = 0; j < height; ++j)
                for (int k = 0; k < length; ++k)
                    RagdollScene.addRagdoll(origin.copy().add(spacing.x * i, spacing.y * j, spacing.z * 4 * k), orientation, ragdollIndex++, filters, simulation);

        Vector3 tubeCenter = new Vector3(0, 8, 0);
        int panelCount = 20;
        float tubeRadius = 6;
        Box panelShape = new Box((float) Math.PI * 2 * tubeRadius / panelCount, 1, 80);
        TypedIndex panelShapeIndex = simulation.shapes.add(panelShape);
        CompoundBuilder builder = new CompoundBuilder(simulation.shapes);
        for (int i = 0; i < panelCount; ++i) {
            Quaternion rotation = Quaternion.createFromAxisAngle(Vector3.unitZ(), i * 2 * (float) Math.PI / panelCount);
            Vector3 localUp = Quaternion.transformUnitY(rotation, new Vector3());
            builder.addForKinematic(panelShapeIndex, new RigidPose(localUp.scale(tubeRadius), rotation), 1);
        }
        builder.addForKinematic(simulation.shapes.add(new Box(1, 2, panelShape.getLength())), new RigidPose(new Vector3(0, tubeRadius - 1, 0)), 0);
        CompoundBuilder.Result tube = builder.buildKinematicCompound();
        BodyHandle tubeHandle = simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(tubeCenter), new BodyVelocity(new Vector3(), new Vector3(0, 0, 0.25f)),
                new CollidableDescription(simulation.shapes.add(new BigCompound(tube.children, simulation.shapes))), new BodyActivityDescription(0)));
        filters.set(tubeHandle, new SubgroupCollisionFilter(Integer.MAX_VALUE));
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(300, 1, 300))));
    }
}
