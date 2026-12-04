package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoHarness;
import com.codewalker.bepu.demos.DemoMeshHelper;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyReference;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.ContinuousDetection;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.AngularAxisMotor;
import com.codewalker.bepu.physics.constraints.AngularServo;
import com.codewalker.bepu.physics.constraints.Hinge;
import com.codewalker.bepu.physics.constraints.MotorSettings;
import com.codewalker.bepu.physics.constraints.ServoSettings;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.Random;
import java.util.function.DoubleFunction;

/**
 * A dynamic character controller: a capsule driven by a custom motion constraint against whatever supports it, so it
 * walks over boxes, spinning blades, a seesaw, a newt and moving platforms, and pushes dynamic objects around. WASD
 * walk relative to the camera, Shift sprints, Space jumps, and C removes the character or creates one at the camera.
 * Port of bepu's CharacterDemo (CharacterControllers, CharacterMotionConstraint, CharacterInput).
 */
public final class CharacterScene extends DemoScene {
    /** Bepu's CharacterNarrowphaseCallbacks. */
    private static final class Callbacks implements INarrowPhaseCallbacks {
        final CharacterControllers characters;
        private final SpringSettings spring = new SpringSettings(30, 1);

        Callbacks(CharacterControllers characters) {
            this.characters = characters;
        }

        @Override
        public void initialize(Simulation simulation) {
            characters.initialize(simulation);
        }

        @Override
        public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
            return a.mobility() == CollidableMobility.DYNAMIC || b.mobility() == CollidableMobility.DYNAMIC;
        }

        @Override
        public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
            pairMaterial.set(1, 2, spring);
            characters.tryReportContacts(pair, manifold, pairMaterial);
            return true;
        }
    }

    /** A kinematic platform whose velocity chases a pose that moves with time. */
    private record MovingPlatform(BodyHandle bodyHandle, float inverseGoalSatisfactionTime, double timeOffset, DoubleFunction<RigidPose> poseCreator) {
        void update(Simulation simulation, double time) {
            BodyReference body = simulation.bodies.getBodyReference(bodyHandle);
            RigidPose pose = body.getPose();
            BodyVelocity velocity = body.getVelocity();
            RigidPose targetPose = poseCreator.apply(time + timeOffset);
            velocity.linear.sub(targetPose.position, pose.position).scale(inverseGoalSatisfactionTime);
            Quaternion rotation = Quaternion.getRelativeRotation(pose.orientation, targetPose.orientation, new Quaternion());
            float angle = Quaternion.getAxisAngleFromQuaternion(rotation, velocity.angular);
            velocity.angular.scale(angle * inverseGoalSatisfactionTime);
        }
    }

    private final CharacterControllers characters = new CharacterControllers();
    private MovingPlatform[] movingPlatforms;
    private boolean characterActive;
    private BodyHandle characterBody;
    private Capsule characterShape;
    private float characterSpeed;
    private boolean previousJump;
    private double time;
    private Simulation simulation;

    @Override
    public String name() {
        return "Character controller";
    }

    @Override
    public String controlsText() {
        return characterActive ? "WASD walk, Shift sprint, Space jump, mouse look, C removes the character" : "C creates a character at the camera";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(20, 10, 20);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(20, 10, 30);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new Callbacks(characters), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    /** Bepu's CharacterInput constructor. */
    private void createCharacter(Vector3 position) {
        characterActive = true;
        characterShape = new Capsule(0.5f, 1);
        float minimumSpeculativeMargin = 0.1f, mass = 1, maximumHorizontalForce = 20, maximumVerticalGlueForce = 100, jumpVelocity = 6;
        float maximumSlope = (float) Math.PI * 0.4f;
        characterSpeed = 4;
        TypedIndex shapeIndex = simulation.shapes.add(characterShape);
        // Infinite rotational inertia keeps the character upright.
        BodyInertia inertia = new BodyInertia();
        inertia.inverseMass = 1f / mass;
        characterBody = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(position), inertia,
                new CollidableDescription(shapeIndex, minimumSpeculativeMargin, Float.MAX_VALUE, ContinuousDetection.PASSIVE),
                new BodyActivityDescription(characterShape.radius * 0.02f)));
        CharacterControllers.CharacterController character = characters.allocateCharacter(characterBody);
        character.localUp.set(0, 1, 0);
        character.cosMaximumSlope = (float) StrictMath.cos(maximumSlope);
        character.jumpVelocity = jumpVelocity;
        character.maximumVerticalForce = maximumVerticalGlueForce;
        character.maximumHorizontalForce = maximumHorizontalForce;
        character.minimumSupportDepth = characterShape.radius * -0.01f;
        character.minimumSupportContinuationDepth = -minimumSpeculativeMargin;
    }

    private void removeCharacter() {
        TypedIndex shape = simulation.bodies.getBodyReference(characterBody).getCollidable().shape;
        // Removing the body removes its motion constraint too.
        simulation.bodies.remove(characterBody);
        simulation.shapes.remove(shape);
        characters.removeCharacterByBodyHandle(characterBody);
        characterActive = false;
    }

    @Override
    public void initialize(Simulation simulation) {
        this.simulation = simulation;
        createCharacter(new Vector3(0, 2, -4));

        // A field of small boxes: dynamic, kinematic and static.
        Random random = new Random(5);
        Vector3 origin = new Vector3(-3, 0.5f, 0);
        for (int i = 0; i < 12; ++i) {
            for (int j = 0; j < 12; ++j) {
                Vector3 position = origin.copy().add(0.5f * i, 0, -0.5f * j);
                Vector3 axis = new Vector3(0.0001f + random.nextFloat(), 0.0001f + random.nextFloat(), 0.0001f + random.nextFloat()).normalize();
                Quaternion orientation = Quaternion.createFromAxisAngle(axis, 10 * random.nextFloat());
                Box shape = new Box(0.1f + 0.3f * random.nextFloat(), 0.1f + 0.3f * random.nextFloat(), 0.1f + 0.3f * random.nextFloat());
                TypedIndex shapeIndex = simulation.shapes.add(shape);
                RigidPose pose = new RigidPose(position, orientation);
                switch ((i + j) % 3) {
                    case 0 -> simulation.bodies.add(BodyDescription.createDynamic(pose, shape.computeInertia(1), new CollidableDescription(shapeIndex),
                            new BodyActivityDescription(0.01f)));
                    case 1 -> simulation.bodies.add(BodyDescription.createKinematic(pose, new CollidableDescription(shapeIndex), new BodyActivityDescription(0.01f)));
                    default -> simulation.statics.add(new StaticDescription(position, orientation, shapeIndex));
                }
            }
        }

        // Spinning blades of increasing speed.
        TypedIndex bladeShape = simulation.shapes.add(new Box(10, 0.2f, 2));
        BodyInertia bladeInertia = new Box(10, 0.2f, 2).computeInertia(3);
        TypedIndex bladeBaseShape = simulation.shapes.add(new Box(0.2f, 1, 0.2f));
        for (int i = 0; i < 3; ++i) {
            BodyHandle baseHandle = simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(new Vector3(-22, 1, i * 11)), new CollidableDescription(bladeBaseShape),
                    new BodyActivityDescription(0.01f)));
            BodyHandle bladeHandle = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(-22, 1.7f, i * 11)), bladeInertia,
                    new CollidableDescription(bladeShape), new BodyActivityDescription(0.01f)));
            simulation.solver.add(baseHandle, bladeHandle, new Hinge(new Vector3(0, 0.7f, 0), Vector3.unitY(), new Vector3(), Vector3.unitY(), new SpringSettings(30, 1)));
            simulation.solver.add(baseHandle, bladeHandle, new AngularAxisMotor(Vector3.unitY(), (i + 1) * (i + 1) * (i + 1) * (i + 1) * 0.2f,
                    new MotorSettings(5 * (i + 1), 0.0001f)));
        }

        simulation.statics.add(new StaticDescription(new Vector3(0, 0.5f, 0), simulation.shapes.add(DemoMeshHelper.loadModel("/content/newt.obj", new Vector3(15, 15, 15)))));

        // A springy tongue hanging off the newt.
        BodyHandle tongueBase = simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(new Vector3(0, 8.4f, 24)), new CollidableDescription(TypedIndex.NONE),
                new BodyActivityDescription(0)));
        BodyHandle tongue = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 8.4f, 27.5f)), 1, simulation.shapes, new Box(1, 0.1f, 6)));
        simulation.solver.add(tongueBase, tongue, new Hinge(new Vector3(), Vector3.unitX(), new Vector3(0, 0, -3), Vector3.unitX(), new SpringSettings(30, 1)));
        simulation.solver.add(tongueBase, tongue, new AngularServo(Quaternion.identity(), new SpringSettings(2, 0), ServoSettings.createDefault()));

        // A seesaw with a box on one end.
        BodyHandle seesawBase = simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(new Vector3(0, 1, 34)),
                new CollidableDescription(simulation.shapes.add(new Box(0.2f, 1, 0.2f))), new BodyActivityDescription(0.01f)));
        BodyHandle seesaw = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 1.7f, 34)), 1, simulation.shapes, new Box(1, 0.1f, 6)));
        simulation.solver.add(seesawBase, seesaw, new Hinge(new Vector3(0, 0.7f, 0), Vector3.unitX(), new Vector3(), Vector3.unitX(), new SpringSettings(30, 1)));
        simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 2.25f, 35.5f)), 0.5f, simulation.shapes, new Box(1, 1, 1)));

        // Platforms circling the newt, dipping to the ground on one side.
        DoubleFunction<RigidPose> poseCreator = t -> {
            float horizontalScale = (float) (45 + 10 * StrictMath.sin(t * 0.015));
            Vector3 position = new Vector3(0.7f * horizontalScale * (float) StrictMath.sin(t * 0.1), 10 + 4 * (float) StrictMath.sin((t + Math.PI * 0.5f) * 0.25),
                    horizontalScale * (float) StrictMath.cos(t * 0.1));
            float x = Math.max(0, Math.min(1, 1 - (position.z + 20) / -20));
            float smoothStepped = 3 * x * x - 2 * x * x * x;
            position.y = smoothStepped * (position.y - 0.025f) + 0.025f;
            return new RigidPose(position);
        };
        TypedIndex platformShape = simulation.shapes.add(new Box(5, 1, 5));
        movingPlatforms = new MovingPlatform[16];
        for (int i = 0; i < movingPlatforms.length; ++i) {
            double timeOffset = i * 3559;
            BodyHandle handle = simulation.bodies.add(BodyDescription.createKinematic(poseCreator.apply(timeOffset), new CollidableDescription(platformShape),
                    new BodyActivityDescription(-1)));
            movingPlatforms[i] = new MovingPlatform(handle, 60, timeOffset, poseCreator);
        }

        // A field of steps and the ground.
        TypedIndex stepShape = simulation.shapes.add(new Box(4, 1, 4));
        for (int i = 0; i < 8; ++i)
            for (int j = 0; j < 8; ++j)
                simulation.statics.add(new StaticDescription(new Vector3(4 * i + 32, 1, 4 * j), stepShape));
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Box(200, 1, 200))));
    }

    /** Bepu's CharacterInput.UpdateCharacterGoals: movement, sprinting, jumping and a little air control. */
    private void updateCharacterGoals(float dt) {
        float movementX = 0, movementY = 0;
        if (input.forward)
            movementY = 1;
        if (input.backward)
            movementY -= 1;
        if (input.left)
            movementX -= 1;
        if (input.right)
            movementX += 1;
        float movementLengthSquared = movementX * movementX + movementY * movementY;
        if (movementLengthSquared > 0) {
            float inverseLength = 1 / (float) Math.sqrt(movementLengthSquared);
            movementX *= inverseLength;
            movementY *= inverseLength;
        }
        CharacterControllers.CharacterController character = characters.getCharacterByBodyHandle(characterBody);
        character.tryJump = input.jump && !previousJump;
        BodyReference body = simulation.bodies.getBodyReference(characterBody);
        float effectiveSpeed = input.boost ? characterSpeed * 1.75f : characterSpeed;
        float newTargetX = movementX * effectiveSpeed, newTargetY = movementY * effectiveSpeed;
        Vector3 viewDirection = camera.forward(new Vector3());
        boolean moving = newTargetX != 0 || newTargetY != 0;
        // Changing goals don't wake a sleeping character by themselves.
        if (!body.isAwake() && ((character.tryJump && character.supported) || newTargetX != character.targetVelocityX || newTargetY != character.targetVelocityY
                || (moving && !character.viewDirection.equals(viewDirection))))
            simulation.awakener.awakenBody(characterBody);
        character.targetVelocityX = newTargetX;
        character.targetVelocityY = newTargetY;
        character.viewDirection.set(viewDirection);

        // Without a support, the motion constraint does nothing, so give the character a little air control.
        if (!character.supported && movementLengthSquared > 0) {
            Vector3 characterUp = Quaternion.transform(character.localUp, body.getPose().orientation, new Vector3());
            Vector3 characterRight = new Vector3().cross(character.viewDirection, characterUp);
            float rightLengthSquared = characterRight.lengthSquared();
            if (rightLengthSquared > 1e-10f) {
                characterRight.scale(1 / (float) Math.sqrt(rightLengthSquared));
                Vector3 characterForward = new Vector3().cross(characterUp, characterRight);
                Vector3 worldMovementDirection = characterRight.copy().scale(movementX).addScaled(characterForward, movementY);
                float currentVelocity = body.getVelocity().linear.dot(worldMovementDirection);
                float airControlForceScale = 0.2f, airControlSpeedScale = 0.2f;
                float airAccelerationDt = body.getLocalInertia().inverseMass * character.maximumHorizontalForce * airControlForceScale * dt;
                float maximumAirSpeed = effectiveSpeed * airControlSpeedScale;
                float targetVelocity = Math.min(currentVelocity + airAccelerationDt, maximumAirSpeed);
                float velocityChangeAlongMovementDirection = Math.max(0, targetVelocity - currentVelocity);
                body.getVelocity().linear.addScaled(worldMovementDirection, velocityChangeAlongMovementDirection);
            }
        }
    }

    @Override
    public void update(Simulation simulation, float dt) {
        if (characterActive)
            updateCharacterGoals(dt);
        previousJump = input.jump;
        time += dt;
        for (MovingPlatform platform : movingPlatforms)
            platform.update(simulation, time);
    }

    @Override
    public void toggleControl() {
        if (characterActive)
            removeCharacter();
        else
            createCharacter(camera.position.copy());
    }

    @Override
    public boolean usesDrivingKeys() {
        return characterActive;
    }

    /**
     * Bepu's CharacterInput.UpdateCameraPosition: above the character's head, four body lengths back along the view. The
     * harness puts the camera {@link DemoHarness#FOLLOW_DISTANCE} back from the anchor, so the anchor is moved forward
     * by the difference.
     */
    @Override
    public boolean cameraFollowTarget(Vector3 anchor, Vector3 heading) {
        if (!characterActive || simulation == null)
            return false;
        Vector3 forward = camera.forward(new Vector3());
        Vector3 up = new Vector3().cross(camera.right(new Vector3()), forward).normalize();
        float backwardOffset = (characterShape.halfLength + characterShape.radius) * 4;
        anchor.set(simulation.bodies.getBodyReference(characterBody).getPose().position).add(0, characterShape.halfLength, 0)
                .addScaled(up, characterShape.radius * 1.2f).addScaled(forward, DemoHarness.FOLLOW_DISTANCE - backwardOffset);
        heading.set(0, 0, 0);
        return true;
    }
}
