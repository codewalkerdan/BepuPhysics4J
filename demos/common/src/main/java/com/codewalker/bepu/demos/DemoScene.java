package com.codewalker.bepu.demos;

import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.utilities.Vector3;

/** A renderer independent demo scene. Port of the idea of bepu's Demos.Demo. */
public abstract class DemoScene {
    public abstract String name();

    /** Camera start position and look-at target. */
    public Vector3 cameraPosition() {
        return new Vector3(0, 10, 30);
    }

    public Vector3 cameraTarget() {
        return new Vector3(0, 3, 0);
    }

    /** Creates the simulation for this scene; override to customize callbacks or solver settings. */
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    /** Fills the simulation with bodies and statics. */
    public abstract void initialize(Simulation simulation);

    /** Called before every fixed timestep. */
    public void update(Simulation simulation, float dt) {
    }

    /** Keys held in the viewer; the harness keeps this up to date, scenes read it in {@link #update}. */
    protected DemoInput input = new DemoInput();

    void setInput(DemoInput input) {
        this.input = input;
    }

    /** The viewer's camera (owned by the harness); scenes may read it to aim, and move it in {@link #update}. */
    protected FreeCamera camera = new FreeCamera();

    void setCamera(FreeCamera camera) {
        this.camera = camera;
    }

    /**
     * Called when a letter key the viewer doesn't use itself is pressed (upper case, e.g. 'Z'). Returns true if the scene
     * used it.
     */
    public boolean keyPressed(char key) {
        return false;
    }

    /** The harness's thread dispatcher (null when stepping on one thread); scenes may use it for their own parallel work. */
    protected com.codewalker.bepu.utilities.threading.IThreadDispatcher threadDispatcher;

    void setThreadDispatcher(com.codewalker.bepu.utilities.threading.IThreadDispatcher threadDispatcher) {
        this.threadDispatcher = threadDispatcher;
    }

    /** Further simulations the scene steps itself and wants drawn alongside the main one (bepu's dancers). */
    public java.util.List<Simulation> extraSimulations() {
        return java.util.List.of();
    }

    /** Wakes every sleeping body (bepu demos do this after changing solver settings). */
    protected static void awakenAllBodies(Simulation simulation) {
        var sets = new com.codewalker.bepu.utilities.collections.IntList(Math.max(1, simulation.bodies.sets.length));
        for (int i = 1; i < simulation.bodies.sets.length; ++i)
            if (simulation.bodies.sets[i] != null)
                sets.add(i);
        simulation.awakener.awakenSets(sets);
    }

    /** Receives shapes drawn without being in a simulation. */
    @FunctionalInterface
    public interface ShapeSink {
        /** Compound children are drawn with their shapes looked up in the main simulation's {@code Shapes}. */
        void shape(com.codewalker.bepu.physics.collidables.IShape shape, com.codewalker.bepu.physics.RigidPose pose, int rgb);
    }

    /**
     * Draws cosmetic shapes that are not collidables (such as query visualizations); called once per rendered frame,
     * possibly more than once, so it should not change state. The n-th shape drawn keeps the same viewer cache slot, so
     * draw the same shape objects in the same order each frame.
     */
    public void drawShapes(Simulation simulation, ShapeSink shapes) {
    }

    /** Draws debug lines on top of the shapes; called once per rendered frame. */
    public void drawLines(Simulation simulation, LineSink lines) {
    }

    /** True while the scene uses WASD/Shift/B itself (to drive a vehicle); the free camera then ignores them. */
    public boolean usesDrivingKeys() {
        return false;
    }

    /**
     * Called when the viewer shoots (left click) from the camera; return true to handle it instead of the harness
     * launching a ball (a tank firing its cannon, say).
     */
    public boolean shoot(Simulation simulation, Vector3 origin, Vector3 direction) {
        return false;
    }

    /** Called when the control toggle key (C) is pressed. */
    public void toggleControl() {
    }

    /**
     * If the camera should chase something, writes the point it looks over and the direction that something faces,
     * and returns true; the harness then keeps the camera behind it.
     */
    public boolean cameraFollowTarget(Vector3 anchor, Vector3 heading) {
        return false;
    }

    /** Extra control help for this scene, or null. */
    public String controlsText() {
        return null;
    }
}
