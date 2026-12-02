package com.codewalker.bepu.demos.jme;

import com.codewalker.bepu.demos.DemoHarness;
import com.codewalker.bepu.demos.FreeCamera;
import com.codewalker.bepu.demos.ShapeView;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.jme3.app.SimpleApplication;
import com.jme3.font.BitmapText;
import com.jme3.input.KeyInput;
import com.jme3.input.MouseInput;
import com.jme3.input.controls.ActionListener;
import com.jme3.input.controls.KeyTrigger;
import com.jme3.input.controls.MouseButtonTrigger;
import com.jme3.light.AmbientLight;
import com.jme3.light.DirectionalLight;
import com.jme3.material.Material;
import com.jme3.math.ColorRGBA;
import com.jme3.math.FastMath;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.scene.Geometry;
import com.jme3.scene.Node;
import com.jme3.scene.Spatial;
import com.jme3.scene.shape.Cylinder;
import com.jme3.system.AppSettings;

import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

/** jMonkeyEngine 3 viewer. Uses jME's fly camera (drag with the left mouse button... see help text). */
public final class JmeDemo extends SimpleApplication implements ActionListener {
    private final DemoHarness harness = new DemoHarness();
    private final Node bodiesNode = new Node("bodies");
    private final Map<Long, Spatial> spatials = new HashMap<>();
    private final Map<Long, IShape> spatialShapes = new HashMap<>();
    private final Map<Long, Integer> spatialColors = new HashMap<>();
    private final Set<Long> visited = new HashSet<>();
    private final Map<Integer, Material> materials = new HashMap<>();
    private BitmapText hud;
    private float hudTimer;
    // Optional automated capture: -Dbepu.screenshot=/dir/name (writes /dir/name.png) [-Dbepu.screenshotFrames=240] [-Dbepu.scene=1]
    private final String screenshotPath = System.getProperty("bepu.screenshot");
    private final int screenshotFrames = Integer.getInteger("bepu.screenshotFrames", 240);
    private com.jme3.app.state.ScreenshotAppState screenshotState;
    private int frame;

    public static void main(String[] args) {
        JmeDemo app = new JmeDemo();
        AppSettings settings = new AppSettings(true);
        settings.setTitle("BepuPhysics4J - jMonkeyEngine");
        settings.setResolution(1280, 720);
        settings.setSamples(4);
        settings.setVSync(true);
        settings.setGammaCorrection(false);
        app.setSettings(settings);
        app.setShowSettings(false);
        app.start();
    }

    @Override
    public void simpleInitApp() {
        rootNode.attachChild(bodiesNode);
        viewPort.setBackgroundColor(new ColorRGBA(0.12f, 0.13f, 0.16f, 1));
        DirectionalLight sun = new DirectionalLight(new Vector3f(-0.3f, -1f, -0.5f).normalizeLocal(), new ColorRGBA(0.8f, 0.8f, 0.78f, 1));
        rootNode.addLight(sun);
        rootNode.addLight(new AmbientLight(new ColorRGBA(0.35f, 0.35f, 0.38f, 1)));
        flyCam.setMoveSpeed(12);
        flyCam.setDragToRotate(true);
        cam.setFrustumPerspective(70, (float) cam.getWidth() / cam.getHeight(), 0.1f, 1000f);
        setDisplayStatView(false);

        inputManager.addMapping("pause", new KeyTrigger(KeyInput.KEY_SPACE));
        inputManager.addMapping("step", new KeyTrigger(KeyInput.KEY_N));
        inputManager.addMapping("restart", new KeyTrigger(KeyInput.KEY_R));
        inputManager.addMapping("next", new KeyTrigger(KeyInput.KEY_TAB));
        inputManager.addMapping("previous", new KeyTrigger(KeyInput.KEY_BACK));
        inputManager.addMapping("shoot", new KeyTrigger(KeyInput.KEY_F), new MouseButtonTrigger(MouseInput.BUTTON_RIGHT));
        inputManager.addListener(this, "pause", "step", "restart", "next", "previous", "shoot");
        // Driving keys for scenes with a vehicle (they share WASD/Shift with the fly camera, whose movement the chase
        // camera then overrides), plus C to switch between driving and the free camera.
        inputManager.addMapping("driveForward", new KeyTrigger(KeyInput.KEY_W));
        inputManager.addMapping("driveBackward", new KeyTrigger(KeyInput.KEY_S));
        inputManager.addMapping("driveLeft", new KeyTrigger(KeyInput.KEY_A));
        inputManager.addMapping("driveRight", new KeyTrigger(KeyInput.KEY_D));
        inputManager.addMapping("driveBoost", new KeyTrigger(KeyInput.KEY_LSHIFT));
        inputManager.addMapping("driveBrake", new KeyTrigger(KeyInput.KEY_B));
        inputManager.addMapping("toggleControl", new KeyTrigger(KeyInput.KEY_C));
        inputManager.addListener(this, "driveForward", "driveBackward", "driveLeft", "driveRight", "driveBoost", "driveBrake", "toggleControl");
        // Other letters go to the scene (e.g. Z/X to fire in the colosseum).
        for (char letter = 'A'; letter <= 'Z'; ++letter) {
            if ("WASDQEBCFNR".indexOf(letter) >= 0)
                continue;
            try {
                int keyCode = KeyInput.class.getField("KEY_" + letter).getInt(null);
                inputManager.addMapping("scene" + letter, new KeyTrigger(keyCode));
                inputManager.addListener(this, "scene" + letter);
            } catch (ReflectiveOperationException e) {
                throw new IllegalStateException(e);
            }
        }
        lines = new com.jme3.scene.Mesh();
        lines.setMode(com.jme3.scene.Mesh.Mode.Lines);
        Material lineMaterial = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
        lineMaterial.setBoolean("VertexColor", true);
        linesGeometry = new Geometry("debugLines", lines);
        linesGeometry.setMaterial(lineMaterial);
        rootNode.attachChild(linesGeometry);

        hud = new BitmapText(guiFont);
        hud.setSize(guiFont.getCharSet().getRenderedSize());
        hud.setLocalTranslation(10, cam.getHeight() - 10, 0);
        guiNode.attachChild(hud);
        int sceneIndex = Integer.getInteger("bepu.scene", 0);
        if (sceneIndex != 0)
            harness.loadScene(sceneIndex);
        if (screenshotPath != null) {
            java.io.File file = new java.io.File(screenshotPath);
            screenshotState = new com.jme3.app.state.ScreenshotAppState(file.getParent() + java.io.File.separator, file.getName());
            screenshotState.setIsNumbered(false);
            stateManager.attach(screenshotState);
        }
        resetCamera();
        System.out.println("jME controls: WASD/QZ move, left drag look, right click or F shoot, Space pause, N step, Tab/Backspace scene, R restart"
                + " | Vehicles: WASD drive, Shift boost, B brake, C free camera");
    }

    private com.jme3.scene.Mesh lines;
    private Geometry linesGeometry;
    private final java.util.ArrayList<Float> linePositions = new java.util.ArrayList<>(), lineColors = new java.util.ArrayList<>();

    /** Copies jME's fly camera into the harness camera, which scenes read. */
    private void pushCamera() {
        Vector3f location = cam.getLocation(), direction = cam.getDirection();
        harness.camera.lookAt(new com.codewalker.bepu.utilities.Vector3(location.x, location.y, location.z),
                new com.codewalker.bepu.utilities.Vector3(location.x + direction.x, location.y + direction.y, location.z + direction.z));
    }

    /**
     * Moves jME's camera behind whatever the scene follows (using the shared chase camera logic), or to wherever the
     * scene moved the harness camera.
     */
    private void followVehicle(float dt, float yaw, float pitch, com.codewalker.bepu.utilities.Vector3 position) {
        FreeCamera camera = harness.camera;
        boolean following = harness.followCamera(camera, dt);
        if (!following && camera.yaw == yaw && camera.pitch == pitch && camera.position.x == position.x && camera.position.y == position.y
                && camera.position.z == position.z)
            return;
        com.codewalker.bepu.utilities.Vector3 p = camera.position, f = camera.forward(new com.codewalker.bepu.utilities.Vector3());
        cam.setLocation(new Vector3f(p.x, p.y, p.z));
        cam.lookAtDirection(new Vector3f(f.x, f.y, f.z), Vector3f.UNIT_Y);
    }

    /** Rebuilds the debug line mesh from the scene's lines. */
    private void updateLines() {
        linePositions.clear();
        lineColors.clear();
        harness.forEachLine((a, b, rgb) -> {
            float r = ((rgb >> 16) & 0xFF) / 255f, g = ((rgb >> 8) & 0xFF) / 255f, bl = (rgb & 0xFF) / 255f;
            linePositions.add(a.x); linePositions.add(a.y); linePositions.add(a.z);
            linePositions.add(b.x); linePositions.add(b.y); linePositions.add(b.z);
            for (int i = 0; i < 2; ++i) {
                lineColors.add(r); lineColors.add(g); lineColors.add(bl); lineColors.add(1f);
            }
        });
        if (linePositions.isEmpty()) {
            linesGeometry.setCullHint(Spatial.CullHint.Always);
            return;
        }
        linesGeometry.setCullHint(Spatial.CullHint.Never);
        float[] positions = new float[linePositions.size()], colors = new float[lineColors.size()];
        for (int i = 0; i < positions.length; ++i)
            positions[i] = linePositions.get(i);
        for (int i = 0; i < colors.length; ++i)
            colors[i] = lineColors.get(i);
        lines.setBuffer(com.jme3.scene.VertexBuffer.Type.Position, 3, positions);
        lines.setBuffer(com.jme3.scene.VertexBuffer.Type.Color, 4, colors);
        lines.updateBound();
        linesGeometry.updateModelBound();
    }

    private void resetCamera() {
        harness.resetCamera();
        var p = harness.scene().cameraPosition();
        var t = harness.scene().cameraTarget();
        cam.setLocation(new Vector3f(p.x, p.y, p.z));
        cam.lookAt(new Vector3f(t.x, t.y, t.z), Vector3f.UNIT_Y);
    }

    private void clearSpatials() {
        bodiesNode.detachAllChildren();
        spatials.clear();
        spatialShapes.clear();
        spatialColors.clear();
    }

    @Override
    public void onAction(String name, boolean isPressed, float tpf) {
        if (Boolean.getBoolean("bepu.debugInput"))
            System.out.println("action " + name + " pressed=" + isPressed);
        switch (name) {
            case "driveForward" -> harness.input.forward = isPressed;
            case "driveBackward" -> harness.input.backward = isPressed;
            case "driveLeft" -> harness.input.left = isPressed;
            case "driveRight" -> harness.input.right = isPressed;
            case "driveBoost" -> harness.input.boost = isPressed;
            case "driveBrake" -> harness.input.brake = isPressed;
            default -> {
            }
        }
        if (name.equals("pause") && harness.usesDrivingKeys()) {
            // Scenes that take the movement keys use Space to jump.
            harness.input.jump = isPressed;
            return;
        }
        if (!isPressed)
            return;
        if (name.startsWith("scene")) {
            harness.keyPressed(name.charAt(5));
            return;
        }
        switch (name) {
            case "toggleControl" -> harness.toggleControl();
            case "pause" -> harness.togglePause();
            case "step" -> harness.step();
            case "restart" -> {
                harness.restartScene();
                clearSpatials();
            }
            case "next", "previous" -> {
                if (name.equals("next"))
                    harness.nextScene();
                else
                    harness.previousScene();
                clearSpatials();
                resetCamera();
            }
            case "shoot" -> {
                Vector3f d = cam.getDirection();
                Vector3f o = cam.getLocation().add(d.mult(1.5f));
                harness.shoot(new com.codewalker.bepu.utilities.Vector3(o.x, o.y, o.z), new com.codewalker.bepu.utilities.Vector3(d.x, d.y, d.z), 40);
            }
            default -> {
            }
        }
    }

    private Material material(int rgb) {
        return materials.computeIfAbsent(rgb, c -> {
            Material m = new Material(assetManager, "Common/MatDefs/Light/Lighting.j3md");
            ColorRGBA color = new ColorRGBA(((c >> 16) & 0xFF) / 255f, ((c >> 8) & 0xFF) / 255f, (c & 0xFF) / 255f, 1);
            m.setBoolean("UseMaterialColors", true);
            m.setColor("Diffuse", color);
            m.setColor("Ambient", color);
            return m;
        });
    }

    private Spatial createSpatial(IShape shape, int color) {
        Material m = material(color);
        if (shape instanceof Box box) {
            Geometry g = new Geometry("box", new com.jme3.scene.shape.Box(box.halfWidth, box.halfHeight, box.halfLength));
            g.setMaterial(m);
            return g;
        }
        if (shape instanceof Sphere sphere) {
            Geometry g = new Geometry("sphere", new com.jme3.scene.shape.Sphere(16, 24, sphere.radius));
            g.setMaterial(m);
            return g;
        }
        if (com.codewalker.bepu.demos.FlatMesh.supports(shape)) {
            com.codewalker.bepu.demos.FlatMesh flatMesh = com.codewalker.bepu.demos.FlatMesh.of(shape);
            com.jme3.scene.Mesh mesh = new com.jme3.scene.Mesh();
            mesh.setBuffer(com.jme3.scene.VertexBuffer.Type.Position, 3, flatMesh.positions);
            mesh.setBuffer(com.jme3.scene.VertexBuffer.Type.Normal, 3, flatMesh.normals);
            mesh.updateBound();
            Geometry g = new Geometry(shape.getClass().getSimpleName(), mesh);
            g.setMaterial(m);
            return g;
        }
        if (shape instanceof com.codewalker.bepu.physics.collidables.Cylinder cylinder) {
            // jME cylinders run along Z; bepu cylinders run along Y. Closed = with caps.
            Geometry g = new Geometry("cylinder", new Cylinder(2, 32, cylinder.radius, cylinder.halfLength * 2, true));
            g.setLocalRotation(new Quaternion().fromAngleAxis(FastMath.HALF_PI, Vector3f.UNIT_X));
            g.setMaterial(m);
            Node node = new Node("cylinderNode");
            node.attachChild(g);
            return node;
        }
        if (shape instanceof Capsule capsule) {
            Node node = new Node("capsule");
            // jME cylinders run along Z; bepu capsules run along Y.
            Geometry body = new Geometry("capsuleBody", new Cylinder(2, 24, capsule.radius, capsule.halfLength * 2, false));
            body.setLocalRotation(new Quaternion().fromAngleAxis(FastMath.HALF_PI, Vector3f.UNIT_X));
            body.setMaterial(m);
            node.attachChild(body);
            for (float sign : new float[]{-1, 1}) {
                Geometry cap = new Geometry("capsuleCap", new com.jme3.scene.shape.Sphere(12, 24, capsule.radius));
                cap.setLocalTranslation(0, sign * capsule.halfLength, 0);
                cap.setMaterial(m);
                node.attachChild(cap);
            }
            return node;
        }
        return new Node("unsupported");
    }

    private void sync(long key, IShape shape, RigidPose pose, ShapeView.Kind kind, int color) {
        visited.add(key);
        Spatial spatial = spatials.get(key);
        if (spatial == null || spatialShapes.get(key) != shape) {
            if (spatial != null)
                spatial.removeFromParent();
            spatial = createSpatial(shape, color);
            spatials.put(key, spatial);
            spatialShapes.put(key, shape);
            spatialColors.put(key, color);
            bodiesNode.attachChild(spatial);
        } else if (spatialColors.get(key) != color) {
            // Bodies are dimmed while asleep.
            spatial.setMaterial(material(color));
            spatialColors.put(key, color);
        }
        spatial.setLocalTranslation(pose.position.x, pose.position.y, pose.position.z);
        // jME and bepu both use standard (x, y, z, w) unit quaternions.
        spatial.setLocalRotation(new Quaternion(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w));
    }

    @Override
    public void simpleUpdate(float tpf) {
        pushCamera();
        float yaw = harness.camera.yaw, pitch = harness.camera.pitch;
        var position = harness.camera.position.copy();
        if (screenshotPath != null) {
            ++frame;
            if (frame <= screenshotFrames)
                harness.step();
            if (frame == screenshotFrames)
                screenshotState.takeScreenshot();
            if (frame == screenshotFrames + 3)
                stop();
        } else {
            harness.update(tpf);
        }
        followVehicle(screenshotPath != null ? DemoHarness.TIMESTEP : tpf, yaw, pitch, position);
        updateLines();
        visited.clear();
        harness.forEachShape(this::sync);
        spatials.entrySet().removeIf(entry -> {
            if (visited.contains(entry.getKey()))
                return false;
            entry.getValue().removeFromParent();
            spatialShapes.remove(entry.getKey());
            spatialColors.remove(entry.getKey());
            return true;
        });
        hudTimer += tpf;
        if (hudTimer > 0.25f) {
            hudTimer = 0;
            hud.setText(String.format("%s | bodies %d (%d asleep) | active constraints %d | step %.2f ms (%d threads)%s",
                    harness.sceneTitle(), harness.bodyCount(), harness.sleepingBodyCount(), harness.constraintCount(), harness.lastStepMillis(), harness.threadCount(), harness.isPaused() ? " | PAUSED" : ""));
        }
    }
}
