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
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.scene.Geometry;
import com.jme3.scene.Mesh;
import com.jme3.scene.Node;
import com.jme3.scene.Spatial;
import com.jme3.scene.VertexBuffer;
import com.jme3.scene.instancing.InstancedNode;
import com.jme3.scene.shape.Cylinder;
import com.jme3.system.AppSettings;

import java.util.HashMap;
import java.nio.FloatBuffer;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

/**
 * jMonkeyEngine 3 viewer. Uses jME's fly camera (drag with the left mouse button... see help text).
 * <p>
 * Shapes are drawn with hardware instancing: every collidable is one {@link Geometry} under an {@link InstancedNode},
 * and geometries sharing a mesh and a material (one per color) are drawn in one call. Boxes, spheres and cylinders
 * share a unit mesh scaled per instance; capsules share a mesh per (quantized) size, hulls and meshes one per shape
 * ({@link com.codewalker.bepu.demos.FlatMesh#cacheKey}).
 */
public final class JmeDemo extends SimpleApplication implements ActionListener {
    private final DemoHarness harness = new DemoHarness();
    private InstancedNode bodiesNode = new InstancedNode("bodies");
    /**
     * One per drawn collidable. Keyed through a primitive long map with dense indices ({@code spatialEntries} is
     * parallel to it), so syncing allocates nothing per body per frame; {@code syncFrame} marks the ones drawn.
     */
    private static final class SpatialEntry {
        Spatial spatial;
        IShape shape;
        int color;
        long syncFrame;
    }

    private final com.codewalker.bepu.utilities.collections.LongIntMap spatialIndex = new com.codewalker.bepu.utilities.collections.LongIntMap(256);
    private SpatialEntry[] spatialEntries = new SpatialEntry[256];
    private long syncFrame;
    private final Quaternion rotationScratch = new Quaternion();
    private final ShapeView syncShape = this::sync;
    private final Map<Integer, Material> materials = new HashMap<>();
    /** Shared meshes: unit box, sphere and cylinder, capsules by size, hulls and meshes by FlatMesh cache key. */
    private Mesh unitBox, unitSphere, unitCylinder;
    private final Map<Long, Mesh> capsuleMeshes = new HashMap<>();
    private final Map<Object, Mesh> flatMeshes = new HashMap<>();
    /** Set when geometries were attached this frame, so the instanced node regroups them. */
    private boolean needsInstancing;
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
        // Replace the instanced node rather than emptying it: InstancedNode.detachAllChildren detaches (and cleans up)
        // its batches before the geometries in them, which then fail to leave the cleaned-up batch (jME 3.9).
        rootNode.detachChild(bodiesNode);
        bodiesNode = new InstancedNode("bodies");
        rootNode.attachChild(bodiesNode);
        // Hull and mesh shapes belong to the old simulation; capsule sizes may not come back either.
        flatMeshes.clear();
        capsuleMeshes.clear();
        java.util.Arrays.fill(spatialEntries, 0, spatialIndex.count, null);
        spatialIndex.clear();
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
            m.setBoolean("UseInstancing", true);
            m.setColor("Diffuse", color);
            m.setColor("Ambient", color);
            return m;
        });
    }

    /** Rotates a mesh's positions and normals a quarter turn about X, so jME's Z-axis cylinders run along Y like bepu's. */
    private static Mesh zToY(Mesh mesh) {
        for (VertexBuffer.Type type : new VertexBuffer.Type[]{VertexBuffer.Type.Position, VertexBuffer.Type.Normal}) {
            FloatBuffer buffer = (FloatBuffer) mesh.getBuffer(type).getData();
            for (int i = 0; i + 2 < buffer.limit(); i += 3) {
                float y = buffer.get(i + 1), z = buffer.get(i + 2);
                buffer.put(i + 1, -z);
                buffer.put(i + 2, y);
            }
            mesh.getBuffer(type).updateData(buffer);
        }
        mesh.updateBound();
        return mesh;
    }

    /**
     * A capsule along Y: two hemispheres joined at duplicated equator rings, so the band between them is the side with
     * horizontal normals. Capsules can't share a unit mesh because scaling would squash the caps.
     */
    private static Mesh capsuleMesh(float radius, float halfLength) {
        int slices = 24, hemisphereStacks = 8, rings = 2 * (hemisphereStacks + 1);
        float[] positions = new float[rings * (slices + 1) * 3], normals = new float[positions.length];
        int v = 0;
        for (int ring = 0; ring < rings; ++ring) {
            boolean top = ring <= hemisphereStacks;
            // Angle from the top pole; the two middle rings are both at the equator.
            float phi = (float) Math.PI * 0.5f * (top ? ring : ring - 1) / hemisphereStacks;
            float offset = top ? halfLength : -halfLength;
            for (int slice = 0; slice <= slices; ++slice) {
                float theta = 2 * (float) Math.PI * slice / slices;
                float nx = (float) (Math.sin(phi) * Math.cos(theta)), ny = (float) Math.cos(phi), nz = (float) (Math.sin(phi) * Math.sin(theta));
                normals[v] = nx;
                normals[v + 1] = ny;
                normals[v + 2] = nz;
                positions[v] = nx * radius;
                positions[v + 1] = ny * radius + offset;
                positions[v + 2] = nz * radius;
                v += 3;
            }
        }
        int[] indices = new int[(rings - 1) * slices * 6];
        int i = 0;
        for (int ring = 0; ring < rings - 1; ++ring) {
            for (int slice = 0; slice < slices; ++slice) {
                int a = ring * (slices + 1) + slice, b = a + 1, c = a + slices + 1, d = c + 1;
                // Counterclockwise seen from outside.
                indices[i++] = a;
                indices[i++] = b;
                indices[i++] = c;
                indices[i++] = b;
                indices[i++] = d;
                indices[i++] = c;
            }
        }
        Mesh mesh = new Mesh();
        mesh.setBuffer(VertexBuffer.Type.Position, 3, positions);
        mesh.setBuffer(VertexBuffer.Type.Normal, 3, normals);
        mesh.setBuffer(VertexBuffer.Type.Index, 3, indices);
        mesh.updateBound();
        return mesh;
    }

    private static Mesh flatMesh(IShape shape) {
        com.codewalker.bepu.demos.FlatMesh flatMesh = com.codewalker.bepu.demos.FlatMesh.of(shape);
        Mesh mesh = new Mesh();
        mesh.setBuffer(VertexBuffer.Type.Position, 3, flatMesh.positions);
        mesh.setBuffer(VertexBuffer.Type.Normal, 3, flatMesh.normals);
        mesh.updateBound();
        return mesh;
    }

    /** Quantizes capsule dimensions to 1/1024 so slightly different sizes still share a mesh. */
    private static long capsuleKey(Capsule capsule) {
        return ((long) Math.round(capsule.radius * 1024) << 32) | (Math.round(capsule.halfLength * 1024) & 0xFFFFFFFFL);
    }

    /**
     * One geometry per shape, with a shared mesh and its shape-specific size as the geometry's local scale (which
     * {@link #sync} leaves alone). Returns null for shapes the viewer can't draw.
     */
    private Geometry createGeometry(IShape shape, int color) {
        Mesh mesh;
        Vector3f scale = new Vector3f(1, 1, 1);
        if (shape instanceof Box box) {
            if (unitBox == null)
                unitBox = new com.jme3.scene.shape.Box(1, 1, 1);
            mesh = unitBox;
            scale.set(box.halfWidth, box.halfHeight, box.halfLength);
        } else if (shape instanceof Sphere sphere) {
            if (unitSphere == null)
                unitSphere = new com.jme3.scene.shape.Sphere(16, 24, 1);
            mesh = unitSphere;
            scale.set(sphere.radius, sphere.radius, sphere.radius);
        } else if (shape instanceof com.codewalker.bepu.physics.collidables.Cylinder cylinder) {
            if (unitCylinder == null)
                unitCylinder = zToY(new Cylinder(2, 32, 1, 2, true));
            mesh = unitCylinder;
            scale.set(cylinder.radius, cylinder.halfLength, cylinder.radius);
        } else if (shape instanceof Capsule capsule) {
            mesh = capsuleMeshes.computeIfAbsent(capsuleKey(capsule), k -> capsuleMesh(capsule.radius, capsule.halfLength));
        } else if (com.codewalker.bepu.demos.FlatMesh.supports(shape)) {
            mesh = flatMeshes.computeIfAbsent(com.codewalker.bepu.demos.FlatMesh.cacheKey(shape), k -> flatMesh(shape));
        } else {
            return null;
        }
        Geometry geometry = new Geometry(shape.getClass().getSimpleName(), mesh);
        geometry.setMaterial(material(color));
        geometry.setLocalScale(scale);
        return geometry;
    }

    private void sync(long key, IShape shape, RigidPose pose, ShapeView.Kind kind, int color) {
        int index = spatialIndex.indexOf(key);
        SpatialEntry entry;
        if (index < 0) {
            index = spatialIndex.put(key, 0);
            if (index >= spatialEntries.length)
                spatialEntries = java.util.Arrays.copyOf(spatialEntries, Math.max(index + 1, spatialEntries.length * 2));
            spatialEntries[index] = entry = new SpatialEntry();
        } else {
            entry = spatialEntries[index];
        }
        entry.syncFrame = syncFrame;
        Spatial spatial = entry.spatial;
        if (spatial == null || entry.shape != shape) {
            if (spatial != null)
                spatial.removeFromParent();
            Geometry geometry = createGeometry(shape, color);
            spatial = geometry != null ? geometry : new Node("unsupported");
            entry.spatial = spatial;
            entry.shape = shape;
            entry.color = color;
            bodiesNode.attachChild(spatial);
            needsInstancing = true;
        } else if (entry.color != color) {
            // Bodies are dimmed while asleep; the instanced node moves the geometry to the new material's batch.
            spatial.setMaterial(material(color));
            entry.color = color;
        }
        spatial.setLocalTranslation(pose.position.x, pose.position.y, pose.position.z);
        // jME and bepu both use standard (x, y, z, w) unit quaternions; setLocalRotation copies the values.
        spatial.setLocalRotation(rotationScratch.set(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w));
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
        ++syncFrame;
        harness.forEachShape(syncShape);
        // Drop the spatials of collidables that weren't drawn this frame. Walking down keeps the swap-from-last removal
        // from skipping entries.
        for (int i = spatialIndex.count - 1; i >= 0; --i) {
            if (spatialEntries[i].syncFrame == syncFrame)
                continue;
            spatialEntries[i].spatial.removeFromParent();
            int last = spatialIndex.count - 1;
            spatialIndex.fastRemoveAt(i);
            spatialEntries[i] = spatialEntries[last];
            spatialEntries[last] = null;
        }
        // Removed geometries leave their batches on detach; new ones join a batch here.
        if (needsInstancing) {
            bodiesNode.instance();
            needsInstancing = false;
        }
        hudTimer += tpf;
        if (hudTimer > 0.25f) {
            hudTimer = 0;
            hud.setText(String.format("%s | bodies %d (%d asleep) | active constraints %d | step %.2f ms (%d threads)%s",
                    harness.sceneTitle(), harness.bodyCount(), harness.sleepingBodyCount(), harness.constraintCount(), harness.lastStepMillis(), harness.threadCount(), harness.isPaused() ? " | PAUSED" : ""));
        }
    }
}
