package com.codewalker.bepu.demos;

import com.codewalker.bepu.physics.BodySet;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Cross-platform determinism check. Runs every demo scene for a fixed number of steps and hashes the exact bits of all
 * body poses and velocities (every simulation of the scene, awake and sleeping bodies) at regular checkpoints.
 * <ul>
 *     <li>{@code --write <file>} records the hashes as a reference (done once, on any machine).</li>
 *     <li>{@code --check <file>} (the default) recomputes them on this machine and compares them with the reference,
 *     reporting the first checkpoint where a scene diverges. Run it on every platform the game ships on: different
 *     CPUs (x86-64, ARM64), operating systems and JDK builds.</li>
 * </ul>
 * Each scene runs once per thread count in {@code --threads} (default 1 and 4); every run must match the same
 * reference, so this also checks that results don't depend on the thread count. {@code --steps} and
 * {@code --interval} (defaults 300 and 30) only apply to {@code --write}; a check uses the reference's values.
 * The exit code is 0 when everything matches, 1 on a mismatch and 2 on bad arguments or a missing reference.
 * <p>
 * Run it with {@code ./gradlew :demos:common:determinismCheck} (or {@code -PdeterminismWrite} to rewrite the reference).
 */
public final class DeterminismCheck {
    private static final String HEADER = "# BepuPhysics4J determinism reference";

    private DeterminismCheck() {
    }

    /** One scene's checkpoint hashes, in step order. */
    private record SceneHashes(String name, Map<Integer, Long> byStep) {
    }

    public static void main(String[] args) {
        String mode = "--check";
        Path file = null;
        String threadList = "1,4";
        int steps = 300;
        int interval = 30;
        try {
            for (int i = 0; i < args.length; ++i) {
                switch (args[i]) {
                    case "--write", "--check" -> {
                        mode = args[i];
                        file = Path.of(args[++i]);
                    }
                    case "--threads" -> threadList = args[++i];
                    case "--steps" -> steps = Integer.parseInt(args[++i]);
                    case "--interval" -> interval = Integer.parseInt(args[++i]);
                    default -> throw new IllegalArgumentException("unknown argument " + args[i]);
                }
            }
            if (file == null)
                throw new IllegalArgumentException("missing --check <file> or --write <file>");
            if (steps <= 0 || interval <= 0)
                throw new IllegalArgumentException("--steps and --interval must be positive");
        } catch (RuntimeException e) {
            System.err.println("DeterminismCheck: " + e.getMessage());
            System.err.println("usage: DeterminismCheck [--check <file> | --write <file>] [--threads 1,4] [--steps 300] [--interval 30]");
            System.exit(2);
            return;
        }
        List<Integer> threadCounts = new ArrayList<>();
        for (String t : threadList.split(","))
            threadCounts.add(Integer.parseInt(t.trim()));

        System.out.println("Platform: " + platform(true));

        Map<Integer, SceneHashes> reference = null;
        if (mode.equals("--check")) {
            if (!Files.isRegularFile(file)) {
                System.err.println("No reference at " + file + "; create one with --write.");
                System.exit(2);
                return;
            }
            reference = new LinkedHashMap<>();
            int[] stepsAndInterval = read(file, reference);
            steps = stepsAndInterval[0];
            interval = stepsAndInterval[1];
            System.out.println("Reference: " + file + " (" + reference.size() + " scenes, " + steps + " steps, hash every "
                    + interval + ")");
        }

        int mismatches = 0;
        Map<Integer, SceneHashes> firstRun = null;
        for (int threads : threadCounts) {
            long start = System.nanoTime();
            Map<Integer, SceneHashes> run = runAll(threads, steps, interval);
            System.out.printf("%d thread(s): %d scenes in %.1f s%n", threads, run.size(), (System.nanoTime() - start) / 1e9);
            Map<Integer, SceneHashes> expected = reference != null ? reference : firstRun;
            if (expected != null)
                mismatches += compare(expected, run, threads);
            if (firstRun == null)
                firstRun = run;
        }

        if (mode.equals("--write")) {
            if (mismatches > 0) {
                System.err.println("Not writing the reference: the thread counts disagree with each other.");
                System.exit(1);
                return;
            }
            write(file, firstRun, steps, interval);
            System.out.println("Wrote " + file);
        } else if (mismatches == 0) {
            System.out.println("DETERMINISTIC: every scene matches the reference at every checkpoint.");
        } else {
            System.out.println("NOT DETERMINISTIC: " + mismatches + " scene run(s) diverge from the reference.");
            System.exit(1);
        }
    }

    /** The JVM, operating system and CPU architecture; {@code detailed} adds the OS version and processor count. */
    private static String platform(boolean detailed) {
        return System.getProperty("java.vendor") + " " + System.getProperty("java.vm.name") + " "
                + System.getProperty("java.runtime.version") + ", " + System.getProperty("os.name") + " "
                + (detailed ? System.getProperty("os.version") + " " : "") + System.getProperty("os.arch")
                + (detailed ? ", " + Runtime.getRuntime().availableProcessors() + " processors" : "");
    }

    private static Map<Integer, SceneHashes> runAll(int threads, int steps, int interval) {
        // DemoHarness reads the thread count once, when it is created.
        System.setProperty("bepu.threads", Integer.toString(threads));
        DemoHarness harness = new DemoHarness();
        Map<Integer, SceneHashes> result = new LinkedHashMap<>();
        try {
            for (int scene = 0; scene < harness.sceneCount(); ++scene) {
                harness.loadScene(scene);
                Map<Integer, Long> byStep = new LinkedHashMap<>();
                byStep.put(0, hash(harness));
                for (int step = 1; step <= steps; ++step) {
                    harness.step();
                    if (step % interval == 0 || step == steps)
                        byStep.put(step, hash(harness));
                }
                result.put(scene, new SceneHashes(harness.scene().name(), byStep));
            }
        } finally {
            if (harness.threadDispatcher() instanceof AutoCloseable closeable) {
                try {
                    closeable.close();
                } catch (Exception ignored) {
                    // The workers are daemon threads; nothing else to clean up.
                }
            }
        }
        return result;
    }

    /** 64 bit FNV-1a over body counts, handles and the raw bits of every pose and velocity. */
    static long hash(DemoHarness harness) {
        List<Simulation> simulations = new ArrayList<>();
        simulations.add(harness.simulation());
        simulations.addAll(harness.scene().extraSimulations());
        long hash = 0xcbf29ce484222325L;
        for (Simulation simulation : simulations) {
            for (BodySet set : simulation.bodies.sets) {
                if (set == null)
                    continue;
                hash = mix(hash, set.count);
                for (int i = 0; i < set.count; ++i) {
                    RigidPose pose = set.poses[i];
                    BodyVelocity velocity = set.velocities[i];
                    hash = mix(hash, set.indexToHandle[i]);
                    hash = mix(hash, pose.position.x, pose.position.y, pose.position.z);
                    hash = mix(hash, pose.orientation.x, pose.orientation.y, pose.orientation.z);
                    hash = mix(hash, pose.orientation.w);
                    hash = mix(hash, velocity.linear.x, velocity.linear.y, velocity.linear.z);
                    hash = mix(hash, velocity.angular.x, velocity.angular.y, velocity.angular.z);
                }
            }
        }
        return hash;
    }

    private static long mix(long hash, float x, float y, float z) {
        return mix(mix(mix(hash, x), y), z);
    }

    private static long mix(long hash, float value) {
        return mix(hash, Float.floatToRawIntBits(value));
    }

    private static long mix(long hash, int value) {
        for (int shift = 0; shift < 32; shift += 8) {
            hash ^= (value >>> shift) & 0xff;
            hash *= 0x100000001b3L;
        }
        return hash;
    }

    /** Compares a run with the expected hashes; returns the number of scenes that diverge. */
    private static int compare(Map<Integer, SceneHashes> expected, Map<Integer, SceneHashes> actual, int threads) {
        int mismatches = 0;
        for (Map.Entry<Integer, SceneHashes> entry : expected.entrySet()) {
            int scene = entry.getKey();
            SceneHashes want = entry.getValue();
            SceneHashes got = actual.get(scene);
            if (got == null) {
                System.out.printf("  MISSING  scene %d (%s): not in this build%n", scene, want.name());
                ++mismatches;
                continue;
            }
            for (Map.Entry<Integer, Long> checkpoint : want.byStep().entrySet()) {
                Long value = got.byStep().get(checkpoint.getKey());
                if (value == null || value.longValue() != checkpoint.getValue()) {
                    System.out.printf("  DIVERGED scene %d (%s), %d thread(s): first difference at step %d (expected %016x, got %s)%n",
                            scene, want.name(), threads, checkpoint.getKey(), checkpoint.getValue(),
                            value == null ? "nothing" : String.format("%016x", value));
                    ++mismatches;
                    break;
                }
            }
        }
        for (int scene : actual.keySet())
            if (!expected.containsKey(scene))
                System.out.printf("  NEW      scene %d (%s): not in the reference%n", scene, actual.get(scene).name());
        return mismatches;
    }

    private static void write(Path file, Map<Integer, SceneHashes> hashes, int steps, int interval) {
        StringBuilder text = new StringBuilder();
        text.append(HEADER).append('\n');
        text.append("# Written by DeterminismCheck --write on: ").append(platform(false)).append('\n');
        text.append("# Lines: scene index, step, hash of all body poses and velocities, scene name.\n");
        text.append("steps ").append(steps).append(" interval ").append(interval).append('\n');
        for (Map.Entry<Integer, SceneHashes> entry : hashes.entrySet())
            for (Map.Entry<Integer, Long> checkpoint : entry.getValue().byStep().entrySet())
                text.append(entry.getKey()).append(' ').append(checkpoint.getKey()).append(' ')
                        .append(String.format("%016x", checkpoint.getValue())).append(' ')
                        .append(entry.getValue().name()).append('\n');
        try {
            Path parent = file.toAbsolutePath().getParent();
            if (parent != null)
                Files.createDirectories(parent);
            Files.writeString(file, text, StandardCharsets.UTF_8);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    /** Reads a reference into {@code into}; returns {steps, interval}. */
    private static int[] read(Path file, Map<Integer, SceneHashes> into) {
        int steps = -1;
        int interval = -1;
        try {
            for (String line : Files.readAllLines(file, StandardCharsets.UTF_8)) {
                line = line.strip();
                if (line.isEmpty() || line.startsWith("#"))
                    continue;
                String[] parts = line.split(" ", 4);
                if (parts[0].equals("steps")) {
                    steps = Integer.parseInt(parts[1]);
                    interval = Integer.parseInt(parts[3]);
                    continue;
                }
                int scene = Integer.parseInt(parts[0]);
                String name = parts.length > 3 ? parts[3] : "";
                into.computeIfAbsent(scene, s -> new SceneHashes(name, new LinkedHashMap<>()))
                        .byStep().put(Integer.parseInt(parts[1]), Long.parseUnsignedLong(parts[2], 16));
            }
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
        if (steps <= 0 || interval <= 0)
            throw new IllegalStateException(file + " has no 'steps N interval M' line");
        return new int[]{steps, interval};
    }
}
