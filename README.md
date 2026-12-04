# BepuPhysics4J

A Java port of [bepuphysics2](https://github.com/bepu/bepuphysics2), the C# rigid body physics library: bodies and
statics, every bepu shape (sphere, capsule, box, cylinder, convex hull, triangle, compound, big compound, mesh), all
convex and nonconvex contact types, all 30 joint, limit, servo and motor constraints, substepping, sleeping islands,
continuous collision detection, ray and sweep queries, and multithreaded timesteps.

The port follows bepu's arithmetic closely: pair tests, sweeps, tree builds and broad phase refinement are checked
against bepu's own output (most cases bit for bit), and a multithreaded step gives exactly the same result as a single
threaded one. Java 21 or newer, no dependencies.

`PORTING_STATUS.md` records what is ported, how the port differs from bepu and why.

## Versions

BepuPhysics4J has its own version numbers, independent of bepu's: 0.x releases may still change the Java API, and 1.0.0
will mark it stable. The current release, 0.2.0 (cross-platform determinism; custom constraint type processors and
pair testers now implement `createWorkerCopy()`), ports bepuphysics2
[`2.5.0-beta.33`](https://github.com/bepu/bepuphysics2/tree/29ed466870534c413aba9eeccd813cf15d135d0b)
(commit `29ed4668`, 2026-10-10); the reference data in the tests comes from that revision.

## Features

**Bodies and simulation**
- Dynamic, kinematic and static bodies, with handles, body references and per-body/per-static data
  (`CollidableProperty`, used for collision filters, friction and so on)
- Substepping solver with configurable velocity iterations, constraint batching and a fallback batch
- Pose integration with all three angular integration modes
- Sleeping islands with automatic and forced sleep, and waking by body, constraint or region
- Callbacks to filter pairs (including individual children of compounds and meshes), set contact materials and apply
  gravity and damping

**Shapes**
- Convex: sphere, capsule, box, cylinder, convex hull (built from points) and triangle
- Compound, big compound (with its own tree, for many children) and triangle mesh (static or dynamic, with mesh
  inertia helpers); `CompoundBuilder` computes a compound's inertia and center of mass
- Mesh and tree serialization in bepu's byte format, so a mesh saved by either library loads in the other without
  rebuilding its tree

**Collision detection**
- Broad phase with two bounding volume trees (active and static), incrementally refined each step
- All 21 convex pair tests, plus compound and mesh pairs with contact reduction and smoothing across mesh triangle edges
- Continuous collision detection (swept tests against fast bodies), per body
- Queries: ray casts and shape sweeps against the simulation, bounding box queries against the broad phase, and
  standalone pair tests (`CollisionBatcher`)

**Constraints**
- Contact constraints for 1 to 4 contacts (convex) and nonconvex manifolds
- All 30 of bepu's joints, limits, servos and motors: ball socket, hinge, angular hinge, swivel hinge, weld, distance
  and center distance servos/limits, linear axis servo/motor/limit, point on line, angular servo/motor, angular axis
  motor and gear motor, swing and twist limits/servos/motors, one body linear/angular servos and motors, and area and
  volume constraints
- Springs, servos and motors configured with bepu's `SpringSettings`, `ServoSettings` and `MotorSettings`

**Multithreading**
- `Simulation.timestep(dt, dispatcher)` runs bounding box updates, overlap finding, the narrow phase (expensive mesh
  and compound pairs are split across threads), the solver and integration on a thread pool (`ThreadDispatcher`)
- Results are bit for bit identical to a single threaded step, whatever the thread count

**Fidelity**
- Pair tests, sweeps, hull construction, tree builds and refinement, and serialized meshes are checked against bepu's
  own output by the test suite (most bit for bit); deliberate differences are recorded in `PORTING_STATUS.md`

## Using it

Releases are built by [JitPack](https://jitpack.io/#codewalkerdan/BepuPhysics4J) from the git tags:

```groovy
repositories {
    mavenCentral()
    maven { url 'https://jitpack.io' }
}

dependencies {
    implementation 'com.github.codewalkerdan:BepuPhysics4J:v0.2.0'
}
```

Maven: add the `https://jitpack.io` repository and the dependency `com.github.codewalkerdan` / `BepuPhysics4J` /
`v0.2.0`. JitPack builds a tag the first time someone requests it (`jitpack.yml` builds only the library, with
JDK 21), so the very first download can take a few minutes. To use a local build instead, run
`./gradlew :bepuphysics:publishToMavenLocal` and depend on `com.codewalker:bepuphysics4j:0.2.0-SNAPSHOT` with
`mavenLocal()`.

```java
Simulation simulation = Simulation.create(narrowPhaseCallbacks, poseIntegratorCallbacks, new SolveDescription(8, 1));
simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(100, 1, 100))));
BodyHandle box = simulation.bodies.add(BodyDescription.createConvexDynamic(
        new RigidPose(new Vector3(0, 5, 0)), 1, simulation.shapes, new Box(1, 1, 1)));

try (ThreadDispatcher dispatcher = new ThreadDispatcher(8)) {
    for (int i = 0; i < 180; ++i)
        simulation.timestep(1 / 60f, dispatcher);   // or simulation.timestep(1 / 60f) on one thread
}
RigidPose pose = simulation.bodies.getBodyReference(box).getPose();
```

As in bepu, the callbacks decide which pairs collide, set contact materials and apply gravity and damping
(`INarrowPhaseCallbacks`, `IPoseIntegratorCallbacks`; `demos/common`'s `DemoCallbacks` are ready-made examples). With a
dispatcher they are called from several threads at once, so they must be thread safe. More threads are not always
faster: start at the physical core count or below and measure.

## Demos

```
./gradlew :demos:lwjgl:run      # or :demos:jme:run, :demos:libgdx:run
```

Scenes (Tab/Shift+Tab to switch), mostly ports of bepu's demos: pyramids, a mixed pile, a plank tower, joints, mesh
terrain, ragdolls, continuous collision detection, vehicles, a colosseum, a planet with custom gravity, per body
gravity, compounds, rope stability, substepping, a chain fountain, rope twist, friction, bounciness, block chains, a
ragdoll tube, cloth, deformable newts, dancers (cloth dresses and plump weld-grid suits), ray casting, sweeps,
collision queries, contact events, collision tracking, solver contact enumeration, tanks and a character controller.

WASD/QE move the camera, right mouse drag looks, left click shoots, Space pauses, N steps and R restarts. Scenes
with their own keys list them in the HUD: in the vehicle and tank scenes WASD drive, Shift boosts, Space or B brakes
(the tank also aims with the camera, zooms with Shift and fires with left click); in the character scene WASD walk,
Shift sprints and Space jumps; C switches those scenes between control and a free camera. The ray casting scene
uses 1/2/3 to pick the ray pattern and G/H to rotate or reset it; some scenes use Z/X to change their setup.
`-Dbepu.threads=<n>` sets the thread count (default min(8, processors)). For timings without
rendering, run `com.codewalker.bepu.demos.HeadlessBenchmark` from `demos:common`.

## Cross-platform determinism

Steps are meant to give bit identical results on every CPU, operating system and JVM (Java 21+), at any thread count,
which is what deterministic lockstep multiplayer needs. To check a platform, run

```
./gradlew :demos:common:determinismCheck      # -PdeterminismThreads=1,4,8 to pick the thread counts
```

It runs every demo scene for 300 steps and compares hashes of all body poses and velocities with
`demos/common/determinism-reference.txt`, printing the first step where a scene diverges. It passes on x86-64 (AMD and
Intel, JDK 21, 25 and 27), ARM64 (Raspberry Pi 4, JDK 21) and GraalVM 21, both as a JVM and as a native image (the
library uses no reflection, so native-image needs no configuration for it); Android is not tested yet.
Run it on each platform the game ships on. In your own game code, anything that feeds the simulation must be deterministic as well: use
`StrictMath` instead of `Math` for sin, cos, atan2, pow, log and the like, seeded `java.util.Random`, no wall clock time,
and the same calls in the same order on every peer. There is no snapshot of a whole simulation yet, so rollback
netcode or late joining needs that built first or a replay of all inputs; see `PORTING_STATUS.md`, decision 29.

## Building

```
./gradlew build                 # library, demos and the library's tests
./gradlew :bepuphysics:test     # tests only
```

`tools/bepu-reference` is a small .NET program that runs bepu itself to produce the reference data the tests compare
against.

## Releasing (maintainers)

The `bepuphysics` module publishes `com.codewalker:bepuphysics4j` with sources, javadoc, signatures and checksums.
Keys and tokens are read from Gradle properties (`~/.gradle/gradle.properties` or `ORG_GRADLE_PROJECT_<name>`
environment variables), never from the repository.

- Signing: `signingKey` (ASCII armored private key) and `signingPassword`, or `-PuseGpgCmd` with
  `signing.gnupg.keyName` to sign through the local gpg agent. Release builds refuse to publish unsigned.
- `./gradlew -PreleaseVersion=0.1.0 :bepuphysics:centralBundle` stages the release into
  `bepuphysics/build/staging-deploy`, checks it against Maven Central's requirements (sources and javadoc jars, POM
  metadata, signatures, checksums) and zips it to `bepuphysics/build/central/bepuphysics4j-0.1.0-bundle.zip`, which can
  be uploaded at https://central.sonatype.com/publishing.
- `./gradlew -PreleaseVersion=0.1.0 :bepuphysics:publishToCentralPortal` uploads the bundle through the Portal API with
  `centralPortalToken` (base64 of a Portal user token's `username:password`). The deployment then waits in the Portal
  for a manual "Publish"; `-PcentralPublishingType=AUTOMATIC` releases it as soon as it validates. Releases to Maven
  Central are permanent.
- Maven Central only accepts a group id whose namespace is verified for the publishing account (`com.codewalker` needs
  the `codewalker.com` domain; `io.github.codewalkerdan` can be verified through GitHub). Change `group` in
  `build.gradle` if needed.
- GitHub Packages: with `gpr.user`/`gpr.key` (or `GITHUB_ACTOR`/`GITHUB_TOKEN`) set,
  `./gradlew -PreleaseVersion=0.1.0 :bepuphysics:publishMavenPublicationToGithubPackagesRepository`.

## License

Apache License 2.0 (`LICENSE`), like bepuphysics2 (© Bepu Entertainment LLC); see `NOTICE`. This is an independent
port and is not affiliated with the bepuphysics2 project.
