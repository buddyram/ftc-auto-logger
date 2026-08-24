# ftc-auto-logger

Records an FTC autonomous routine to a JSON file: a timestamped pose per control
loop, plus the robot footprint and coordinate frame needed to replay it or check
it against another team's auto for collisions.

One class, no dependencies beyond the Java standard library — so it compiles in
OnBot Java and Android Studio alike.

## Install

### Android Studio (Gradle)

Add JitPack to your repositories, in `build.dependencies.gradle`:

```gradle
repositories {
    maven { url 'https://jitpack.io' }
}

dependencies {
    implementation 'com.github.buddyram:ftc-auto-logger:v1.0.0'
}
```

### OnBot Java

Create a new file called `AutoLogger.java`, paste in
[the source](src/main/java/com/github/buddyram/ftcautologger/AutoLogger.java),
and change the first line to:

```java
package org.firstinspires.ftc.teamcode;
```

OnBot Java requires classes to live in the `teamcode` package, which is why the
package line differs from the Gradle version.

## Use

```java
AutoLogger logger = AutoLogger.start("Far side 3+0", 12345);
logger.setRobotSize(17.5, 16.5).setAlliance("blue");

waitForStart();
try {
    while (opModeIsActive()) {
        // ... drive ...
        Pose2d pose = drive.getPoseEstimate();
        logger.logOdometry(pose.getX(), pose.getY(), pose.getHeading());
    }
} finally {
    File saved = logger.stopAndSave();   // in a finally block, so a stopped
    telemetry.addData("Saved", saved);   // OpMode still keeps its run
    telemetry.update();
}
```

Call `logOdometry` once per control loop. Samples buffer in memory and are
written once, on stop — writing to flash inside the loop would add
unpredictable milliseconds to the same loop that is running your drive, and a
slow loop is a worse auto.

`stopAndSave` is idempotent and safe to call from a `finally` block, which is
exactly where a stopped OpMode needs it.

## Units

Inches and radians, field-centre origin, with the pose at the centre of the
robot's footprint. Those are Road Runner's defaults, so most teams pass their
pose straight through. If yours differ, declare it:

```java
logger.setFrame("cm", "deg", "corner");
```

Getting this wrong is the most common mistake, and the symptom is not subtle:
degrees read as radians make the robot appear to vibrate, because every value
wraps modulo a full turn and sub-degree odometry noise becomes tens of degrees.

## Getting the file off the robot

Files land in `/sdcard/FIRST/Datalogs/<uuid>.json`, the folder the OnBot Java
file browser shows.

**No tools:** connect to the Control Hub's Program & Manage network, open
`192.168.43.1:8080` in Chrome, and download the file from the OnBot Java file
browser.

**With adb:**

```
adb connect 192.168.43.1:5555
adb pull /sdcard/FIRST/Datalogs/ ./logs
```

The Control Hub accepts wireless adb on port 5555 by default — no `adb tcpip`
step, unlike an RC phone.

Note that the Control Hub *is* the access point, so while your laptop is on its
network you have no internet. Pull the files at the field, upload once you are
back on a normal connection.

## The identifier

Every run gets a UUID, written into the file and used as its filename. Uploaders
key on it, so pulling the same file twice — or retrying an upload that failed
halfway — cannot create a duplicate. Start a new logger per run and this happens
by itself.

## File format

```jsonc
{
  "formatVersion": 1,
  "sourceId": "9f8c…",          // UUID for this run
  "title": "Far side 3+0",
  "teamNumber": 12345,
  "alliance": "blue",
  "recordedAt": 1756000000000,  // wall clock, epoch ms
  "truncated": false,           // true if the sample cap was hit
  "robot": { "width": 17.5, "length": 16.5 },
  "frame": { "units": "in", "angle": "rad", "origin": "field-center" },
  "log": {
    "t": [0, 0.02, …],          // seconds since the logger started
    "x": [-36.0, …],
    "y": [-60.0, …],
    "h": [1.5708, …]
  }
}
```

Poses are parallel arrays rather than a list of objects: the same numbers in
roughly a quarter of the bytes, which matters on a flash-backed device.

`formatVersion` is stamped so a reader can adapt to an older logger, or refuse
it knowingly, instead of misparsing a shape it no longer expects.

## Licence

MIT.
