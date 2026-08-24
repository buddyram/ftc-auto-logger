package com.github.buddyram.ftcautologger;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.Charset;
import java.util.UUID;

/**
 * Records an FTC autonomous routine to a JSON file: a timestamped pose per
 * control loop, plus the robot footprint and coordinate frame needed to
 * replay it or check it against another team's auto for collisions.
 *
 * Drop this file into your TeamCode module and call three methods:
 *
 * <pre>
 * public class MyAuto extends LinearOpMode {
 *     &#64;Override
 *     public void runOpMode() {
 *         AutoLogger logger = AutoLogger.start("Far side 3+0", 12345);
 *         logger.setRobotSize(17.5, 16.5);
 *
 *         waitForStart();
 *         try {
 *             while (opModeIsActive()) {
 *                 // ... drive your auto ...
 *                 Pose2d pose = drive.getPoseEstimate();
 *                 logger.logOdometry(pose.getX(), pose.getY(), pose.getHeading());
 *             }
 *         } finally {
 *             // In a finally block so a stopped OpMode still saves its run.
 *             File saved = logger.stopAndSave();
 *             telemetry.addData("Saved", saved.getName());
 *             telemetry.update();
 *         }
 *     }
 * }
 * </pre>
 *
 * <h3>Units</h3>
 * Poses are inches and radians, measured from the centre of the field, with the
 * pose being the centre of the robot's footprint. Those are Road Runner's
 * defaults. If your code works in other units, convert before logging or change
 * the frame declaration with {@link #setFrame}.
 *
 * <h3>Why it buffers</h3>
 * Samples accumulate in memory and are written once, on stop. Writing to flash
 * inside the control loop would add unpredictable milliseconds to a loop that is
 * also running your drive, and a slow loop is a worse auto.
 *
 * <h3>The identifier</h3>
 * Every run gets a UUID, written into the file and used as its filename. The
 * uploader uses it to recognize a run it has already seen, so pulling the same
 * file twice — or retrying an upload that failed halfway — cannot create a
 * duplicate auto.
 *
 * No dependencies beyond the Java standard library, so it compiles in OnBot Java
 * and Android Studio alike.
 */
public final class AutoLogger {

    /**
     * Format version written into every file.
     *
     * The library ships separately from the site that reads its output, so a
     * team can be running a season-old logger against a current backend
     * indefinitely. Stamping the version means the reader can adapt or refuse
     * knowingly, rather than misparsing a shape it no longer expects.
     */
    public static final int FORMAT_VERSION = 1;

    /** Where the Robot Controller keeps datalogs. Visible in the OnBot Java file browser. */
    public static final String DEFAULT_DIRECTORY = "/sdcard/FIRST/Datalogs";

    /**
     * Hard cap on samples held in memory. At a 50 Hz loop this is about ten
     * minutes — far longer than any auto — and it exists so a logger someone
     * forgot to stop cannot exhaust the Control Hub's heap mid-match.
     */
    private static final int MAX_SAMPLES = 30000;

    private static final int INITIAL_CAPACITY = 2048;

    private final String sourceId = UUID.randomUUID().toString();
    private final String title;
    private final int teamNumber;
    private final long startedAtWallClock = System.currentTimeMillis();
    private final long startedAtNanos = System.nanoTime();

    private String directory = DEFAULT_DIRECTORY;
    private String description = "";
    private String alliance = "red";
    private double robotWidth = 18.0;
    private double robotLength = 18.0;
    private String units = "in";
    private String angle = "rad";
    private String origin = "field-center";

    private double[] t = new double[INITIAL_CAPACITY];
    private double[] x = new double[INITIAL_CAPACITY];
    private double[] y = new double[INITIAL_CAPACITY];
    private double[] h = new double[INITIAL_CAPACITY];
    private int count = 0;

    private boolean stopped = false;
    private boolean truncated = false;

    private AutoLogger(String title, int teamNumber) {
        this.title = title == null || title.trim().isEmpty() ? "Untitled auto" : title.trim();
        this.teamNumber = teamNumber;
    }

    /** Begin recording. Call once, before waitForStart(). */
    public static AutoLogger start(String title, int teamNumber) {
        return new AutoLogger(title, teamNumber);
    }

    /** Footprint of the robot in inches, measured across and front-to-back. */
    public AutoLogger setRobotSize(double widthInches, double lengthInches) {
        this.robotWidth = widthInches;
        this.robotLength = lengthInches;
        return this;
    }

    public AutoLogger setDescription(String description) {
        this.description = description == null ? "" : description;
        return this;
    }

    /** "red" or "blue" — which side of the field this auto starts on. */
    public AutoLogger setAlliance(String alliance) {
        this.alliance = "blue".equalsIgnoreCase(alliance) ? "blue" : "red";
        return this;
    }

    /**
     * Declare the units your poses are in, if they are not the defaults.
     *
     * @param units  "in", "cm" or "m"
     * @param angle  "rad" or "deg"
     * @param origin "field-center" or "corner"
     */
    public AutoLogger setFrame(String units, String angle, String origin) {
        this.units = units;
        this.angle = angle;
        this.origin = origin;
        return this;
    }

    /** Write somewhere other than the default datalog folder. */
    public AutoLogger setDirectory(String directory) {
        this.directory = directory;
        return this;
    }

    /**
     * Record one pose, timestamped automatically from when the logger started.
     *
     * Call this once per control loop. Timing uses a monotonic clock, so a
     * system clock correction mid-match cannot produce a backwards timestamp.
     */
    public synchronized void logOdometry(double poseX, double poseY, double heading) {
        logOdometry((System.nanoTime() - startedAtNanos) / 1e9, poseX, poseY, heading);
    }

    /** Record one pose at an explicit time, in seconds since the auto began. */
    public synchronized void logOdometry(double seconds, double poseX, double poseY, double heading) {
        if (stopped) return;

        if (count >= MAX_SAMPLES) {
            truncated = true;
            return;
        }
        if (count == t.length) grow();

        t[count] = seconds;
        x[count] = poseX;
        y[count] = poseY;
        h[count] = heading;
        count++;
    }

    private void grow() {
        int capacity = Math.min(t.length * 2, MAX_SAMPLES);
        t = copyOf(t, capacity);
        x = copyOf(x, capacity);
        y = copyOf(y, capacity);
        h = copyOf(h, capacity);
    }

    private static double[] copyOf(double[] source, int length) {
        double[] out = new double[length];
        System.arraycopy(source, 0, out, 0, Math.min(source.length, length));
        return out;
    }

    /** How many poses have been recorded so far. Handy for telemetry. */
    public synchronized int sampleCount() {
        return count;
    }

    /** The identifier this run will be uploaded under. */
    public String sourceId() {
        return sourceId;
    }

    /**
     * Stop recording and write the file.
     *
     * Safe to call more than once and safe to call from a finally block; the
     * second call returns the same file rather than writing again.
     *
     * @return the file written, or null if nothing was recorded or the write failed
     */
    public synchronized File stopAndSave() {
        if (stopped) return existingFile();
        stopped = true;

        if (count == 0) return null;

        File folder = new File(directory);
        if (!folder.exists() && !folder.mkdirs()) return null;

        File target = existingFile();
        // Write to a temporary name and rename into place, so a crash or a
        // stopped OpMode mid-write cannot leave a half-written file that looks
        // uploadable.
        File temporary = new File(folder, sourceId + ".json.tmp");

        Writer writer = null;
        try {
            writer = new OutputStreamWriter(new FileOutputStream(temporary), Charset.forName("UTF-8"));
            writeJson(writer);
            writer.flush();
        } catch (IOException failed) {
            closeQuietly(writer);
            //noinspection ResultOfMethodCallIgnored
            temporary.delete();
            return null;
        } finally {
            closeQuietly(writer);
        }

        return temporary.renameTo(target) ? target : null;
    }

    private File existingFile() {
        return new File(directory, sourceId + ".json");
    }

    private static void closeQuietly(Writer writer) {
        if (writer == null) return;
        try {
            writer.close();
        } catch (IOException ignored) {
            // Nothing useful to do; the caller already has its result.
        }
    }

    /**
     * Serialized by hand rather than with a JSON library: it keeps this file
     * dependency-free so it can be pasted into OnBot Java, and the shape is
     * fixed and small enough that a library would earn nothing.
     */
    private void writeJson(Writer writer) throws IOException {
        writer.write("{\"formatVersion\":");
        writer.write(Integer.toString(FORMAT_VERSION));
        writer.write(",");
        writeString(writer, "sourceId", sourceId);
        writer.write(",");
        writeString(writer, "title", title);
        writer.write(",");
        writeString(writer, "description", description);
        writer.write(",\"teamNumber\":");
        writer.write(Integer.toString(teamNumber));
        writer.write(",");
        writeString(writer, "alliance", alliance);
        writer.write(",\"recordedAt\":");
        writer.write(Long.toString(startedAtWallClock));
        writer.write(",\"truncated\":");
        writer.write(Boolean.toString(truncated));

        writer.write(",\"robot\":{\"width\":");
        writer.write(number(robotWidth));
        writer.write(",\"length\":");
        writer.write(number(robotLength));
        writer.write("}");

        writer.write(",\"frame\":{");
        writeString(writer, "units", units);
        writer.write(",");
        writeString(writer, "angle", angle);
        writer.write(",");
        writeString(writer, "origin", origin);
        writer.write("}");

        // Parallel arrays rather than a list of objects: the same numbers in a
        // quarter of the bytes, which matters on a flash-backed device.
        writer.write(",\"log\":{");
        writeArray(writer, "t", t);
        writer.write(",");
        writeArray(writer, "x", x);
        writer.write(",");
        writeArray(writer, "y", y);
        writer.write(",");
        writeArray(writer, "h", h);
        writer.write("}}");
    }

    private void writeArray(Writer writer, String name, double[] values) throws IOException {
        writer.write("\"");
        writer.write(name);
        writer.write("\":[");
        for (int i = 0; i < count; i++) {
            if (i > 0) writer.write(",");
            writer.write(number(values[i]));
        }
        writer.write("]");
    }

    /** Fixed precision: thousandths of an inch is far finer than any odometry. */
    private static String number(double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) return "0";
        return String.format(java.util.Locale.US, "%.5f", value);
    }

    private static void writeString(Writer writer, String name, String value) throws IOException {
        writer.write("\"");
        writer.write(name);
        writer.write("\":\"");
        writer.write(escape(value));
        writer.write("\"");
    }

    private static String escape(String value) {
        StringBuilder out = new StringBuilder(value.length() + 8);
        for (int i = 0; i < value.length(); i++) {
            char c = value.charAt(i);
            switch (c) {
                case '"':
                    out.append("\\\"");
                    break;
                case '\\':
                    out.append("\\\\");
                    break;
                case '\n':
                    out.append("\\n");
                    break;
                case '\r':
                    out.append("\\r");
                    break;
                case '\t':
                    out.append("\\t");
                    break;
                default:
                    if (c < 0x20) {
                        out.append(String.format(java.util.Locale.US, "\\u%04x", (int) c));
                    } else {
                        out.append(c);
                    }
            }
        }
        return out.toString();
    }
}
