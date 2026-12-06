/*
 * Scandium Scanner - 3D scanning on Linux with the Revopoint MINI and the Kinect for Xbox 360
 * Copyright (C) 2026 Henrik Wetterström
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If not,
 * see <https://www.gnu.org/licenses/>.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
package scandium.recon;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Deque;
import java.util.List;
import java.util.function.BooleanSupplier;

import scandium.CameraModel;
import scandium.DepthFrame;
import scandium.PointCloud;

/**
 * Builds a 360° point cloud from depth frames of an object on a turntable.
 *
 * <ol>
 *   <li>Registration: each frame is aligned (point-to-plane ICP) to a model made of the previous
 *       {@code window} aligned frames, starting from a constant-velocity prediction. Aligning to a
 *       model rather than only the previous frame keeps drift low.</li>
 *   <li>Axis: every pose is a rotation about the turntable axis; its direction and a point on it are
 *       estimated from all poses. It is used to crop to a cylinder and find the table surface.</li>
 *   <li>Fusion: full-resolution points of all frames are averaged on a voxel grid; voxels seen in
 *       fewer than {@code minObservations} frames are dropped as noise.</li>
 * </ol>
 * The result is expressed in the first frame's camera coordinates (mm).
 */
public final class TurntableReconstructor {

    public record Params(double nearMm, double farMm, int registrationStep, int window, double voxelMm,
                         double cropRadiusMm, boolean cutTable, int minObservations, boolean selfCalibrate) {
        public static Params defaults(double near, double far) {
            return new Params(near, far, 2, 20, 0, 0, true, 3, false); // voxel and crop radius 0 = automatic
        }
    }

    /**
     * @param method        "table dots" or "surface ICP"
     * @param focalFactor   x/y correction found from the dots (fx' = fx / factor); 1 for ICP
     * @param camera        camera model the cloud was built with (corrected focal length)
     * @param revolutionFrame frame where the view repeats frame 0 (one full turn), or -1
     * @param framesUsed    frames merged into the model
     * @param baseZ         height (table frame) where the object meets the table
     *
     * The cloud is in table coordinates: Z up along the turntable axis, origin on the axis.
     */
    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    public record Result(PointCloud cloud, double[] axisDir, double[] axisPoint, double totalDegrees,
                         int frames, int failedFrames, double meanRms, List<double[]> poses,
                         String method, double focalFactor, CameraModel camera, int revolutionFrame,
                         int framesUsed, String details, double baseZ) {
    }

    public interface Progress {
        void update(String stage, double fraction);
    }

    public static final class CancelledException extends RuntimeException {
        private static final long serialVersionUID = 1L;

		public CancelledException() {
            super("cancelled");
        }
    }

    private TurntableReconstructor() {
    }

    /**
     * Uses the table dots when enough are found (best), otherwise surface ICP.
     *
     * @param times capture time of each frame in seconds (enables constant-speed angles), or null
     */
    public static Result reconstruct(List<DepthFrame> frames, double[] times, CameraModel cam, Params p,
                                     Progress progress, BooleanSupplier cancelled) {
        if (frames.size() < 2) {
            throw new IllegalArgumentException("Need at least 2 frames, got " + frames.size());
        }
        DotTurntable.Solution sol = DotTurntable.solve(frames, times, cam, p.nearMm(), p.farMm(), progress);
        checkCancel(cancelled);
        if (sol != null && sol.tracks() >= 5) {
            return reconstructWithDots(frames, times, cam, p, sol, progress, cancelled);
        }
        return reconstructIcp(frames, cam, p, progress, cancelled);
    }

    private static Result reconstructWithDots(List<DepthFrame> frames, double[] times, CameraModel cam, Params p,
                                              DotTurntable.Solution sol, Progress progress,
                                              BooleanSupplier cancelled) {
        var corrected = new CameraModel();
        corrected.scale = cam.scale;
        corrected.cx = cam.cx;
        corrected.cy = cam.cy;
        corrected.fx = cam.fx / sol.focalFactor();
        corrected.fy = cam.fy / sol.focalFactor();
        corrected.offset = cam.offset;
        if (sol.camera() != null) {
            corrected = sol.camera();
        }
        double[] axis = sol.axis();
        double[] center = sol.center();
        String calib = "";
        if (p.selfCalibrate() && sol.revolutionFrame() > 0 && times != null) {
            SelfCalibration.Result sc = SelfCalibration.calibrate(frames, sol.theta(), sol.revolutionFrame(),
                    corrected, axis, center, p.nearMm(), p.farMm(), progress);
            checkCancel(cancelled);
            if (sc.costAfter() < sc.costBefore()) {
                corrected = sc.camera();
                axis = sc.axis();
                center = sc.center();
                calib = "; " + sc.summary();
            }
        }
        // One turn: frames up to the full turn. Several turns (needs timing): every frame up to a
        // quarter turn past the last detected full turn; the voxel grid averages the repeated views.
        int used = sol.revolutionFrame() > 0 ? sol.revolutionFrame() : frames.size();
        if (times != null && sol.turns() >= 1) {
            int lastRev = sol.revolutions()[sol.turns() - 1];
            double period = (times[lastRev] - times[0]) / sol.turns();
            double limit = times[lastRev] + 0.25 * period;
            used = 0;
            while (used < frames.size() && times[used] <= limit) {
                used++;
            }
        }
        List<double[]> poses = new ArrayList<>();
        // Voxel size: 0 = automatic. More turns give more measurements per spot, so a finer grid
        // still averages enough of them (0.2 mm for one turn, down to 0.1 mm from four turns).
        double voxel = p.voxelMm() > 0 ? p.voxelMm()
                : Math.max(0.1, 0.2 / Math.sqrt(Math.max(1, sol.turns())));
        for (int k = 0; k < used; k++) {
            poses.add(axisPose(axis, center, sol.theta()[k]));
        }
        VoxelAccumulator vox = fuseParallel(frames, used, corrected, p, poses, voxel, progress, cancelled);
        progress.update("Cleaning up", 0.97);
        double crop = p.cropRadiusMm() > 0 ? p.cropRadiusMm() : sol.tableRadius();
        // the axis centre lies in the table plane, so height 0 is the table surface
        PointCloud cloud = TableFrame.toTableFrame(vox.toCloud(p.minObservations(), axis, center, crop,
                p.cutTable() ? 1.0 : Double.NaN), axis, center);
        double total = Math.toDegrees(Math.abs(sol.theta()[frames.size() - 1]));
        String details = String.format(java.util.Locale.ROOT,
                "%d dot tracks, circle fit %.3f mm, table plane fit %.3f mm, focal length %.1f px "
                        + "(was %.1f), %s, angles from %s",
                sol.tracks(), sol.circleRms(), sol.planeRms(), corrected.fx, cam.fx,
                sol.turns() > 1 ? sol.turns() + " full turns (at frames " + java.util.Arrays.toString(sol.revolutions())
                        + "), all averaged on a " + String.format(java.util.Locale.ROOT, "%.2f", voxel) + " mm grid"
                : sol.revolutionFrame() > 0 ? "full turn at frame " + sol.revolutionFrame()
                        : "no full turn detected (record at least one complete revolution)",
                times != null ? "constant table speed" : "dot tracking")
                + (sol.calibration().isEmpty() ? "" : "; " + sol.calibration()) + calib;
        progress.update("Done", 1.0);
        return new Result(cloud, axis, center, total, frames.size(), 0, sol.circleRms(), poses,
                "table dots", sol.focalFactor(), corrected, sol.revolutionFrame(), used, details,
                p.cutTable() ? 1.0 : minZ(cloud));
    }

    private static Result reconstructIcp(List<DepthFrame> frames, CameraModel cam, Params p,
                                         Progress progress, BooleanSupplier cancelled) {
        // ---- 1. registration
        List<double[]> poses = new ArrayList<>();
        poses.add(Mat4.identity());
        Deque<ScanCloud> window = new ArrayDeque<>();
        window.add(ScanCloud.fromDepth(frames.get(0), cam, p.nearMm(), p.farMm(), p.registrationStep()));
        DotMap dots = new DotMap();
        dots.addAll(DotDetector.detect(frames.get(0), cam, p.nearMm(), p.farMm()), DOT_MERGE_MM);
        double rmsSum = 0;
        int rmsCount = 0;
        int failed = 0;
        for (int k = 1; k < frames.size(); k++) {
            checkCancel(cancelled);
            progress.update("Aligning frame " + k + " of " + (frames.size() - 1), 0.8 * k / frames.size());
            ScanCloud src = ScanCloud.fromDepth(frames.get(k), cam, p.nearMm(), p.farMm(), p.registrationStep());
            ScanCloud model = concat(window);
            SpatialHash index = new SpatialHash(model.p, model.count, (float) ICP_START_MM);
            double[] prev = poses.get(k - 1);
            // Predict with the average step over recent frames: consecutive depth maps are not evenly
            // spaced in time (some pairs are nearly simultaneous), so the last single step is a poor guess.
            int back = Math.min(VELOCITY_FRAMES, k - 1);
            double[] velocity = back == 0 ? Mat4.identity()
                    : Mat4.fraction(Mat4.mul(Mat4.inverseRigid(poses.get(k - 1 - back)), prev), 1.0 / back);
            double[] init = Mat4.mul(prev, velocity);
            float[] frameDots = DotDetector.detect(frames.get(k), cam, p.nearMm(), p.farMm());
            double dotWeight = Math.max(50, src.count * 0.02);
            Icp.Result r = src.count < 200 ? null
                    : Icp.align(src, model, index, init, 40, ICP_START_MM, 0.5, frameDots, dots, dotWeight, DOT_MATCH_MM);
            if (Boolean.getBoolean("scandium.debug")) {
                System.out.printf("k=%d src=%d dots=%d/%d %s init-angle=%.2f%n", k, src.count, frameDots.length / 3,
                        dots.size(), r == null ? "null" : String.format("rms=%.3f ov=%.2f it=%d matched=%d angle=%.2f",
                                r.rms(), r.overlap(), r.iterations(), r.dotMatches(),
                                Math.toDegrees(Mat4.angle(r.transform()))),
                        Math.toDegrees(Mat4.angle(init)));
            }
            double[] pose;
            if (r == null || r.overlap() < 0.3 || Double.isNaN(r.rms())) {
                pose = init; // keep turning at the previous speed; this frame is not added to the model
                failed++;
            } else {
                pose = r.transform();
                rmsSum += r.rms();
                rmsCount++;
                dots.addAll(transformPoints(frameDots, pose), DOT_MERGE_MM);
                window.addLast(src.transformed(pose));
                while (window.size() > p.window()) {
                    window.removeFirst();
                }
            }
            poses.add(pose);
        }

        // ---- 2. turntable axis
        double[][] axis = estimateAxis(poses);
        double[] dir = axis[0];
        double[] point = axis[1];
        double total = 0;
        for (int k = 1; k < poses.size(); k++) {
            double[] step = Mat4.mul(Mat4.inverseRigid(poses.get(k - 1)), poses.get(k));
            double[] ax = Mat4.axis(step);
            double sgn = Math.signum(ax[0] * dir[0] + ax[1] * dir[1] + ax[2] * dir[2]);
            total += sgn * Math.toDegrees(Mat4.angle(step));
        }

        // ---- 3. fusion
        VoxelAccumulator vox = new VoxelAccumulator(p.voxelMm() > 0 ? p.voxelMm() : 0.2);
        for (int k = 0; k < frames.size(); k++) {
            checkCancel(cancelled);
            progress.update("Merging frame " + (k + 1) + " of " + frames.size(), 0.8 + 0.18 * k / frames.size());
            ScanCloud c = ScanCloud.fromDepth(frames.get(k), cam, p.nearMm(), p.farMm(), 1).transformed(poses.get(k));
            vox.add(c, k);
        }
        progress.update("Cleaning up", 0.98);
        PointCloud cloud = TableFrame.toTableFrame(vox.toCloud(p.minObservations(), dir, point,
                p.cropRadiusMm() > 0 ? p.cropRadiusMm() : 60, p.cutTable() ? AUTO_CUT : Double.NaN), dir, point);
        progress.update("Done", 1.0);
        String details = String.format(java.util.Locale.ROOT,
                "Too few table dots found, aligned on the object's surface instead (%d of %d frames failed). "
                        + "Results are less reliable; make sure the dotted table is in view.", failed, frames.size());
        return new Result(cloud, dir, point, total, frames.size(), failed,
                rmsCount == 0 ? Double.NaN : rmsSum / rmsCount, poses, "surface ICP", 1.0, cam, -1,
                frames.size(), details, minZ(cloud));
    }

    /** Marker value for {@code toCloud}: estimate the table height. */
    static final double AUTO_CUT = Double.NEGATIVE_INFINITY;

    /** Dots closer than this (mm) are the same physical dot. */
    private static final double DOT_MERGE_MM = 2.0;
    /** Search radius (mm) when matching a frame's dots to the map during ICP. */
    private static final double DOT_MATCH_MM = 5.0;
    /** Initial ICP correspondence distance (mm); also the neighbour-grid cell size. */
    private static final double ICP_START_MM = 4.0;
    /** Number of recent steps averaged for the motion prediction. */
    private static final int VELOCITY_FRAMES = 8;

    private static float[] transformPoints(float[] pts, double[] m) {
        var o = new float[pts.length];
        for (int i = 0; i + 2 < pts.length; i += 3) {
            double x = pts[i];
            double y = pts[i + 1];
            double z = pts[i + 2];
            o[i] = (float) (m[0] * x + m[1] * y + m[2] * z + m[3]);
            o[i + 1] = (float) (m[4] * x + m[5] * y + m[6] * z + m[7]);
            o[i + 2] = (float) (m[8] * x + m[9] * y + m[10] * z + m[11]);
        }
        return o;
    }

    /** Number of independent voxel groups merged in parallel (a power of two up to 256). */
    private static final int SHARDS = 256;

    /**
     * Merges the frames on all cores, with exactly the same result as merging them one by one:
     * <ol>
     *   <li>every frame is turned into posed points in parallel, and each point's voxel is assigned to
     *       one of {@value #SHARDS} groups by a hash of its voxel key;</li>
     *   <li>the points are scattered into their groups (each frame writes to precomputed slots, so no
     *       locking), keeping frame order within every group;</li>
     *   <li>each group is accumulated by its own thread with its own small hash table; a voxel belongs
     *       to exactly one group, so the groups are simply concatenated.</li>
     * </ol>
     */
    static VoxelAccumulator fuseParallel(List<DepthFrame> frames, int used, CameraModel cam, Params p,
                                         List<double[]> poses, double voxel, Progress progress,
                                         BooleanSupplier cancelled) {
        var clouds = new ScanCloud[used];
        var keys = new long[used][];
        var shardOf = new byte[used][];
        var perShard = new int[used][SHARDS];
        java.util.concurrent.atomic.AtomicInteger done = new java.util.concurrent.atomic.AtomicInteger();
        java.util.stream.IntStream.range(0, used).parallel().forEach(k -> {
            if (cancelled.getAsBoolean()) {
                return;
            }
            ScanCloud c = ScanCloud.fromDepth(frames.get(k), cam, p.nearMm(), p.farMm(), 1).transformed(poses.get(k));
            var ks = new long[c.count];
            var sh = new byte[c.count];
            var cnt = perShard[k];
            for (int i = 0; i < c.count; i++) {
                long key = VoxelAccumulator.keyOf(c.p[3 * i], c.p[3 * i + 1], c.p[3 * i + 2], voxel);
                int s = shard(key);
                ks[i] = key;
                sh[i] = (byte) s;
                cnt[s]++;
            }
            clouds[k] = c;
            keys[k] = ks;
            shardOf[k] = sh;
            int d = done.incrementAndGet();
            if (d % 25 == 0) {
                progress.update("Preparing frame " + d + " of " + used, 0.4 + 0.35 * d / used);
            }
        });
        checkCancel(cancelled);
        // slot ranges: group s holds frame 0's points, then frame 1's, … (frame order within each group)
        var start = new int[used][SHARDS];
        var refs = new long[SHARDS][];
        for (int s = 0; s < SHARDS; s++) {
            int run = 0;
            for (int k = 0; k < used; k++) {
                start[k][s] = run;
                run += perShard[k][s];
            }
            refs[s] = new long[run];
        }
        java.util.stream.IntStream.range(0, used).parallel().forEach(k -> {
            int[] pos = start[k].clone();
            byte[] sh = shardOf[k];
            for (int i = 0; i < sh.length; i++) {
                int s = sh[i] & 0xff;
                refs[s][pos[s]++] = ((long) k << 32) | i;
            }
        });
        progress.update("Merging " + used + " frames on " + Runtime.getRuntime().availableProcessors() + " cores", 0.8);
        VoxelAccumulator[] parts = new VoxelAccumulator[SHARDS];
        java.util.stream.IntStream.range(0, SHARDS).parallel().forEach(s -> {
            long[] r = refs[s];
            VoxelAccumulator a = new VoxelAccumulator(voxel, Math.max(1024, r.length / 8));
            for (long ref : r) {
                int k = (int) (ref >>> 32);
                int i = (int) ref;
                ScanCloud c = clouds[k];
                a.addPoint(keys[k][i], c.p[3 * i], c.p[3 * i + 1], c.p[3 * i + 2],
                        c.n[3 * i], c.n[3 * i + 1], c.n[3 * i + 2], k);
            }
            parts[s] = a;
        });
        checkCancel(cancelled);
        return VoxelAccumulator.concat(parts, voxel);
    }

    /** Group of a voxel key; a different multiplier than the hash table inside each group uses. */
    private static int shard(long key) {
        return (int) ((key * 0xC2B2AE3D27D4EB4FL) >>> 56) & (SHARDS - 1);
    }

    /** Rotation by -theta about the axis through center (maps frame coordinates to frame 0). */
    static double[] axisPose(double[] a, double[] c, double theta) {
        double[] r = Mat4.axisAngle(a[0], a[1], a[2], -theta);
        r[3] = c[0] - (r[0] * c[0] + r[1] * c[1] + r[2] * c[2]);
        r[7] = c[1] - (r[4] * c[0] + r[5] * c[1] + r[6] * c[2]);
        r[11] = c[2] - (r[8] * c[0] + r[9] * c[1] + r[10] * c[2]);
        return r;
    }

    private static double minZ(PointCloud c) {
        double m = Double.MAX_VALUE;
        for (int i = 0; i < c.count; i++) {
            m = Math.min(m, c.xyz[3 * i + 2]);
        }
        return c.count == 0 ? 0 : m;
    }

    private static void checkCancel(BooleanSupplier cancelled) {
        if (cancelled.getAsBoolean()) {
            throw new CancelledException();
        }
    }

    private static ScanCloud concat(Deque<ScanCloud> clouds) {
        int n = 0;
        for (ScanCloud c : clouds) {
            n += c.count;
        }
        var p = new float[n * 3];
        var nn = new float[n * 3];
        int o = 0;
        for (ScanCloud c : clouds) {
            System.arraycopy(c.p, 0, p, o * 3, c.count * 3);
            System.arraycopy(c.n, 0, nn, o * 3, c.count * 3);
            o += c.count;
        }
        return new ScanCloud(p, nn, n);
    }

    /**
     * Each pose rotates about the turntable axis. Direction: angle-weighted mean of the step rotation
     * axes, oriented "up" (camera y points down). Point: least squares of (I - R) c = t over all poses,
     * using only the component of t perpendicular to the axis, plus c·a = 0 to fix it along the axis.
     */
    static double[][] estimateAxis(List<double[]> poses) {
        var acc = new double[3];
        for (int k = 1; k < poses.size(); k++) {
            double[] step = Mat4.mul(Mat4.inverseRigid(poses.get(k - 1)), poses.get(k));
            double ang = Mat4.angle(step);
            double[] ax = Mat4.axis(step);
            double s = ax[1] > 0 ? -1 : 1; // up = -y in camera coordinates
            for (int i = 0; i < 3; i++) {
                acc[i] += s * ax[i] * ang;
            }
        }
        double len = Math.sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
        double[] a = len < 1e-12 ? new double[]{0, -1, 0} : new double[]{acc[0] / len, acc[1] / len, acc[2] / len};

        var ata = new double[9];
        var atb = new double[3];
        for (double[] m : poses) {
            if (Mat4.angle(m) < Math.toRadians(5)) {
                continue; // nearly identity: (I-R) is ill-conditioned
            }
            double[] t = {m[3], m[7], m[11]};
            double ta = t[0] * a[0] + t[1] * a[1] + t[2] * a[2];
            double[] tp = {t[0] - ta * a[0], t[1] - ta * a[1], t[2] - ta * a[2]};
            double[] im = {1 - m[0], -m[1], -m[2], -m[4], 1 - m[5], -m[6], -m[8], -m[9], 1 - m[10]};
            addNormal(ata, atb, im, tp);
        }
        double[] row = {a[0] * 10, a[1] * 10, a[2] * 10};
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                ata[r * 3 + c] += row[r] * row[c];
            }
        }
        double[] c = Mat4.solve(ata, atb, 3);
        if (c == null) {
            c = new double[3];
        }
        return new double[][]{a, c};
    }

    private static void addNormal(double[] ata, double[] atb, double[] m, double[] b) {
        for (int r = 0; r < 3; r++) {
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    ata[i * 3 + j] += m[r * 3 + i] * m[r * 3 + j];
                }
                atb[i] += m[r * 3 + i] * b[r];
            }
        }
    }

    /** Sparse voxel grid accumulating position and normal sums and the number of frames that saw each voxel. */
    static final class VoxelAccumulator {
        private final double size;
        private long[] keys = new long[1 << 16];
        private int[] slotIndex = new int[1 << 16];
        private int mask = (1 << 16) - 1;
        private int used;
        private float[] sum = new float[3 * 4096];
        private float[] nsum = new float[3 * 4096];
        private int[] count = new int[4096];
        private int[] frames = new int[4096];
        private int[] lastFrame = new int[4096];
        private int n;
        private static final long EMPTY = Long.MIN_VALUE;

        VoxelAccumulator(double size) {
            this.size = size;
            Arrays.fill(keys, EMPTY);
        }

        /** With room for about {@code expected} voxels, so the table rarely has to grow. */
        VoxelAccumulator(double size, int expected) {
            this.size = size;
            int cap = Integer.highestOneBit(Math.max(16, expected * 2 - 1)) << 1;
            keys = new long[cap];
            slotIndex = new int[cap];
            mask = cap - 1;
            Arrays.fill(keys, EMPTY);
            int vox = Math.max(16, expected);
            sum = new float[3 * vox];
            nsum = new float[3 * vox];
            count = new int[vox];
            frames = new int[vox];
            lastFrame = new int[vox];
        }

        /** Packs the voxel coordinates of a point into one key (21 bits per axis). */
        static long keyOf(float x, float y, float z, double size) {
            return (((long) (int) Math.floor(x / size) & 0x1fffff) << 42)
                    | (((long) (int) Math.floor(y / size) & 0x1fffff) << 21)
                    | ((long) (int) Math.floor(z / size) & 0x1fffff);
        }

        void add(ScanCloud c, int frame) {
            for (int i = 0; i < c.count; i++) {
                addPoint(keyOf(c.p[3 * i], c.p[3 * i + 1], c.p[3 * i + 2], size), c.p[3 * i], c.p[3 * i + 1],
                        c.p[3 * i + 2], c.n[3 * i], c.n[3 * i + 1], c.n[3 * i + 2], frame);
            }
        }

        /** Adds one point; points of one frame must arrive together, frames in increasing order. */
        void addPoint(long key, float x, float y, float z, float nx, float ny, float nz, int frame) {
            int v = indexFor(key);
            sum[3 * v] += x;
            sum[3 * v + 1] += y;
            sum[3 * v + 2] += z;
            nsum[3 * v] += nx;
            nsum[3 * v + 1] += ny;
            nsum[3 * v + 2] += nz;
            count[v]++;
            if (lastFrame[v] != frame + 1) {
                lastFrame[v] = frame + 1;
                frames[v]++;
            }
        }

        /** Voxels of several accumulators with disjoint voxels, one after the other (for toCloud). */
        static VoxelAccumulator concat(VoxelAccumulator[] parts, double size) {
            int total = 0;
            for (VoxelAccumulator a : parts) {
                total += a.n;
            }
            var out = new VoxelAccumulator(size, 16);
            out.sum = new float[3 * Math.max(1, total)];
            out.nsum = new float[3 * Math.max(1, total)];
            out.count = new int[Math.max(1, total)];
            out.frames = new int[Math.max(1, total)];
            out.lastFrame = new int[Math.max(1, total)];
            int o = 0;
            for (VoxelAccumulator a : parts) {
                System.arraycopy(a.sum, 0, out.sum, 3 * o, 3 * a.n);
                System.arraycopy(a.nsum, 0, out.nsum, 3 * o, 3 * a.n);
                System.arraycopy(a.count, 0, out.count, o, a.n);
                System.arraycopy(a.frames, 0, out.frames, o, a.n);
                o += a.n;
            }
            out.n = total;
            return out;
        }

        private int indexFor(long key) {
            int s = (int) ((key * 0x9E3779B97F4A7C15L) >>> 40) & mask;
            while (true) {
                long k = keys[s];
                if (k == key) {
                    return slotIndex[s];
                }
                if (k == EMPTY) {
                    break;
                }
                s = (s + 1) & mask;
            }
            if (n == count.length) {
                int cap = count.length * 2;
                sum = Arrays.copyOf(sum, cap * 3);
                nsum = Arrays.copyOf(nsum, cap * 3);
                count = Arrays.copyOf(count, cap);
                frames = Arrays.copyOf(frames, cap);
                lastFrame = Arrays.copyOf(lastFrame, cap);
            }
            keys[s] = key;
            slotIndex[s] = n;
            used++;
            int idx = n++;
            if (used * 2 > keys.length) {
                rehash();
            }
            return idx;
        }

        private void rehash() {
            long[] ok = keys;
            int[] oi = slotIndex;
            keys = new long[ok.length * 2];
            slotIndex = new int[ok.length * 2];
            mask = keys.length - 1;
            Arrays.fill(keys, EMPTY);
            for (int i = 0; i < ok.length; i++) {
                if (ok[i] == EMPTY) {
                    continue;
                }
                int s = (int) ((ok[i] * 0x9E3779B97F4A7C15L) >>> 40) & mask;
                while (keys[s] != EMPTY) {
                    s = (s + 1) & mask;
                }
                keys[s] = ok[i];
                slotIndex[s] = oi[i];
            }
        }

        /**
         * @param cutHeight drop points lower than this along the axis (mm from c); NaN = keep all,
         *                  {@link #AUTO_CUT} = estimate the table height from upward-facing points
         */
        PointCloud toCloud(int minObs, double[] a, double[] c, double cropRadius, double cutHeight) {
            var xyz = new float[n * 3];
            var nor = new float[n * 3];
            var height = new double[n];
            var keep = new boolean[n];
            int kept = 0;
            for (int v = 0; v < n; v++) {
                if (frames[v] < minObs) {
                    continue;
                }
                double x = sum[3 * v] / count[v];
                double y = sum[3 * v + 1] / count[v];
                double z = sum[3 * v + 2] / count[v];
                double dx = x - c[0];
                double dy = y - c[1];
                double dz = z - c[2];
                double h = dx * a[0] + dy * a[1] + dz * a[2];
                double rx = dx - h * a[0];
                double ry = dy - h * a[1];
                double rz = dz - h * a[2];
                if (cropRadius > 0 && rx * rx + ry * ry + rz * rz > cropRadius * cropRadius) {
                    continue;
                }
                double nx = nsum[3 * v];
                double ny = nsum[3 * v + 1];
                double nz = nsum[3 * v + 2];
                double nl = Math.sqrt(nx * nx + ny * ny + nz * nz);
                if (nl < 1e-9) {
                    continue;
                }
                xyz[3 * v] = (float) x;
                xyz[3 * v + 1] = (float) y;
                xyz[3 * v + 2] = (float) z;
                nor[3 * v] = (float) (nx / nl);
                nor[3 * v + 1] = (float) (ny / nl);
                nor[3 * v + 2] = (float) (nz / nl);
                height[v] = h;
                keep[v] = true;
                kept++;
            }
            double cut = Double.NEGATIVE_INFINITY;
            if (cutHeight == AUTO_CUT && kept > 0) {
                cut = tableHeight(nor, height, keep, a) + 1.0;
            } else if (!Double.isNaN(cutHeight)) {
                cut = cutHeight;
            }
            var ox = new float[kept * 3];
            var on = new float[kept * 3];
            var rgb = new int[kept];
            int o = 0;
            for (int v = 0; v < n; v++) {
                if (!keep[v] || height[v] < cut) {
                    continue;
                }
                System.arraycopy(xyz, 3 * v, ox, 3 * o, 3);
                System.arraycopy(nor, 3 * v, on, 3 * o, 3);
                // simple headlight shading for display
                double lambert = Math.abs(-nor[3 * v + 2] * 0.8 - nor[3 * v + 1] * 0.3 - nor[3 * v] * 0.2);
                int g = (int) Math.round(60 + 190 * Math.min(1, lambert));
                rgb[o] = (g << 16) | (g << 8) | g;
                o++;
            }
            return PointCloud.of(Arrays.copyOf(ox, o * 3), Arrays.copyOf(rgb, o), Arrays.copyOf(on, o * 3), o);
        }

        /**
         * Height of the table: the lowest substantial layer of upward-facing points. Up-facing
         * heights are sorted and the 2nd percentile taken, which ignores a few stray points below.
         */
        private double tableHeight(float[] nor, double[] height, boolean[] keep, double[] a) {
            var hs = new double[height.length];
            int m = 0;
            for (int v = 0; v < height.length; v++) {
                if (!keep[v]) {
                    continue;
                }
                double up = nor[3 * v] * a[0] + nor[3 * v + 1] * a[1] + nor[3 * v + 2] * a[2];
                if (up > 0.9) {
                    hs[m++] = height[v];
                }
            }
            if (m < 100) {
                return Double.NEGATIVE_INFINITY;
            }
            Arrays.sort(hs, 0, m);
            return hs[(int) (m * 0.02)];
        }
    }
}
