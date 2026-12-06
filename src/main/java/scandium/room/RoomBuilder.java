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
package scandium.room;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.function.BooleanSupplier;

import scandium.PointCloud;
import scandium.recon.Mat4;

/**
 * Builds a room model from a recorded sweep: tracks the camera by colour alignment
 * ({@link RgbOdometry}) against keyframes, closes loops where the sweep returns to a place it has
 * seen ({@link PoseGraph}), fuses all frames into a {@link TsdfVolume}, extracts the surface and
 * levels it so the floor is horizontal (Z up, floor at height 0).
 */
public final class RoomBuilder {

    public record Params(double voxelMm, double nearMm, double farMm, float minObservations) {
        public static Params defaults() {
            return new Params(10, 450, 4000, 3);
        }
    }

    public interface Progress {
        void update(String stage, double fraction);
    }

    /**
     * finalPose: last camera relative to the first (row-major 4x4, mm), for diagnostics;
     * loopsClosed: accepted loop-closure matches; closureCorrection: how far the loop correction
     * moved the last keyframe (degrees, mm).
     */
    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    public record Result(PointCloud cloud, int frames, int notTracked, double pathMm, double seconds,
                         long volumeBytes, double[] finalPose, int keyframes, int loopsClosed,
                         double correctionDeg, double correctionMm, TsdfVolume volume, Levelling levelling,
                         float minObservations) {

        /** A coloured triangle mesh of the surface, levelled like the point cloud. */
        public PointCloud mesh() {
            return levelling.apply(volume.extractMesh(minObservations));
        }
    }

    public static final class CancelledException extends RuntimeException {
        public CancelledException() {
            super("cancelled");
        }
    }

    /** A new keyframe is taken when the view has turned or moved this much from the current one. */
    private static final double KEYFRAME_DEG = 5;
    private static final double KEYFRAME_MM = 80;
    /** Loop-closure candidates: keyframes looking in similar directions from nearby places. */
    private static final double LOOP_MAX_DEG = 20;
    private static final double LOOP_MAX_MM = 400;
    /** Skip keyframes this close in the sequence: they are linked by tracking already. */
    private static final int LOOP_MIN_GAP = 4;
    /** Candidates tried per keyframe (the closest ones). */
    private static final int LOOP_TRIES = 3;
    /**
     * Share of pixels that must match after a loop alignment. Views of the same place from a
     * somewhat different position match less well than consecutive frames (measured 0.64-0.76 for
     * true matches against 0.9+ frame to frame); the forward/backward check guards against wrong ones.
     */
    private static final double LOOP_MIN_INLIERS = 0.6;

    private RoomBuilder() {
    }

    private record Keyframe(int frame, RgbOdometry.Frame data) {
    }

    /**
     * Four passes: (1) track frame to frame, keeping every few degrees a keyframe; (2) find loop
     * closures, i.e. keyframes that see the same place at different times, and align them directly;
     * (3) adjust all keyframe poses so tracking and loop closures agree (pose graph), which removes
     * the drift that frame-to-frame tracking accumulates; (4) fuse every frame with its corrected pose.
     *
     * <p>Tracking directly against keyframes was tried and rejected: colour alignment has a weakly
     * determined direction (a small tilt looks almost like a small slide), and over the larger
     * distance to a keyframe the result started to depend on the starting guess and ran away.
     */
    public static Result build(RoomRecording rec, Params p, Progress progress, BooleanSupplier cancelled) {
        long t0 = System.nanoTime();
        int n = rec.size();
        RgbOdometry odo = new RgbOdometry(p.nearMm(), p.farMm());
        Frames und = new Frames(rec);

        // ---- 1) frame-to-frame tracking; every few degrees a frame becomes a keyframe
        PoseGraph graph = new PoseGraph();
        List<Keyframe> keyframes = new ArrayList<>();
        int[] kfOf = new int[n];            // keyframe each frame belongs to
        double[][] rel = new double[n][];   // frame -> its keyframe
        double[] pose = Mat4.identity();    // tracked pose of the current frame
        double[] step = Mat4.identity();    // last frame-to-frame motion (guess for the next)
        int lost = 0;
        double path = 0;
        RgbOdometry.Frame prevFrame = null;
        CompletableFuture<RgbOdometry.Frame> next = prepareAsync(odo, und, 0);
        for (int i = 0; i < n; i++) {
            checkCancel(cancelled);
            RgbOdometry.Frame cur = next.join();
            if (i + 1 < n) {
                next = prepareAsync(odo, und, i + 1);
            }
            if (i == 0) {
                keyframes.add(new Keyframe(0, cur));
                graph.add(pose);
                rel[0] = Mat4.identity();
                prevFrame = cur;
                continue;
            }
            RgbOdometry.Motion m = odo.track(cur, prevFrame, step);
            if (m.ok()) {
                step = m.currentToPrevious();
            } else {
                lost++; // keep moving as before; usually only a frame or two is blurred
            }
            pose = Mat4.mul(pose, step);
            path += Math.sqrt(step[3] * step[3] + step[7] * step[7] + step[11] * step[11]);
            prevFrame = cur;
            int k = keyframes.size() - 1;
            double[] r = Mat4.mul(Mat4.inverseRigid(graph.pose(k)), pose);
            double moved = Math.sqrt(r[3] * r[3] + r[7] * r[7] + r[11] * r[11]);
            if (Math.toDegrees(Mat4.angle(r)) > KEYFRAME_DEG || moved > KEYFRAME_MM) {
                int id = graph.add(pose);
                graph.addEdge(k, id, r, 1);
                keyframes.add(new Keyframe(i, cur));
                k = id;
                r = Mat4.identity();
            }
            kfOf[i] = k;
            rel[i] = r;
            if (i % 20 == 0) {
                progress.update(String.format("Tracking frame %d of %d (%d keyframes)", i + 1, n, keyframes.size()),
                        0.6 * i / n);
            }
        }
        double[] lastKfBefore = graph.pose(graph.size() - 1).clone();

        // ---- 2) loop closures
        progress.update("Looking for places seen twice", 0.62);
        int loops = 0;
        for (int b = LOOP_MIN_GAP; b < keyframes.size(); b++) {
            checkCancel(cancelled);
            // the few closest earlier keyframes (by view direction and position) are tried
            List<double[]> cands = new ArrayList<>(); // {score, a}
            for (int a = 0; a + LOOP_MIN_GAP <= b; a++) {
                double[] g = Mat4.mul(Mat4.inverseRigid(graph.pose(a)), graph.pose(b));
                double deg = Math.toDegrees(Mat4.angle(g));
                double dist = Math.sqrt(g[3] * g[3] + g[7] * g[7] + g[11] * g[11]);
                if (deg <= LOOP_MAX_DEG && dist <= LOOP_MAX_MM) {
                    cands.add(new double[]{deg / LOOP_MAX_DEG + dist / LOOP_MAX_MM, a});
                }
            }
            cands.sort(java.util.Comparator.comparingDouble(c -> c[0]));
            int accepted = 0;
            for (int c = 0; c < Math.min(LOOP_TRIES, cands.size()) && accepted < 2; c++) {
                int a = (int) cands.get(c)[1];
                double[] guess = Mat4.mul(Mat4.inverseRigid(graph.pose(a)), graph.pose(b)); // b -> a
                double[] z = verifiedMatch(odo, keyframes.get(b).data(), keyframes.get(a).data(), guess);
                if (z != null) {
                    graph.addEdge(a, b, z, 1);
                    loops++;
                    accepted++;
                }
            }
            if (b % 5 == 0) {
                progress.update(String.format("Looking for places seen twice: keyframe %d of %d, %d found",
                        b, keyframes.size(), loops), 0.6 + 0.06 * b / keyframes.size());
            }
        }

        // ---- 3) pose graph
        double corrDeg = 0;
        double corrMm = 0;
        if (loops > 0) {
            progress.update("Closing " + loops + " loops", 0.66);
            graph.optimize(20);
            double[] d = Mat4.mul(Mat4.inverseRigid(lastKfBefore), graph.pose(graph.size() - 1));
            corrDeg = Math.toDegrees(Mat4.angle(d));
            corrMm = Math.sqrt(d[3] * d[3] + d[7] * d[7] + d[11] * d[11]);
        }

        // ---- 4) fusion with the corrected poses
        TsdfVolume vol = new TsdfVolume(p.voxelMm());
        for (int i = 0; i < n; i++) {
            checkCancel(cancelled);
            pose = Mat4.mul(graph.pose(kfOf[i]), rel[i]);
            KinectCalibration c = rec.camera();
            vol.integrate(und.depth(i), und.rgb(i), rec.width, rec.height, c.fx(), c.fy(), c.cx(), c.cy(), pose,
                    p.nearMm(), p.farMm());
            if (i % 20 == 0) {
                progress.update(String.format("Fusing frame %d of %d (%d MB volume)", i + 1, n, vol.bytes() >> 20),
                        0.68 + 0.24 * i / n);
            }
        }
        progress.update("Extracting the surface", 0.93);
        PointCloud cloud = vol.extract(p.minObservations());
        progress.update("Levelling the floor", 0.97);
        Levelling lev = levelling(cloud, rec.upAtStart());
        cloud = lev.apply(cloud);
        return new Result(cloud, n, lost, path, (System.nanoTime() - t0) / 1e9, vol.bytes(), pose,
                keyframes.size(), loops, corrDeg, corrMm, vol, lev, p.minObservations());
    }

    /**
     * Aligns two keyframes from a rough guess and accepts the result only if it is trustworthy:
     * most pixels must match, and aligning the other way round must give the same motion.
     */
    private static double[] verifiedMatch(RgbOdometry odo, RgbOdometry.Frame from, RgbOdometry.Frame to,
                                          double[] guess) {
        RgbOdometry.Motion ab = odo.track(from, to, guess);
        if (!ab.ok() || ab.inliers() < LOOP_MIN_INLIERS || ab.pixels() < 3000) {
            return null;
        }
        RgbOdometry.Motion ba = odo.track(to, from, Mat4.inverseRigid(ab.currentToPrevious()));
        if (!ba.ok() || ba.inliers() < LOOP_MIN_INLIERS) {
            return null;
        }
        double[] loop = Mat4.mul(ab.currentToPrevious(), ba.currentToPrevious()); // should be identity
        double mm = Math.sqrt(loop[3] * loop[3] + loop[7] * loop[7] + loop[11] * loop[11]);
        return Math.toDegrees(Mat4.angle(loop)) < 0.5 && mm < 10 ? ab.currentToPrevious() : null;
    }

    private static void checkCancel(BooleanSupplier cancelled) {
        if (cancelled.getAsBoolean()) {
            throw new CancelledException();
        }
    }

    /** Frames of a recording with lens distortion removed (if the camera model has any). */
    private static final class Frames {
        final RoomRecording rec;
        private final Undistorter u;

        Frames(RoomRecording rec) {
            this.rec = rec;
            KinectCalibration c = rec.camera();
            u = c.hasDistortion() ? new Undistorter(c, rec.width, rec.height) : null;
        }

        short[] depth(int i) {
            return u == null ? rec.depth(i) : u.depth(rec.depth(i));
        }

        byte[] rgb(int i) {
            return u == null ? rec.rgb(i) : u.rgb(rec.rgb(i));
        }
    }

    private static CompletableFuture<RgbOdometry.Frame> prepareAsync(RgbOdometry odo, Frames und, int i) {
        KinectCalibration c = und.rec.camera();
        return CompletableFuture.supplyAsync(() -> odo.prepare(und.rgb(i), und.depth(i), und.rec.width, und.rec.height,
                c.fx(), c.fy(), c.cx(), c.cy()));
    }

    /**
     * The levelling of a room model: rotation so that up is +Z and the start view direction is +Y,
     * then a shift so the floor is at Z = 0. Applied to the point cloud and, later, to the mesh.
     */
    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    public record Levelling(double[] right, double[] forward, double[] up, double floorZ) {

        PointCloud apply(PointCloud c) {
            float[] xyz = new float[3 * c.count];
            float[] nn = c.normals == null ? null : new float[3 * c.count];
            for (int i = 0; i < c.count; i++) {
                for (int k = 0; k < 3; k++) {
                    double[] axis = k == 0 ? right : k == 1 ? forward : up;
                    xyz[3 * i + k] = (float) (c.xyz[3 * i] * axis[0] + c.xyz[3 * i + 1] * axis[1]
                            + c.xyz[3 * i + 2] * axis[2] - (k == 2 ? floorZ : 0));
                    if (nn != null) {
                        nn[3 * i + k] = (float) (c.normals[3 * i] * axis[0] + c.normals[3 * i + 1] * axis[1]
                                + c.normals[3 * i + 2] * axis[2]);
                    }
                }
            }
            return c.triangles.length > 0 ? PointCloud.mesh(xyz, c.rgb, nn, c.count, c.triangles)
                    : PointCloud.of(xyz, c.rgb, nn, c.count);
        }
    }

    /**
     * Finds the levelling for a surface (points with normals). Up comes from the accelerometer if
     * known (else the camera's -y), refined by averaging the normals of nearly horizontal surfaces
     * (floor, table tops), which are plentiful in rooms; the floor is the 1st percentile of height.
     */
    static Levelling levelling(PointCloud c, double[] upGuess) {
        double[] up = upGuess != null ? upGuess.clone() : new double[]{0, -1, 0};
        float[] nrm = c.normals;
        for (int it = 0; it < 4; it++) {
            double sx = 0;
            double sy = 0;
            double sz = 0;
            double cosLimit = it == 0 ? 0.9 : 0.97;
            for (int i = 0; i < c.count; i++) {
                double d = nrm[3 * i] * up[0] + nrm[3 * i + 1] * up[1] + nrm[3 * i + 2] * up[2];
                if (d > cosLimit) {
                    sx += nrm[3 * i];
                    sy += nrm[3 * i + 1];
                    sz += nrm[3 * i + 2];
                }
            }
            double l = Math.sqrt(sx * sx + sy * sy + sz * sz);
            if (l < 1e-9) {
                break;
            }
            up = new double[]{sx / l, sy / l, sz / l};
        }
        double[] fwd = {0, 0, 1};
        double d = fwd[0] * up[0] + fwd[1] * up[1] + fwd[2] * up[2];
        fwd = new double[]{fwd[0] - d * up[0], fwd[1] - d * up[1], fwd[2] - d * up[2]};
        double fl = Math.sqrt(fwd[0] * fwd[0] + fwd[1] * fwd[1] + fwd[2] * fwd[2]);
        fwd = new double[]{fwd[0] / fl, fwd[1] / fl, fwd[2] / fl};
        double[] right = {fwd[1] * up[2] - fwd[2] * up[1], fwd[2] * up[0] - fwd[0] * up[2],
                fwd[0] * up[1] - fwd[1] * up[0]};
        double floor = 0;
        if (c.count > 0) {
            float[] h = new float[c.count];
            for (int i = 0; i < c.count; i++) {
                h[i] = (float) (c.xyz[3 * i] * up[0] + c.xyz[3 * i + 1] * up[1] + c.xyz[3 * i + 2] * up[2]);
            }
            java.util.Arrays.sort(h);
            floor = h[(int) (h.length * 0.01)];
        }
        return new Levelling(right, fwd, up, floor);
    }
}
