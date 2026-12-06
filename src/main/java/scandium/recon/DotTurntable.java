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

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

import scandium.CameraModel;
import scandium.DepthFrame;

/**
 * Recovers turntable motion from the marker dots, and self-calibrates the focal length.
 *
 * <p>Each white dot moves on a circle in the table plane. Dots are tracked between consecutive
 * frames; then, for a range of focal-length factors k (camera x and y scaled by k, i.e.
 * fx' = fx / k), the table plane is fitted with RANSAC and circles with a shared centre are fitted
 * to the tracks. The k giving the roundest circles is the focal-length correction: a wrong focal
 * length squashes circles into ellipses. The shared centre and plane normal give the turntable axis,
 * and each frame's rotation follows from how far its dots moved around that centre.
 *
 * <p>Some consecutive depth maps are captured almost simultaneously, so steps alternate between
 * near zero and about twice the average; that is real and handled naturally. Frames without
 * trackable dots get the local average step. If a frame later in the recording matches the first
 * one (same view again), angles are rescaled so that frame is exactly 360°.
 */
public final class DotTurntable {

    /**
     * @param camera intrinsics refined from the dots (focal lengths, principal point, depth offset),
     *               or null when no refinement was possible (no timing or no full turn)
     */
    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    public record Solution(double focalFactor, double[] axis, double[] center, double[] theta,
                           int revolutionFrame, double circleRms, double planeRms, int tracks,
                           int observations, double tableRadius, CameraModel camera, String calibration,
                           int[] revolutions) {
        /** Number of complete turns found (each frame index in {@code revolutions} repeats frame 0). */
        public int turns() {
            return revolutions == null ? 0 : revolutions.length;
        }

        /** Rotation about the axis that maps frame f into frame 0 coordinates (corrected camera). */
        public double[] pose(int f) {
            double[] r = Mat4.axisAngle(axis[0], axis[1], axis[2], -theta[f]);
            // translate so the rotation is about the axis through center: x' = R (x - c) + c
            double[] c = center;
            r[3] = c[0] - (r[0] * c[0] + r[1] * c[1] + r[2] * c[2]);
            r[7] = c[1] - (r[4] * c[0] + r[5] * c[1] + r[6] * c[2]);
            r[11] = c[2] - (r[8] * c[0] + r[9] * c[1] + r[10] * c[2]);
            return r;
        }
    }

    /** Minimum observations per track to take part in the circle fit. */
    private static final int MIN_TRACK = 8;
    /** Max distance (mm) for linking a dot to one in the previous frame. */
    private static final double LINK_MM = 3.0;
    /** Max frame gap for linking. */
    private static final int LINK_GAP = 3;
    /** RANSAC inlier distance (mm) from the table plane. */
    private static final double PLANE_MM = 0.7;

    private DotTurntable() {
    }

    /**
     * Returns null if there are too few dots to work with.
     *
     * @param times capture time of each frame in seconds, or null. With times, the rotation angle is
     *              taken as constant turntable speed × time, which is smoother than the per-frame dot
     *              estimates; the dots then only supply the axis, direction and (without a detected
     *              full turn) the speed.
     */
    public static Solution solve(List<DepthFrame> frames, double[] times, CameraModel cam, double near,
                                 double far, TurntableReconstructor.Progress progress) {
        int nf = frames.size();
        // ---- detect (base camera) and track
        var obs = new ArrayList<double[]>(); // {frame, x, y, z, mean(u·raw), mean(u), mean(raw), mean(v·raw), mean(v)}
        var perFrame = new ArrayList<int[]>();
        // detection is independent per frame: run it on all cores, then collect in frame order
        var detected = new float[nf][];
        List<List<double[]>> moments = new ArrayList<>(java.util.Collections.nCopies(nf, null));
        java.util.concurrent.atomic.AtomicInteger doneFrames = new java.util.concurrent.atomic.AtomicInteger();
        java.util.stream.IntStream.range(0, nf).parallel().forEach(f -> {
            var mom = new ArrayList<double[]>();
            detected[f] = DotDetector.detect(frames.get(f), cam, near, far, mom);
            moments.set(f, mom);
            int dn = doneFrames.incrementAndGet();
            if (progress != null && dn % 25 == 0) {
                progress.update("Finding table dots: " + dn + " of " + nf + " frames", 0.25 * dn / nf);
            }
        });
        for (int f = 0; f < nf; f++) {
            List<double[]> mom = moments.get(f);
            float[] d = detected[f];
            var ids = new int[d.length / 3];
            for (int i = 0; i < ids.length; i++) {
                ids[i] = obs.size();
                double[] m = mom.get(i);
                obs.add(new double[]{f, d[3 * i], d[3 * i + 1], d[3 * i + 2], m[0], m[1], m[2], m[3], m[4]});
            }
            perFrame.add(ids);
        }
        int n = obs.size();
        var track = new int[n];
        Arrays.fill(track, -1);
        int tracks = 0;
        for (int f = 1; f < nf; f++) {
            for (int j : perFrame.get(f)) {
                double[] o = obs.get(j);
                int bestI = -1;
                double best = LINK_MM;
                for (int g = Math.max(0, f - LINK_GAP); g < f && bestI < 0; g++) {
                    // prefer the most recent frame: search newest first
                    int fg = f - 1 - (g - Math.max(0, f - LINK_GAP));
                    for (int i : perFrame.get(fg)) {
                        double dd = dist(obs.get(i), o);
                        if (dd < best) {
                            best = dd;
                            bestI = i;
                        }
                    }
                }
                if (bestI >= 0) {
                    if (track[bestI] < 0) {
                        track[bestI] = tracks++;
                    }
                    track[j] = track[bestI];
                }
            }
        }
        if (n < 30 || tracks < 3) {
            return null;
        }

        // ---- focal factor search
        if (progress != null) {
            progress.update("Calibrating focal length from dot circles", 0.3);
        }
        double bestK = 1;
        Fit bestFit = null;
        // a calibrated camera is trusted as is; otherwise search the focal factor that makes tracks round
        double kMin = cam.calibrated ? 1.0 : 0.5;
        double kMax = cam.calibrated ? 1.0 : 1.6001;
        for (double k = kMin; k <= kMax; k += 0.02) {
            Fit fit = fit(obs, track, tracks, k);
            if (fit != null && (bestFit == null || fit.circleRms < bestFit.circleRms)) {
                bestFit = fit;
                bestK = k;
            }
        }
        if (bestFit == null) {
            return null;
        }
        // parabolic refinement around the best grid value
        Fit lo = fit(obs, track, tracks, bestK - 0.02);
        Fit hi = fit(obs, track, tracks, bestK + 0.02);
        if (!cam.calibrated && lo != null && hi != null) {
            double denom = lo.circleRms - 2 * bestFit.circleRms + hi.circleRms;
            if (denom > 1e-12) {
                double off = 0.5 * (lo.circleRms - hi.circleRms) / denom;
                double k2 = bestK + Math.clamp(off, -1.0, 1.0) * 0.02;
                Fit f2 = fit(obs, track, tracks, k2);
                if (f2 != null && f2.circleRms <= bestFit.circleRms) {
                    bestFit = f2;
                    bestK = k2;
                }
            }
        }
        Fit fit = bestFit;

        // ---- per-frame angle steps from tracks
        var step = new double[nf];
        var stepCount = new int[nf];
        var lastObs = new int[tracks];
        Arrays.fill(lastObs, -1);
        for (int i = 0; i < n; i++) { // obs are in frame order
            int t = track[i];
            if (t < 0 || !fit.used[i]) {
                continue;
            }
            int prev = lastObs[t];
            lastObs[t] = i;
            if (prev < 0) {
                continue;
            }
            int f0 = (int) obs.get(prev)[0];
            int f1 = (int) obs.get(i)[0];
            if (f1 != f0 + 1) {
                continue;
            }
            double d = wrap(fit.phi[i] - fit.phi[prev]);
            step[f1] += d;
            stepCount[f1]++;
        }
        var fill = new double[nf];
        for (int f = 1; f < nf; f++) {
            if (stepCount[f] > 0) {
                fill[f] = step[f] / stepCount[f];
            } else {
                double s = 0;
                int c = 0;
                for (int g = Math.max(1, f - 10); g <= Math.min(nf - 1, f + 10); g++) {
                    if (stepCount[g] > 0) {
                        s += step[g] / stepCount[g];
                        c++;
                    }
                }
                fill[f] = c > 0 ? s / c : 0;
            }
        }
        var theta = new double[nf];
        for (int f = 1; f < nf; f++) {
            theta[f] = theta[f - 1] + fill[f];
        }

        // ---- loop closure: frame that looks like frame 0 again
        if (progress != null) {
            progress.update("Looking for the full turn", 0.35);
        }
        int rev = findRevolution(frames, theta);
        var revolutions = rev > 0 ? new int[]{rev} : new int[0];
        if (times != null) {
            double[] t = pairStartTimes(times);
            double omega = 0;
            if (rev > 0 && t[rev] > t[0]) {
                // Several turns: pin the angle to k·360° at every frame that repeats frame 0, linear in
                // time between them, so small speed changes do not add up over the turns.
                if (progress != null) {
                    progress.update("Looking for further full turns", 0.36);
                }
                revolutions = findLaterRevolutions(frames, t, rev);
                double sign = Math.signum(theta[rev]);
                int last = revolutions[revolutions.length - 1];
                double avg = sign * 2 * Math.PI * revolutions.length / (t[last] - t[0]);
                for (int f = 0; f < nf; f++) {
                    double tf = t[f];
                    if (tf >= t[last]) {
                        theta[f] = sign * 2 * Math.PI * revolutions.length + avg * (tf - t[last]);
                        continue;
                    }
                    double prevT = t[0];
                    double prevA = 0;
                    for (int k = 0; k < revolutions.length; k++) {
                        double kt = t[revolutions[k]];
                        double ka = sign * 2 * Math.PI * (k + 1);
                        if (tf <= kt) {
                            theta[f] = prevA + (ka - prevA) * (tf - prevT) / Math.max(1e-9, kt - prevT);
                            break;
                        }
                        prevT = kt;
                        prevA = ka;
                    }
                }
            } else {
                // least squares through the origin: theta = omega * (t - t0)
                double num = 0;
                double den = 0;
                for (int f = 0; f < nf; f++) {
                    double dt = t[f] - t[0];
                    num += dt * theta[f];
                    den += dt * dt;
                }
                omega = den > 0 ? num / den : 0;
            }
            if (!(rev > 0 && t[rev] > t[0])) {
                for (int f = 0; f < nf; f++) {
                    theta[f] = omega * (t[f] - t[0]);
                }
            }
        } else if (rev > 0) {
            double scale = 2 * Math.PI / Math.abs(theta[rev]);
            for (int f = 0; f < nf; f++) {
                theta[f] *= scale;
            }
        }
        CameraModel refined = null;
        String calibration = "";
        double[] axis = fit.normal;
        double[] center = fit.center;
        double circleRms = fit.circleRms;
        if (times != null && rev > 0 && !cam.calibrated) {
            if (progress != null) {
                progress.update("Calibrating the camera from dot motion", 0.37);
            }
            CameraModel start = cam.copy();
            start.fx = cam.fx / bestK;
            start.fy = cam.fy / bestK;
            double omega = theta[rev] / (pairStartTimes(times)[rev] - pairStartTimes(times)[0]);
            Intrinsics in = refineIntrinsics(obs, track, tracks, fit.used, pairStartTimes(times), omega, start);
            if (in != null) {
                refined = in.camera;
                axis = in.normal;
                center = in.center;
                calibration = String.format(java.util.Locale.ROOT,
                        "camera calibrated from dot motion: fx %.1f, fy %.1f, cx %.1f, cy %.1f, depth offset %.2f "
                                + "(dot fit %.3f → %.3f, of which angle %.3f)",
                        in.camera.fx, in.camera.fy, in.camera.cx, in.camera.cy, in.camera.offset,
                        in.costBefore, in.costAfter, in.angleRms);
                circleRms = in.radialRms;
            }
        }
        return new Solution(bestK, axis, center, theta, rev, circleRms, fit.planeRms,
                fit.trackCount, fit.usedCount, fit.maxRadius, refined, calibration, revolutions);
    }

    /** Result of intrinsics refinement. */
    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    private record Intrinsics(CameraModel camera, double[] normal, double[] center, double costBefore,
                              double costAfter, double radialRms, double angleRms) {
    }

    /**
     * Refines fx, fy, cx, cy and the depth offset so that the table dots (a) move on circles about a
     * shared centre in one plane and (b) advance at the constant turntable speed omega. A wrong camera
     * model turns the circles into ellipses and makes the angle speed up and slow down twice per turn.
     */
    private static Intrinsics refineIntrinsics(List<double[]> obs, int[] track, int tracks, boolean[] used,
                                               double[] t, double omega, CameraModel start) {
        int m = 0;
        for (boolean u : used) {
            if (u) {
                m++;
            }
        }
        if (m < 50) {
            return null;
        }
        int[] idx = new int[m];
        for (int i = 0, k = 0; i < used.length; i++) {
            if (used[i]) {
                idx[k++] = i;
            }
        }
        SelfCalibration.Fn cost = q -> dotCost(obs, track, tracks, idx, t, omega, intrinsics(start, q), null);
        double[] x0 = new double[5];
        double before = cost.apply(x0);
        int[] evals = {0};
        double[] best = x0;
        double[] step = {0.1, 0.05, 20, 20, 10};
        for (int round = 0; round < 3; round++) {
            for (int i = 0; i < step.length; i++) {
                step[i] *= round == 0 ? 1 : 0.5;
            }
            best = SelfCalibration.nelderMead(cost, best, step, 600, evals, null);
        }
        CameraModel cam = intrinsics(start, best);
        double[][] geo = new double[4][];
        double after = dotCost(obs, track, tracks, idx, t, omega, cam, geo);
        if (after >= before || Double.isNaN(after) || !plausible(cam, start)) { // NaN: no improvement
            if (Boolean.getBoolean("scandium.debug")) {
                System.out.printf("dot calibration rejected: fx %.1f fy %.1f cx %.1f cy %.1f offset %.2f%n",
                        cam.fx, cam.fy, cam.cx, cam.cy, cam.offset);
            }
            return null;
        }
        return new Intrinsics(cam, geo[0], geo[1], before, after, geo[2][0], geo[2][1]);
    }

    /**
     * The dots cover only part of the table, so the fit can drift into nonsense (principal point far
     * outside the image, very unequal focal lengths). Only accept results a real lens could have.
     */
    private static boolean plausible(CameraModel c, CameraModel start) {
        double ratio = c.fy / c.fx;
        return Math.abs(c.cx - 320) < 80 && Math.abs(c.cy - 200) < 80 && ratio > 0.85 && ratio < 1.18
                && c.fx > start.fx * 0.6 && c.fx < start.fx * 1.6 && Math.abs(c.offset) < 20;
    }

    private static CameraModel intrinsics(CameraModel start, double[] q) {
        CameraModel c = start.copy();
        c.fx = start.fx * Math.exp(q[0]);
        c.fy = start.fy * Math.exp(q[0] + q[1]);
        c.cx = start.cx + q[2];
        c.cy = start.cy + q[3];
        c.offset = start.offset + q[4];
        return c;
    }

    /** Dot centroid for given intrinsics, from the stored pixel means. */
    private static double[] dot3d(double[] o, CameraModel c) {
        double z = c.scale * o[6] + c.offset;
        double x = (c.scale * o[4] + c.offset * o[5] - c.cx * z) / c.fx;
        double y = (c.scale * o[7] + c.offset * o[8] - c.cy * z) / c.fy;
        return new double[]{x, y, z};
    }

    /**
     * Mean squared radial residual plus mean squared along-circle residual of the constant-speed
     * model. If {@code geo} is given it receives {normal, center, {radialRms, angleRms}}.
     */
    private static double dotCost(List<double[]> obs, int[] track, int tracks, int[] idx, double[] t,
                                  double omega, CameraModel c, double[][] geo) {
        int m = idx.length;
        var p = new double[m][];
        var mean = new double[3];
        for (int k = 0; k < m; k++) {
            p[k] = dot3d(obs.get(idx[k]), c);
            for (int q = 0; q < 3; q++) {
                mean[q] += p[k][q] / m;
            }
        }
        var cov = new double[9];
        for (double[] x : p) {
            double[] d = sub(x, mean);
            for (int r = 0; r < 3; r++) {
                for (int cc = 0; cc < 3; cc++) {
                    cov[r * 3 + cc] += d[r] * d[cc];
                }
            }
        }
        double[][] eig = Eigen3.symmetric(cov);
        double[] normal = eig[2];
        if (normal[1] > 0) {
            for (int q = 0; q < 3; q++) {
                normal[q] = -normal[q];
            }
        }
        double[] e1 = eig[0];
        double[] e2 = cross(normal, e1);
        var u = new double[m];
        var v = new double[m];
        for (int k = 0; k < m; k++) {
            double[] d = sub(p[k], mean);
            u[k] = dot(d, e1);
            v[k] = dot(d, e2);
        }
        // shared-centre circle fit (as in fit())
        var su = new double[tracks];
        var sv = new double[tracks];
        var ss = new double[tracks];
        var cnt = new int[tracks];
        for (int k = 0; k < m; k++) {
            int tr = track[idx[k]];
            su[tr] += u[k];
            sv[tr] += v[k];
            ss[tr] += u[k] * u[k] + v[k] * v[k];
            cnt[tr]++;
        }
        double a11 = 0;
        double a12 = 0;
        double a22 = 0;
        double b1 = 0;
        double b2 = 0;
        for (int k = 0; k < m; k++) {
            int tr = track[idx[k]];
            double du = 2 * (u[k] - su[tr] / cnt[tr]);
            double dv = 2 * (v[k] - sv[tr] / cnt[tr]);
            double ds = (u[k] * u[k] + v[k] * v[k]) - ss[tr] / cnt[tr];
            a11 += du * du;
            a12 += du * dv;
            a22 += dv * dv;
            b1 += du * ds;
            b2 += dv * ds;
        }
        double det = a11 * a22 - a12 * a12;
        if (det == 0 || Double.isNaN(det) || Math.abs(det) < 1e-12) { // singular or degenerate input
            return 1e9;
        }
        double cu = (a22 * b1 - a12 * b2) / det;
        double cv = (a11 * b2 - a12 * b1) / det;
        var rs = new double[tracks];
        var cs = new double[tracks];
        var sn = new double[tracks];
        var r = new double[m];
        var res = new double[m];
        for (int k = 0; k < m; k++) {
            int tr = track[idx[k]];
            r[k] = Math.hypot(u[k] - cu, v[k] - cv);
            double phi = Math.atan2(v[k] - cv, u[k] - cu);
            res[k] = phi - omega * (t[(int) obs.get(idx[k])[0]] - t[0]);
            rs[tr] += r[k];
            cs[tr] += Math.cos(res[k]);
            sn[tr] += Math.sin(res[k]);
        }
        double radSq = 0;
        double angSq = 0;
        for (int k = 0; k < m; k++) {
            int tr = track[idx[k]];
            double rad = rs[tr] / cnt[tr];
            double e = r[k] - rad;
            double da = wrap(res[k] - Math.atan2(sn[tr], cs[tr]));
            radSq += e * e;
            angSq += (da * rad) * (da * rad);
        }
        if (geo != null) {
            geo[0] = normal;
            geo[1] = new double[]{
                mean[0] + cu * e1[0] + cv * e2[0],
                mean[1] + cu * e1[1] + cv * e2[1],
                mean[2] + cu * e1[2] + cv * e2[2]};
            geo[2] = new double[]{Math.sqrt(radSq / m), Math.sqrt(angSq / m)};
        }
        // scale-free: otherwise shrinking the scene would shrink the residuals too
        double meanR = 0;
        for (int k = 0; k < m; k++) {
            meanR += r[k] / m;
        }
        if (meanR == 0 || Double.isNaN(meanR) || meanR < 1e-9) {
            return 1e9; // every point on the axis: degenerate, like a singular fit above
        }
        return (radSq + angSq) / m / (meanR * meanR);
    }

    /**
     * The scanner computes depth maps in pairs from almost the same moment, the second arriving about
     * one camera frame (~70 ms) after the first. Give the second of such a pair the first one's time.
     */
    static double[] pairStartTimes(double[] times) {
        double[] t = times.clone();
        for (int i = 1; i < t.length; i++) {
            if (times[i] - times[i - 1] < 0.1) {
                t[i] = t[i - 1];
            }
        }
        return t;
    }

    private static double dist(double[] a, double[] b) {
        double dx = a[1] - b[1];
        double dy = a[2] - b[2];
        double dz = a[3] - b[3];
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    private static double wrap(double a) {
        while (a > Math.PI) {
            a -= 2 * Math.PI;
        }
        while (a < -Math.PI) {
            a += 2 * Math.PI;
        }
        return a;
    }

    /**
     * The frame whose valid-pixel mask best matches frame 0, among frames whose dot angle is
     * 300°–420° from the start. Returns -1 if none matches well (IoU below 0.85).
     */
    static int findRevolution(List<DepthFrame> frames, double[] theta) {
        float[] r0 = frames.get(0).raw();
        int best = -1;
        double bestIou = 0.85;
        for (int f = 1; f < frames.size(); f++) {
            double deg = Math.abs(Math.toDegrees(theta[f]));
            if (deg < 300 || deg > 420) {
                continue;
            }
            float[] r = frames.get(f).raw();
            int inter = 0;
            int union = 0;
            for (int i = 0; i < r.length; i++) {
                boolean a = r0[i] > 0;
                boolean b = r[i] > 0;
                if (a && b) {
                    inter++;
                }
                if (a || b) {
                    union++;
                }
            }
            double iou = union == 0 ? 0 : inter / (double) union;
            if (iou > bestIou) {
                bestIou = iou;
                best = f;
            }
        }
        return best;
    }

    /**
     * After the first full turn at {@code first}, finds the frames that repeat frame 0 after 2, 3, …
     * turns: near the expected time (±12% of a turn) the frame whose valid-pixel mask matches frame 0
     * best (IoU ≥ 0.85). The expected time is updated from each turn found.
     */
    static int[] findLaterRevolutions(List<DepthFrame> frames, double[] t, int first) {
        var revs = new ArrayList<Integer>();
        revs.add(first);
        float[] r0 = frames.get(0).raw();
        double tEnd = t[t.length - 1];
        for (int k = 2; ; k++) {
            int last = revs.getLast();
            double period = (t[last] - t[0]) / (k - 1);
            double target = t[0] + k * period;
            if (target - 0.12 * period > tEnd) {
                break;
            }
            int best = -1;
            double bestIou = 0.85;
            for (int f = last + 1; f < frames.size(); f++) {
                if (Math.abs(t[f] - target) > 0.12 * period) {
                    continue;
                }
                double iou = iou(r0, frames.get(f).raw());
                if (iou > bestIou) {
                    bestIou = iou;
                    best = f;
                }
            }
            if (best < 0) {
                break;
            }
            revs.add(best);
        }
        return revs.stream().mapToInt(Integer::intValue).toArray();
    }

    private static double iou(float[] a, float[] b) {
        int inter = 0;
        int union = 0;
        for (int i = 0; i < a.length; i++) {
            boolean x = a[i] > 0;
            boolean y = b[i] > 0;
            if (x && y) {
                inter++;
            }
            if (x || y) {
                union++;
            }
        }
        return union == 0 ? 0 : inter / (double) union;
    }

    /** Result of fitting plane + shared-centre circles at one focal factor. */
    private static final class Fit {
        double circleRms;
        double planeRms;
        double[] normal;
        double[] center;
        double[] phi;
        boolean[] used;
        int trackCount;
        int usedCount;
        double maxRadius;
    }

    private static Fit fit(List<double[]> obs, int[] track, int tracks, double k) {
        int n = obs.size();
        var p = new double[n][];
        for (int i = 0; i < n; i++) {
            double[] o = obs.get(i);
            p[i] = new double[]{o[1] * k, o[2] * k, o[3]};
        }
        // RANSAC plane (fixed seed: same data gives the same answer)
        Random rnd = new Random(1);
        int bestCount = 0;
        double[] bn = null;
        double[] bp = null;
        for (int it = 0; it < 1500; it++) {
            double[] a = p[rnd.nextInt(n)];
            double[] b = p[rnd.nextInt(n)];
            double[] c = p[rnd.nextInt(n)];
            double[] nn = cross(sub(b, a), sub(c, a));
            double len = norm(nn);
            if (len < 1e-9) {
                continue;
            }
            for (int q = 0; q < 3; q++) {
                nn[q] /= len;
            }
            int count = 0;
            for (double[] x : p) {
                if (Math.abs(dot(sub(x, a), nn)) < PLANE_MM) {
                    count++;
                }
            }
            if (count > bestCount) {
                bestCount = count;
                bn = nn;
                bp = a;
            }
        }
        if (bn == null) {
            return null;
        }
        // inliers that belong to long-enough tracks
        var inl = new boolean[n];
        var len = new int[tracks];
        for (int i = 0; i < n; i++) {
            inl[i] = Math.abs(dot(sub(p[i], bp), bn)) < PLANE_MM;
            if (inl[i] && track[i] >= 0) {
                len[track[i]]++;
            }
        }
        var used = new boolean[n];
        int m = 0;
        var mean = new double[3];
        for (int i = 0; i < n; i++) {
            used[i] = inl[i] && track[i] >= 0 && len[track[i]] >= MIN_TRACK;
            if (used[i]) {
                m++;
                for (int q = 0; q < 3; q++) {
                    mean[q] += p[i][q];
                }
            }
        }
        if (m < 20) {
            return null;
        }
        for (int q = 0; q < 3; q++) {
            mean[q] /= m;
        }
        // refine plane: smallest-eigenvalue eigenvector of the covariance
        var cov = new double[9];
        for (int i = 0; i < n; i++) {
            if (!used[i]) {
                continue;
            }
            double[] d = sub(p[i], mean);
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) {
                    cov[r * 3 + c] += d[r] * d[c];
                }
            }
        }
        double[][] eig = Eigen3.symmetric(cov);
        double[] normal = eig[2]; // ascending order below: eig[0] largest, eig[2] smallest
        // orient "up": camera y points down
        if (normal[1] > 0) {
            for (int q = 0; q < 3; q++) {
                normal[q] = -normal[q];
            }
        }
        double[] e1 = eig[0];
        double[] e2 = cross(normal, e1); // right-handed (e1, e2, normal)
        double planeSq = 0;
        var u = new double[n];
        var v = new double[n];
        for (int i = 0; i < n; i++) {
            if (!used[i]) {
                continue;
            }
            double[] d = sub(p[i], mean);
            u[i] = dot(d, e1);
            v[i] = dot(d, e2);
            double h = dot(d, normal);
            planeSq += h * h;
        }
        // shared-centre circle fit: per track subtract means, then 2x2 least squares for the centre
        var su = new double[tracks];
        var sv = new double[tracks];
        var ss = new double[tracks];
        var cnt = new int[tracks];
        for (int i = 0; i < n; i++) {
            if (used[i]) {
                int t = track[i];
                su[t] += u[i];
                sv[t] += v[i];
                ss[t] += u[i] * u[i] + v[i] * v[i];
                cnt[t]++;
            }
        }
        double a11 = 0;
        double a12 = 0;
        double a22 = 0;
        double b1 = 0;
        double b2 = 0;
        for (int i = 0; i < n; i++) {
            if (!used[i]) {
                continue;
            }
            int t = track[i];
            double du = 2 * (u[i] - su[t] / cnt[t]);
            double dv = 2 * (v[i] - sv[t] / cnt[t]);
            double ds = (u[i] * u[i] + v[i] * v[i]) - ss[t] / cnt[t];
            a11 += du * du;
            a12 += du * dv;
            a22 += dv * dv;
            b1 += du * ds;
            b2 += dv * ds;
        }
        double det = a11 * a22 - a12 * a12;
        if (det == 0 || Double.isNaN(det) || Math.abs(det) < 1e-12) { // singular or degenerate input
            return null;
        }
        double cu = (a22 * b1 - a12 * b2) / det;
        double cv = (a11 * b2 - a12 * b1) / det;
        var radSum = new double[tracks];
        var r = new double[n];
        var phi = new double[n];
        for (int i = 0; i < n; i++) {
            if (used[i]) {
                r[i] = Math.hypot(u[i] - cu, v[i] - cv);
                phi[i] = Math.atan2(v[i] - cv, u[i] - cu);
                radSum[track[i]] += r[i];
            }
        }
        double circSq = 0;
        // table radius for cropping: 95th percentile of dot radii plus a margin (a few stray blobs
        // far out would otherwise let the background wall into the model)
        var radii = new double[m];
        int ri = 0;
        for (int i = 0; i < n; i++) {
            if (used[i]) {
                radii[ri++] = r[i];
            }
        }
        Arrays.sort(radii, 0, ri);
        double maxRadius = ri == 0 ? 0 : radii[(int) (0.95 * (ri - 1))] * 1.05 + 1.0;
        int trackCount = 0;
        for (int t = 0; t < tracks; t++) {
            if (cnt[t] > 0) {
                trackCount++;
            }
        }
        for (int i = 0; i < n; i++) {
            if (used[i]) {
                double e = r[i] - radSum[track[i]] / cnt[track[i]];
                circSq += e * e;
            }
        }
        var fit = new Fit();
        fit.circleRms = Math.sqrt(circSq / m);
        fit.planeRms = Math.sqrt(planeSq / m);
        fit.normal = normal;
        fit.center = new double[]{
            mean[0] + cu * e1[0] + cv * e2[0],
            mean[1] + cu * e1[1] + cv * e2[1],
            mean[2] + cu * e1[2] + cv * e2[2]};
        fit.phi = phi;
        fit.used = used;
        fit.trackCount = trackCount;
        fit.usedCount = m;
        fit.maxRadius = maxRadius;
        return fit;
    }

    static double[] sub(double[] a, double[] b) {
        return new double[]{a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    }

    static double[] cross(double[] a, double[] b) {
        return new double[]{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }

    static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    static double norm(double[] a) {
        return Math.sqrt(dot(a, a));
    }
}
