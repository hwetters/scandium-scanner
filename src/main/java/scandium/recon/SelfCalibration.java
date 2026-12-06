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
import java.util.stream.IntStream;

import scandium.CameraModel;
import scandium.DepthFrame;

/**
 * Turntable self-calibration of the depth camera.
 *
 * <p>Views of an object from different sides of a turntable only line up if the camera model is
 * right: a wrong focal length or principal point squashes or shears the object differently in each
 * view. Given the turntable motion (axis from the dots, angle = constant speed × time, one full turn
 * known), this searches for the camera parameters and the precise axis that make frames about 30°
 * and 60° apart agree best (truncated point-to-plane distance). Absolute scale is not observable
 * this way; it comes from a reference object afterwards.
 *
 * <p>Parameters: fx, fy, cx, cy, depth offset z0 (z = scale·raw + z0), two axis tilts and two axis
 * centre offsets in the table plane.
 */
public final class SelfCalibration {

    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    public record Result(CameraModel camera, double depthOffset, double[] axis, double[] center,
                         double costBefore, double costAfter, int evaluations, String summary) {
    }

    /** One pixel sample with its four neighbours (raw depth units), for points and normals. */
    private record Sample(float u, float v, float raw, float rl, float rr, float ru, float rd) {
    }

    private static final int GRID = 3;     // pixel sampling step
    private static final int NB = 2;       // neighbour offset for normals
    /** Truncation distance (units of the current scale); lowered stage by stage. */
    private double tau = 3.0;
    private static final int VIEWS = 36;   // frames used, ~10° apart

    private final List<Sample[]> samples = new ArrayList<>();
    private final double[] theta;
    private final CameraModel base;
    private final double[] a0;
    private final double[] c0;
    private final double[] b1;
    private final double[] b2;
    private final int[][] pairs;

    private SelfCalibration(List<DepthFrame> frames, double[] frameTheta, int revolution, CameraModel cam,
                            double[] axis, double[] center, double near, double far) {
        this.base = cam;
        this.a0 = axis.clone();
        this.c0 = center.clone();
        double[][] basis = TableFrame.basis(axis);
        this.b1 = basis[0];
        this.b2 = basis[1];
        // pick VIEWS frames evenly spaced in angle over one revolution
        theta = new double[VIEWS];
        double full = frameTheta[revolution];
        int k = 0;
        for (int i = 0; i < VIEWS; i++) {
            double target = full * i / VIEWS;
            while (k + 1 < revolution && Math.abs(frameTheta[k + 1] - target) <= Math.abs(frameTheta[k] - target)) {
                k++;
            }
            theta[i] = frameTheta[k];
            samples.add(sample(frames.get(k), cam, near, far));
        }
        var pl = new ArrayList<int[]>();
        for (int i = 0; i < VIEWS; i++) {
            pl.add(new int[]{i, (i + 3) % VIEWS});
            pl.add(new int[]{i, (i + 6) % VIEWS});
        }
        pairs = pl.toArray(new int[0][]);
    }

    private static Sample[] sample(DepthFrame f, CameraModel cam, double near, double far) {
        int w = f.width();
        int h = f.height();
        float[] r = f.raw();
        var out = new ArrayList<Sample>();
        for (int y = NB; y < h - NB; y += GRID) {
            for (int x = NB; x < w - NB; x += GRID) {
                float c = r[y * w + x];
                double z = cam.mm(c);
                if (c <= 0 || z < near || z > far) {
                    continue;
                }
                float rl = r[y * w + x - NB];
                float rr = r[y * w + x + NB];
                float ru = r[(y - NB) * w + x];
                float rd = r[(y + NB) * w + x];
                float jump = c * 0.01f;
                if (rl <= 0 || rr <= 0 || ru <= 0 || rd <= 0 || Math.abs(rl - c) > jump || Math.abs(rr - c) > jump
                        || Math.abs(ru - c) > jump || Math.abs(rd - c) > jump) {
                    continue;
                }
                out.add(new Sample(x, y, c, rl, rr, ru, rd));
            }
        }
        return out.toArray(new Sample[0]);
    }

    // ------------------------------------------------------------------ model

    /** Parameter vector → camera, offset, axis, centre. */
    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    private record Model(double fx, double fy, double cx, double cy, double z0, double[] axis, double[] center) {
    }

    private Model model(double[] q) {
        double fx = base.fx * Math.exp(q[0]);
        double fy = base.fy * Math.exp(q[0] + q[1]);
        var a = new double[3];
        var c = new double[3];
        for (int i = 0; i < 3; i++) {
            a[i] = a0[i] + q[5] * b1[i] + q[6] * b2[i];
            c[i] = c0[i] + q[7] * b1[i] + q[8] * b2[i];
        }
        double n = Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        for (int i = 0; i < 3; i++) {
            a[i] /= n;
        }
        return new Model(fx, fy, base.cx + q[2], base.cy + q[3], q[4], a, c);
    }

    /** World (frame-0) points and normals of view i under model m. */
    private ScanCloud world(int i, Model m) {
        Sample[] s = samples.get(i);
        var p = new float[s.length * 3];
        var n = new float[s.length * 3];
        double sc = base.scale;
        for (int j = 0; j < s.length; j++) {
            Sample t = s[j];
            double[] c = unproject(t.u, t.v, t.raw, sc, m);
            double[] l = unproject(t.u - NB, t.v, t.rl, sc, m);
            double[] r = unproject(t.u + NB, t.v, t.rr, sc, m);
            double[] u = unproject(t.u, t.v - NB, t.ru, sc, m);
            double[] d = unproject(t.u, t.v + NB, t.rd, sc, m);
            double[] nn = DotTurntable.cross(DotTurntable.sub(r, l), DotTurntable.sub(d, u));
            double len = DotTurntable.norm(nn);
            p[3 * j] = (float) c[0];
            p[3 * j + 1] = (float) c[1];
            p[3 * j + 2] = (float) c[2];
            if (len > 0) {
                n[3 * j] = (float) (nn[0] / len);
                n[3 * j + 1] = (float) (nn[1] / len);
                n[3 * j + 2] = (float) (nn[2] / len);
            }
        }
        // rotate about the axis by -theta through the centre (frame i -> frame 0)
        double[] rot = Mat4.axisAngle(m.axis[0], m.axis[1], m.axis[2], -theta[i]);
        double[] cc = m.center;
        rot[3] = cc[0] - (rot[0] * cc[0] + rot[1] * cc[1] + rot[2] * cc[2]);
        rot[7] = cc[1] - (rot[4] * cc[0] + rot[5] * cc[1] + rot[6] * cc[2]);
        rot[11] = cc[2] - (rot[8] * cc[0] + rot[9] * cc[1] + rot[10] * cc[2]);
        return new ScanCloud(p, n, s.length).transformed(rot);
    }

    private double[] unproject(double u, double v, double raw, double scale, Model m) {
        double z = raw * scale + base.offset + m.z0;
        return new double[]{(u - m.cx) * z / m.fx, (v - m.cy) * z / m.fy, z};
    }

    /** Mean truncated squared point-to-plane distance over all pairs (both directions). */
    double cost(double[] q) {
        Model m = model(q);
        ScanCloud[] w = IntStream.range(0, VIEWS).parallel().mapToObj(i -> world(i, m)).toArray(ScanCloud[]::new);
        SpatialHash[] h = IntStream.range(0, VIEWS).parallel()
                .mapToObj(i -> new SpatialHash(w[i].p, w[i].count, (float) tau)).toArray(SpatialHash[]::new);
        double[] sums = IntStream.range(0, pairs.length * 2).parallel().mapToObj(pi -> {
            int[] pr = pairs[pi / 2];
            int a = pi % 2 == 0 ? pr[0] : pr[1];
            int b = pi % 2 == 0 ? pr[1] : pr[0];
            ScanCloud src = w[a];
            ScanCloud tgt = w[b];
            double sum = 0;
            int n = 0;
            for (int i = 0; i < src.count; i += 2) {
                int j = h[b].nearest(src.p[3 * i], src.p[3 * i + 1], src.p[3 * i + 2], (float) tau);
                double d2 = tau * tau;
                if (j >= 0 && src.n[3 * i] * tgt.n[3 * j] + src.n[3 * i + 1] * tgt.n[3 * j + 1]
                        + src.n[3 * i + 2] * tgt.n[3 * j + 2] > 0.7) {
                    double d = (src.p[3 * i] - tgt.p[3 * j]) * tgt.n[3 * j]
                            + (src.p[3 * i + 1] - tgt.p[3 * j + 1]) * tgt.n[3 * j + 1]
                            + (src.p[3 * i + 2] - tgt.p[3 * j + 2]) * tgt.n[3 * j + 2];
                    d2 = Math.min(d2, d * d);
                }
                sum += d2;
                n++;
            }
            return new double[]{sum, n};
        }).reduce(new double[2], (x, y) -> new double[]{x[0] + y[0], x[1] + y[1]});
        return sums[1] == 0 ? tau * tau : sums[0] / sums[1];
    }

    // ------------------------------------------------------------------ optimisation

    /**
     * @param frameTheta per-frame turntable angle (radians, constant-speed model), frame 0 = 0
     * @param revolution index of the frame one full turn after frame 0
     */
    public static Result calibrate(List<DepthFrame> frames, double[] frameTheta, int revolution, CameraModel cam,
                                   double[] axis, double[] center, double near, double far,
                                   TurntableReconstructor.Progress progress) {
        var sc = new SelfCalibration(frames, frameTheta, revolution, cam, axis, center, near, far);
        var x0 = new double[9];
        // step sizes: log-focal, log fy/fx, cx, cy (px), z0 (units), axis tilts (rad), centre (units)
        double[] step = {0.08, 0.03, 10, 10, 5, 0.03, 0.03, 2, 2};
        sc.tau = 1.5;
        double before = sc.cost(x0);
        if (Boolean.getBoolean("scandium.debug")) {
            System.out.println("samples per view: " + sc.samples.stream().map(x -> String.valueOf(x.length)).toList());
            System.out.println("theta: " + Arrays.toString(Arrays.stream(sc.theta).map(Math::toDegrees).toArray()));
            System.out.println("cost(0) = " + before + ", cost(fx+10%) = " + sc.cost(new double[]{0.1, 0, 0, 0, 0, 0, 0, 0, 0}));
        }
        int[] evals = {0};
        double[] best = x0.clone();
        // coarse to fine: first only the axis (the dots get it roughly right), then everything
        int[][] free = {{5, 6, 7, 8}, {0, 2, 3, 4, 5, 6, 7, 8}, {0, 1, 2, 3, 4, 5, 6, 7, 8}, {0, 1, 2, 3, 4, 5, 6, 7, 8}};
        double[] taus = {3.0, 3.0, 1.5, 0.8};
        for (int stage = 0; stage < free.length; stage++) {
            sc.tau = taus[stage];
            final int st = stage;
            final int[] idx = free[stage];
            final double[] cur = best.clone();
            double[] sub = new double[idx.length];
            double[] subStep = new double[idx.length];
            for (int i = 0; i < idx.length; i++) {
                sub[i] = cur[idx[i]];
                subStep[i] = step[idx[i]] / (stage >= 2 ? 2 : 1);
            }
            Fn f = v -> {
                double[] q = cur.clone();
                for (int i = 0; i < idx.length; i++) {
                    q[idx[i]] = v[i];
                }
                return sc.cost(q);
            };
            double[] res = nelderMead(f, sub, subStep, 300, evals, (it, c) -> {
                if (progress != null) {
                    progress.update(String.format(java.util.Locale.ROOT,
                            "Self-calibration stage %d/4: mismatch %.4f", st + 1, c), 0.4 + 0.15 * (st + it / 300.0));
                }
            });
            for (int i = 0; i < idx.length; i++) {
                best[idx[i]] = res[i];
            }
            if (Boolean.getBoolean("scandium.debug")) {
                System.out.printf("stage %d (tau %.1f): cost %.4f  %s%n", stage, sc.tau, sc.cost(best), sc.model(best));
            }
        }
        sc.tau = 1.5;
        double bestCost = sc.cost(best);
        Model m = sc.model(best);
        CameraModel out = new CameraModel();
        out.scale = cam.scale;
        out.fx = m.fx;
        out.fy = m.fy;
        out.cx = m.cx;
        out.cy = m.cy;
        out.offset = cam.offset + m.z0;
        String summary = String.format(java.util.Locale.ROOT,
                "self-calibration: fx %.1f, fy %.1f, cx %.1f, cy %.1f, depth offset %.2f; view mismatch %.4f → %.4f",
                m.fx, m.fy, m.cx, m.cy, m.z0, before, bestCost);
        return new Result(out, m.z0, m.axis, m.center, before, bestCost, evals[0], summary);
    }

    interface Fn {
        double apply(double[] x);
    }

    interface Report {
        void at(int iteration, double cost);
    }

    /** Plain Nelder–Mead simplex minimisation. */
    static double[] nelderMead(Fn f, double[] start, double[] step, int maxIter, int[] evals, Report report) {
        int n = start.length;
        var s = new double[n + 1][];
        var fv = new double[n + 1];
        s[0] = start.clone();
        fv[0] = f.apply(s[0]);
        evals[0]++;
        for (int i = 0; i < n; i++) {
            s[i + 1] = start.clone();
            s[i + 1][i] += step[i];
            fv[i + 1] = f.apply(s[i + 1]);
            evals[0]++;
        }
        for (int it = 0; it < maxIter; it++) {
            var idx = new Integer[n + 1];
            for (int i = 0; i <= n; i++) {
                idx[i] = i;
            }
            final double[] fvv = fv;
            Arrays.sort(idx, (p, q) -> Double.compare(fvv[p], fvv[q]));
            var s2 = new double[n + 1][];
            var f2 = new double[n + 1];
            for (int i = 0; i <= n; i++) {
                s2[i] = s[idx[i]];
                f2[i] = fv[idx[i]];
            }
            s = s2;
            fv = f2;
            if (report != null && it % 10 == 0) {
                report.at(it, fv[0]);
            }
            if (Math.abs(fv[n] - fv[0]) < 1e-7 * Math.max(1e-12, Math.abs(fv[0]))) {
                break;
            }
            var centroid = new double[n];
            for (int i = 0; i < n; i++) {
                for (int j = 0; j < n; j++) {
                    centroid[j] += s[i][j] / n;
                }
            }
            double[] xr = lerp(centroid, s[n], -1);
            double fr = f.apply(xr);
            evals[0]++;
            if (fr < fv[0]) {
                double[] xe = lerp(centroid, s[n], -2);
                double fe = f.apply(xe);
                evals[0]++;
                if (fe < fr) {
                    s[n] = xe;
                    fv[n] = fe;
                } else {
                    s[n] = xr;
                    fv[n] = fr;
                }
            } else if (fr < fv[n - 1]) {
                s[n] = xr;
                fv[n] = fr;
            } else {
                double[] xc = fr < fv[n] ? lerp(centroid, s[n], -0.5) : lerp(centroid, s[n], 0.5);
                double fc = f.apply(xc);
                evals[0]++;
                if (fc < Math.min(fr, fv[n])) {
                    s[n] = xc;
                    fv[n] = fc;
                } else {
                    for (int i = 1; i <= n; i++) {
                        s[i] = lerp(s[0], s[i], 0.5);
                        fv[i] = f.apply(s[i]);
                        evals[0]++;
                    }
                }
            }
        }
        int bi = 0;
        for (int i = 1; i <= n; i++) {
            if (fv[i] < fv[bi]) {
                bi = i;
            }
        }
        return s[bi];
    }

    /** a + t (b - a). */
    private static double[] lerp(double[] a, double[] b, double t) {
        var r = new double[a.length];
        for (int i = 0; i < a.length; i++) {
            r[i] = a[i] + t * (b[i] - a[i]);
        }
        return r;
    }
}
