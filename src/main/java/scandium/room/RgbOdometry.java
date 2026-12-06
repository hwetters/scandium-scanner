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

import java.util.stream.IntStream;

import scandium.recon.Mat4;

/**
 * Camera motion between two RGB-D frames by dense alignment of colour and shape: finds the rigid
 * motion that makes the current frame's pixels, placed in 3D by their depth, (a) look the same in
 * the previous colour image and (b) lie on the previous frame's surface (point-to-plane distance).
 * Gauss-Newton on a 6-parameter motion, coarse to fine over an image pyramid, with Huber weights
 * against occlusions and moving objects; each term is weighted by its typical noise. The shape term
 * is off by default (see the constructors).
 *
 * <p>Each term covers the other's blind spot: on flat walls and floors depth cannot tell tilting from
 * sliding, while texture can; colour alone leaves a weakly determined direction (a small tilt looks
 * like a small slide) that the shape of furniture pins down.
 */
public final class RgbOdometry {

    /** One frame prepared for tracking: grey image, its gradients and depth, at every pyramid level. */
    public static final class Frame {
        final Level[] levels;

        Frame(Level[] levels) {
            this.levels = levels;
        }
    }

    static final class Level {
        final int w;
        final int h;
        final float[] gray;
        final float[] gx;
        final float[] gy;
        /** Depth in mm, 0 where unknown. */
        final float[] depth;
        final double fx;
        final double fy;
        final double cx;
        final double cy;
        /** Surface normal per pixel (x, y, z), NaN where depth or its neighbours are missing. */
        final float[] normals;

        Level(int w, int h, float[] gray, float[] depth, double fx, double fy, double cx, double cy) {
            this.w = w;
            this.h = h;
            this.gray = gray;
            this.depth = depth;
            this.fx = fx;
            this.fy = fy;
            this.cx = cx;
            this.cy = cy;
            gx = new float[w * h];
            gy = new float[w * h];
            for (int y = 1; y < h - 1; y++) {
                for (int x = 1; x < w - 1; x++) {
                    int i = y * w + x;
                    // Sobel, scaled to grey levels per pixel
                    gx[i] = (gray[i - w + 1] + 2 * gray[i + 1] + gray[i + w + 1]
                            - gray[i - w - 1] - 2 * gray[i - 1] - gray[i + w - 1]) / 8f;
                    gy[i] = (gray[i + w - 1] + 2 * gray[i + w] + gray[i + w + 1]
                            - gray[i - w - 1] - 2 * gray[i - w] - gray[i - w + 1]) / 8f;
                }
            }
            normals = new float[3 * w * h];
            java.util.Arrays.fill(normals, Float.NaN);
            for (int y = 1; y < h - 1; y++) {
                for (int x = 1; x < w - 1; x++) {
                    int i = y * w + x;
                    float z = depth[i];
                    float zl = depth[i - 1];
                    float zr = depth[i + 1];
                    float zu = depth[i - w];
                    float zd = depth[i + w];
                    if (z <= 0 || zl <= 0 || zr <= 0 || zu <= 0 || zd <= 0
                            || Math.abs(zr - zl) > 0.05f * z || Math.abs(zd - zu) > 0.05f * z) {
                        continue; // depth edge: no reliable surface direction
                    }
                    // tangents along x and y from the neighbours' 3D points
                    double ax = (x + 1 - cx) * zr / fx - (x - 1 - cx) * zl / fx;
                    double ay = (y - cy) * zr / fy - (y - cy) * zl / fy;
                    double az = zr - zl;
                    double bx = (x - cx) * zd / fx - (x - cx) * zu / fx;
                    double by = (y + 1 - cy) * zd / fy - (y - 1 - cy) * zu / fy;
                    double bz = zd - zu;
                    double nx = ay * bz - az * by;
                    double ny = az * bx - ax * bz;
                    double nz = ax * by - ay * bx;
                    double l = Math.sqrt(nx * nx + ny * ny + nz * nz);
                    if (l > 0) {
                        normals[3 * i] = (float) (nx / l);
                        normals[3 * i + 1] = (float) (ny / l);
                        normals[3 * i + 2] = (float) (nz / l);
                    }
                }
            }
        }
    }

    /** Result of {@link #track}: motion mapping current-camera points into the previous camera. */
    /** inliers: share of the pixels whose brightness matches within the Huber threshold after alignment. */
    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    public record Motion(double[] currentToPrevious, boolean ok, int pixels, double rmsError, double inliers) {
    }

    private static final int LEVELS = 4;
    /** Gauss-Newton iterations per level, coarsest first. */
    private static final int[] ITERATIONS = {10, 8, 7, 7};
    /** Pixels flatter than this (grey levels per pixel) carry no information and are skipped. */
    private static final float MIN_GRADIENT = 4f;
    private static final double HUBER = 12.0;
    private static final double MAX_STEP_MM = 150;
    private static final double MAX_STEP_RAD = Math.toRadians(15);

    /** Typical noise of the two terms: grey levels for colour, mm for the Kinect's depth at ~1 m. */
    private static final double SIGMA_GRAY = 8;
    private static final double SIGMA_MM = 4;
    private static final double GEO_HUBER_MM = 8;
    /** Surface distances beyond this are not the same surface (occlusion, wrong match). */
    private static final double GEO_MAX_MM = 60;

    private final double nearMm;
    private final double farMm;
    /** Weight of a shape residual (mm) relative to a colour residual (grey level); 0 = colour only. */
    private final double geoWeight;

    /**
     * Colour only. Adding the shape term was measured to make tracking worse with the Kinect's
     * typical camera values: on a 40-degree motor tilt, weights 1 / 4 / 16 (4 = noise-based) gave
     * 29 / 14 / 8 degrees plus 0.3-0.7 m of false sliding, against 40.3 degrees for colour only. The
     * shape term pulls away from the true motion. Ruled out as causes: the implementation (synthetic
     * motion is recovered within 0.01 degrees), lens distortion and focal length (shape-only tracking
     * gives ~10 degrees for 38 at any focal length from 480 to 640 px) and depth/colour frame pairing.
     * Likely cause: frame-to-frame motion (~0.1 degrees, ~2 mm) is below the Kinect's depth noise and
     * quantisation, whose pattern is fixed to the pixel grid, so depth mostly says "nothing moved".
     * See {@link #withShape}.
     */
    public RgbOdometry(double nearMm, double farMm) {
        this(nearMm, farMm, 0);
    }

    /** Colour and shape, each weighted by its typical noise (for calibrated cameras). */
    public static RgbOdometry withShape(double nearMm, double farMm) {
        return new RgbOdometry(nearMm, farMm, (SIGMA_GRAY * SIGMA_GRAY) / (SIGMA_MM * SIGMA_MM));
    }

    /** @param geoWeight weight of the shape term relative to colour (0 = colour only) */
    public RgbOdometry(double nearMm, double farMm, double geoWeight) {
        this.nearMm = nearMm;
        this.farMm = farMm;
        this.geoWeight = geoWeight;
    }

    /**
     * Prepares a frame: grey image from RGB bytes, depth in mm (0 = unknown), pinhole model of the
     * (colour) camera the depth is registered to.
     */
    public Frame prepare(byte[] rgb, short[] depthMm, int w, int h, double fx, double fy, double cx, double cy) {
        float[] gray = new float[w * h];
        float[] depth = new float[w * h];
        for (int i = 0; i < w * h; i++) {
            gray[i] = 0.299f * (rgb[3 * i] & 0xff) + 0.587f * (rgb[3 * i + 1] & 0xff) + 0.114f * (rgb[3 * i + 2] & 0xff);
            int d = depthMm[i] & 0xffff;
            depth[i] = d >= nearMm && d <= farMm ? d : 0;
        }
        Level[] lv = new Level[LEVELS];
        lv[0] = new Level(w, h, gray, depth, fx, fy, cx, cy);
        for (int l = 1; l < LEVELS; l++) {
            Level p = lv[l - 1];
            int nw = p.w / 2;
            int nh = p.h / 2;
            float[] g = new float[nw * nh];
            float[] d = new float[nw * nh];
            for (int y = 0; y < nh; y++) {
                for (int x = 0; x < nw; x++) {
                    int i = 2 * y * p.w + 2 * x;
                    g[y * nw + x] = (p.gray[i] + p.gray[i + 1] + p.gray[i + p.w] + p.gray[i + p.w + 1]) / 4f;
                    d[y * nw + x] = mergeDepth(p.depth[i], p.depth[i + 1], p.depth[i + p.w], p.depth[i + p.w + 1]);
                }
            }
            lv[l] = new Level(nw, nh, g, d, p.fx / 2, p.fy / 2, (p.cx + 0.5) / 2 - 0.5, (p.cy + 0.5) / 2 - 0.5);
        }
        return new Frame(lv);
    }

    /** Average of the valid depths of a 2x2 block if they agree (no depth edge), else unknown. */
    private static float mergeDepth(float a, float b, float c, float d) {
        float min = Float.MAX_VALUE;
        float max = 0;
        float sum = 0;
        int n = 0;
        for (float v : new float[]{a, b, c, d}) {
            if (v > 0) {
                min = Math.min(min, v);
                max = Math.max(max, v);
                sum += v;
                n++;
            }
        }
        if (n == 0 || n < 2 || max - min >= 0.03f * min) {
            return 0; // fewer than two depths, or a depth edge
        }
        return sum / n;
    }

    /**
     * Estimates the motion between two frames, starting from a guess (e.g. the previous motion).
     * Not ok when too little texture was visible or the motion is implausibly large.
     */
    public Motion track(Frame current, Frame previous, double[] guess) {
        double[] t = guess.clone();
        int used = 0;
        double rms = 0;
        double inliers = 0;
        // brightness of the previous image ~ gain * current + bias: the Kinect adjusts its exposure
        // as the view changes, which matters when comparing frames a second or more apart
        double[] light = {1, 0};
        for (int l = LEVELS - 1; l >= 0; l--) {
            Level cur = current.levels[l];
            Level prev = previous.levels[l];
            for (int it = 0; it < ITERATIONS[LEVELS - 1 - l]; it++) {
                double[] acc = accumulate(cur, prev, t, light);
                used = (int) acc[28];
                if (used < 50) {
                    break;
                }
                rms = Math.sqrt(acc[27] / acc[29]);
                inliers = acc[30] / acc[28];
                double sw = acc[35];
                double den = sw * acc[33] - acc[31] * acc[31];
                if (sw > 0 && Math.abs(den) > 1e-9) {
                    double g = Math.clamp((sw * acc[34] - acc[31] * acc[32]) / den, 0.5, 2.0);
                    light = new double[]{g, (acc[32] - g * acc[31]) / sw};
                }
                double[] hm = new double[36];
                double[] b = new double[6];
                int k = 0;
                for (int i = 0; i < 6; i++) {
                    for (int j = i; j < 6; j++) {
                        hm[i * 6 + j] = hm[j * 6 + i] = acc[k++];
                    }
                }
                for (int i = 0; i < 6; i++) {
                    b[i] = -acc[21 + i];
                    hm[i * 6 + i] *= 1.0001; // tiny damping keeps near-degenerate views solvable
                }
                double[] x = Mat4.solve(hm, b, 6);
                if (x == null) {
                    break;
                }
                t = Mat4.mul(Mat4.fromTwist(x), t);
                if (Math.abs(x[0]) + Math.abs(x[1]) + Math.abs(x[2]) < 1e-6
                        && Math.abs(x[3]) + Math.abs(x[4]) + Math.abs(x[5]) < 1e-3) {
                    break;
                }
            }
        }
        double step = Math.sqrt(t[3] * t[3] + t[7] * t[7] + t[11] * t[11]);
        boolean ok = used >= 500 && step < MAX_STEP_MM && Mat4.angle(t) < MAX_STEP_RAD;
        return new Motion(t, ok, used, rms, inliers);
    }

    /**
     * Sums the normal equations over all textured pixels with depth (in parallel by rows):
     * [0..20] upper triangle of J^T W J, [21..26] J^T W r, [27] sum W r^2, [28] pixel count, [29] sum W,
     * [30] inlier count, [31..35] weighted sums of current and previous brightness for the gain/bias fit
     * (sum c, sum p, sum c^2, sum c*p, sum w), [36] number of shape matches.
     */
    private double[] accumulate(Level cur, Level prev, double[] t, double[] light) {
        int bands = Math.min(cur.h, 64);
        return IntStream.range(0, bands).parallel().mapToObj(band -> {
            double[] acc = new double[37];
            double[] j = new double[6];
            int y0 = 1 + (cur.h - 2) * band / bands;
            int y1 = 1 + (cur.h - 2) * (band + 1) / bands;
            for (int y = y0; y < y1; y++) {
                for (int x = 1; x < cur.w - 1; x++) {
                    int i = y * cur.w + x;
                    float z = cur.depth[i];
                    boolean textured = Math.abs(cur.gx[i]) + Math.abs(cur.gy[i]) >= MIN_GRADIENT;
                    if (z <= 0 || (!textured && geoWeight <= 0)) {
                        continue;
                    }
                    double px = (x - cur.cx) * z / cur.fx;
                    double py = (y - cur.cy) * z / cur.fy;
                    double qx = t[0] * px + t[1] * py + t[2] * z + t[3];
                    double qy = t[4] * px + t[5] * py + t[6] * z + t[7];
                    double qz = t[8] * px + t[9] * py + t[10] * z + t[11];
                    if (qz <= 1) {
                        continue;
                    }
                    double u = prev.fx * qx / qz + prev.cx;
                    double v = prev.fy * qy / qz + prev.cy;
                    if (u < 1 || v < 1 || u >= prev.w - 2 || v >= prev.h - 2) {
                        continue;
                    }
                    if (geoWeight > 0) {
                        // shape: distance of the point from the previous frame's surface at the same place
                        int kk = (int) (v + 0.5) * prev.w + (int) (u + 0.5);
                        float zp = prev.depth[kk];
                        float nx = prev.normals[3 * kk];
                        if (zp > 0 && !Float.isNaN(nx)) {
                            float ny = prev.normals[3 * kk + 1];
                            float nz = prev.normals[3 * kk + 2];
                            double sx = ((int) (u + 0.5) - prev.cx) * zp / prev.fx;
                            double sy = ((int) (v + 0.5) - prev.cy) * zp / prev.fy;
                            double rg = nx * (qx - sx) + ny * (qy - sy) + nz * (qz - zp);
                            double arg = Math.abs(rg);
                            if (arg < GEO_MAX_MM) {
                                j[0] = qy * nz - qz * ny;
                                j[1] = qz * nx - qx * nz;
                                j[2] = qx * ny - qy * nx;
                                j[3] = nx;
                                j[4] = ny;
                                j[5] = nz;
                                double wg = geoWeight * (arg <= GEO_HUBER_MM ? 1 : GEO_HUBER_MM / arg);
                                int n = 0;
                                for (int a = 0; a < 6; a++) {
                                    double wa = wg * j[a];
                                    for (int b = a; b < 6; b++) {
                                        acc[n++] += wa * j[b];
                                    }
                                    acc[21 + a] += wa * rg;
                                }
                                acc[36]++;
                            }
                        }
                    }
                    if (!textured) {
                        continue;
                    }
                    int iu = (int) u;
                    int iv = (int) v;
                    float fu = (float) (u - iu);
                    float fv = (float) (v - iv);
                    int k = iv * prev.w + iu;
                    double ip = bilinear(prev.gray, k, prev.w, fu, fv);
                    double gxp = bilinear(prev.gx, k, prev.w, fu, fv);
                    double gyp = bilinear(prev.gy, k, prev.w, fu, fv);
                    double ic = cur.gray[i];
                    double r = ip - (light[0] * ic + light[1]);
                    // d(intensity)/d(point in previous camera)
                    double jx = gxp * prev.fx / qz;
                    double jy = gyp * prev.fy / qz;
                    double jz = -(jx * qx + jy * qy) / qz;
                    // rotation part: q x J; translation part: J
                    j[0] = qy * jz - qz * jy;
                    j[1] = qz * jx - qx * jz;
                    j[2] = qx * jy - qy * jx;
                    j[3] = jx;
                    j[4] = jy;
                    j[5] = jz;
                    double ar = Math.abs(r);
                    double w = ar <= HUBER ? 1 : HUBER / ar;
                    int n = 0;
                    for (int a = 0; a < 6; a++) {
                        double wa = w * j[a];
                        for (int b = a; b < 6; b++) {
                            acc[n++] += wa * j[b];
                        }
                        acc[21 + a] += wa * r;
                    }
                    acc[27] += w * r * r;
                    acc[28]++;
                    acc[29] += w;
                    if (ar <= HUBER) {
                        acc[30]++;
                    }
                    acc[31] += w * ic;
                    acc[32] += w * ip;
                    acc[33] += w * ic * ic;
                    acc[34] += w * ic * ip;
                    acc[35] += w;
                }
            }
            return acc;
        }).reduce(new double[37], (a, b) -> {
            double[] s = new double[37];
            for (int i = 0; i < 37; i++) {
                s[i] = a[i] + b[i];
            }
            return s;
        });
    }

    private static double bilinear(float[] img, int k, int w, float fu, float fv) {
        float a = img[k] + (img[k + 1] - img[k]) * fu;
        float b = img[k + w] + (img[k + w + 1] - img[k + w]) * fu;
        return a + (b - a) * fv;
    }
}
