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

import java.util.stream.IntStream;

/** Point-to-plane ICP (Gauss-Newton on a linearised rigid motion), parallel over source points. */
public final class Icp {

    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    public record Result(double[] transform, double rms, double overlap, int iterations, int dotMatches) {
    }

    private Icp() {
    }

    /**
     * Finds T so that T * src lies on target.
     *
     * @param init        initial guess
     * @param maxDist     initial correspondence distance (mm); shrinks towards minDist
     * @param minDist     final correspondence distance (mm)
     */
    public static Result align(ScanCloud src, ScanCloud target, SpatialHash targetIndex, double[] init,
                               int maxIterations, double maxDist, double minDist) {
        return align(src, target, targetIndex, init, maxIterations, maxDist, minDist, null, null, 0, 0);
    }

    /**
     * As above, plus point-to-point terms pairing the frame's marker dots (srcDots, camera frame)
     * with the nearest dots of {@code dotMap} (model frame) within {@code dotDist} mm. Each matched dot
     * counts {@code dotWeight} times. Dots pin down the rotation about the turntable axis, which the
     * surface of a roughly round object barely constrains.
     */
    public static Result align(ScanCloud src, ScanCloud target, SpatialHash targetIndex, double[] init,
                               int maxIterations, double maxDist, double minDist,
                               float[] srcDots, DotMap dotMap, double dotWeight, double dotDist) {
        int dotMatches = 0;
        double[] t = init.clone();
        double dist = maxDist;
        double rms = Double.NaN;
        double overlap = 0;
        int it = 0;
        for (; it < maxIterations; it++) {
            final double[] cur = t;
            final float md = (float) dist;
            // per-thread accumulation of the 6x6 normal equations: [AtA (21 upper), Atb (6), sum r^2, n]
            double[] acc = IntStream.range(0, src.count).parallel().collect(
                    () -> new double[29],
                    (a, i) -> accumulate(a, src, target, targetIndex, cur, md, i),
                    (a, b) -> {
                        for (int k = 0; k < a.length; k++) {
                            a[k] += b[k];
                        }
                    });
            int n = (int) acc[28];
            overlap = src.count == 0 ? 0 : n / (double) src.count;
            if (n < 50) {
                break;
            }
            rms = Math.sqrt(acc[27] / n);
            if (srcDots != null && dotMap != null && dotMap.size() > 0) {
                dotMatches = addDots(acc, srcDots, dotMap, cur, dotWeight, dotDist);
            }
            var ata = new double[36];
            int k = 0;
            for (int r = 0; r < 6; r++) {
                for (int c = r; c < 6; c++) {
                    ata[r * 6 + c] = acc[k];
                    ata[c * 6 + r] = acc[k];
                    k++;
                }
            }
            var atb = new double[6];
            System.arraycopy(acc, 21, atb, 0, 6);
            double[] x = Mat4.solve(ata, atb, 6);
            if (x == null) {
                break;
            }
            t = Mat4.mul(Mat4.fromTwist(x), t);
            dist = Math.max(minDist, dist * 0.85);
            double step = Math.sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) * 50 // ~mm at 50 mm radius
                    + Math.sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
            if (step < 1e-4 && dist <= minDist) {
                it++;
                break;
            }
        }
        return new Result(t, rms, overlap, it, dotMatches);
    }

    /** Adds weighted point-to-point rows for dots; returns the number of matched dots. */
    private static int addDots(double[] a, float[] dots, DotMap map, double[] m, double weight, double maxDist) {
        int matches = 0;
        for (int k = 0; k + 2 < dots.length; k += 3) {
            double sx = dots[k];
            double sy = dots[k + 1];
            double sz = dots[k + 2];
            double px = m[0] * sx + m[1] * sy + m[2] * sz + m[3];
            double py = m[4] * sx + m[5] * sy + m[6] * sz + m[7];
            double pz = m[8] * sx + m[9] * sy + m[10] * sz + m[11];
            int j = map.nearest(px, py, pz, maxDist);
            if (j < 0) {
                continue;
            }
            matches++;
            double[] e = {map.x(j) - px, map.y(j) - py, map.z(j) - pz};
            // displacement w x p + t, rows for x, y, z components
            double[][] rows = {
                {0, pz, -py, 1, 0, 0},
                {-pz, 0, px, 0, 1, 0},
                {py, -px, 0, 0, 0, 1}
            };
            for (int c = 0; c < 3; c++) {
                double[] row = rows[c];
                int q = 0;
                for (int r = 0; r < 6; r++) {
                    for (int cc = r; cc < 6; cc++) {
                        a[q++] += weight * row[r] * row[cc];
                    }
                }
                for (int r = 0; r < 6; r++) {
                    a[21 + r] += weight * row[r] * e[c];
                }
            }
        }
        return matches;
    }

    private static void accumulate(double[] a, ScanCloud src, ScanCloud tgt, SpatialHash index, double[] m,
                                   float maxDist, int i) {
        double sx = src.p[3 * i];
        double sy = src.p[3 * i + 1];
        double sz = src.p[3 * i + 2];
        double px = m[0] * sx + m[1] * sy + m[2] * sz + m[3];
        double py = m[4] * sx + m[5] * sy + m[6] * sz + m[7];
        double pz = m[8] * sx + m[9] * sy + m[10] * sz + m[11];
        int j = index.nearest((float) px, (float) py, (float) pz, maxDist);
        if (j < 0) {
            return;
        }
        double nx = tgt.n[3 * j];
        double ny = tgt.n[3 * j + 1];
        double nz = tgt.n[3 * j + 2];
        // reject pairs whose normals disagree (front vs back surfaces)
        double snx = m[0] * src.n[3 * i] + m[1] * src.n[3 * i + 1] + m[2] * src.n[3 * i + 2];
        double sny = m[4] * src.n[3 * i] + m[5] * src.n[3 * i + 1] + m[6] * src.n[3 * i + 2];
        double snz = m[8] * src.n[3 * i] + m[9] * src.n[3 * i + 1] + m[10] * src.n[3 * i + 2];
        if (snx * nx + sny * ny + snz * nz < 0.5) {
            return;
        }
        double r = (tgt.p[3 * j] - px) * nx + (tgt.p[3 * j + 1] - py) * ny + (tgt.p[3 * j + 2] - pz) * nz;
        // Jacobian row: [p x n, n]
        double[] row = {
            py * nz - pz * ny,
            pz * nx - px * nz,
            px * ny - py * nx,
            nx, ny, nz
        };
        int k = 0;
        for (int rr = 0; rr < 6; rr++) {
            for (int c = rr; c < 6; c++) {
                a[k++] += row[rr] * row[c];
            }
        }
        for (int rr = 0; rr < 6; rr++) {
            a[21 + rr] += row[rr] * r;
        }
        a[27] += r * r;
        a[28] += 1;
    }
}
