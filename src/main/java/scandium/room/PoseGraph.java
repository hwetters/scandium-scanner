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

import scandium.recon.Mat4;

/**
 * Keyframe poses linked by measured relative motions (from tracking and from loop closures).
 * {@link #optimize} moves all poses so that every measured motion is matched as well as possible
 * at once, which spreads the drift that tracking accumulated around a loop over the whole loop.
 *
 * <p>Poses are camera-to-world transforms (row-major 4x4, mm). An edge (i, j, Z) says that pose j
 * seen from pose i is Z, i.e. inverse(T_i) * T_j = Z.
 */
final class PoseGraph {

    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    private record Edge(int i, int j, double[] z, double weight) {
    }

    /** Expected accuracy of one measured motion: 0.3 degrees and 5 mm. */
    private static final double SIGMA_ROT = Math.toRadians(0.3);
    private static final double SIGMA_MM = 5;

    private final List<double[]> poses = new ArrayList<>();
    private final List<Edge> edges = new ArrayList<>();

    int add(double[] pose) {
        poses.add(pose.clone());
        return poses.size() - 1;
    }

    double[] pose(int i) {
        return poses.get(i);
    }

    int size() {
        return poses.size();
    }

    void addEdge(int i, int j, double[] relative, double weight) {
        edges.add(new Edge(i, j, relative.clone(), weight));
    }

    /**
     * Error of an edge as a 6-vector (rotation vector in radians, translation in mm) of the
     * motion left over between measured and current relative pose; zero when they agree.
     */
    private static double[] error(double[] ti, double[] tj, double[] z) {
        double[] d = Mat4.mul(Mat4.inverseRigid(z), Mat4.mul(Mat4.inverseRigid(ti), tj));
        double[] r = rotationVector(d);
        return new double[]{r[0], r[1], r[2], d[3], d[7], d[11]};
    }

    static double[] rotationVector(double[] m) {
        double c = Math.clamp((m[0] + m[5] + m[10] - 1) / 2, -1.0, 1.0);
        double a = Math.acos(c);
        double vx = m[9] - m[6];
        double vy = m[2] - m[8];
        double vz = m[4] - m[1];
        double f = a < 1e-9 ? 0.5 : a / (2 * Math.sin(a));
        return new double[]{vx * f, vy * f, vz * f};
    }

    /** Applies a small change (rotation vector, translation) on the right: T * exp(delta). */
    private static double[] perturb(double[] t, double[] delta, int offset) {
        return Mat4.mul(t, Mat4.fromTwist(new double[]{delta[offset], delta[offset + 1], delta[offset + 2],
                delta[offset + 3], delta[offset + 4], delta[offset + 5]}));
    }

    /** Gauss-Newton with numeric derivatives; the first pose stays fixed. Returns the final total error. */
    double optimize(int iterations) {
        int n = poses.size() - 1; // pose 0 is fixed
        if (n <= 0 || edges.isEmpty()) {
            return 0;
        }
        double[] w6 = {1 / (SIGMA_ROT * SIGMA_ROT), 1 / (SIGMA_ROT * SIGMA_ROT), 1 / (SIGMA_ROT * SIGMA_ROT),
                1 / (SIGMA_MM * SIGMA_MM), 1 / (SIGMA_MM * SIGMA_MM), 1 / (SIGMA_MM * SIGMA_MM)};
        double[] eps = {1e-6, 1e-6, 1e-6, 1e-3, 1e-3, 1e-3};
        double total = 0;
        for (int it = 0; it < iterations; it++) {
            int dim = 6 * n;
            double[] h = new double[dim * dim];
            double[] b = new double[dim];
            total = 0;
            for (Edge e : edges) {
                double[] ti = poses.get(e.i());
                double[] tj = poses.get(e.j());
                double[] r = error(ti, tj, e.z());
                // Jacobians d(error)/d(change of pose i) and d(error)/d(change of pose j), numerically
                double[][] ji = new double[6][];
                double[][] jj = new double[6][];
                for (int k = 0; k < 6; k++) {
                    double[] d = new double[6];
                    d[k] = eps[k];
                    double[] ri = error(perturb(ti, d, 0), tj, e.z());
                    double[] rj = error(ti, perturb(tj, d, 0), e.z());
                    ji[k] = new double[6];
                    jj[k] = new double[6];
                    for (int m = 0; m < 6; m++) {
                        ji[k][m] = (ri[m] - r[m]) / eps[k];
                        jj[k][m] = (rj[m] - r[m]) / eps[k];
                    }
                }
                for (int m = 0; m < 6; m++) {
                    total += e.weight() * w6[m] * r[m] * r[m];
                }
                int[] idx = {e.i() - 1, e.j() - 1};
                double[][][] jac = {ji, jj};
                for (int a = 0; a < 2; a++) {
                    if (idx[a] < 0) {
                        continue;
                    }
                    for (int ka = 0; ka < 6; ka++) {
                        int row = 6 * idx[a] + ka;
                        for (int m = 0; m < 6; m++) {
                            b[row] -= e.weight() * w6[m] * jac[a][ka][m] * r[m];
                        }
                        for (int c = 0; c < 2; c++) {
                            if (idx[c] < 0) {
                                continue;
                            }
                            for (int kc = 0; kc < 6; kc++) {
                                double s = 0;
                                for (int m = 0; m < 6; m++) {
                                    s += jac[a][ka][m] * w6[m] * jac[c][kc][m];
                                }
                                h[row * dim + 6 * idx[c] + kc] += e.weight() * s;
                            }
                        }
                    }
                }
            }
            for (int k = 0; k < dim; k++) {
                h[k * dim + k] *= 1.0001;
                h[k * dim + k] += 1e-9;
            }
            double[] x = cholesky(h, b, dim);
            if (x == null) {
                break;
            }
            double step = 0;
            for (int i = 1; i <= n; i++) {
                poses.set(i, perturb(poses.get(i), x, 6 * (i - 1)));
            }
            for (double v : x) {
                step = Math.max(step, Math.abs(v));
            }
            if (step < 1e-7) {
                break;
            }
        }
        return total;
    }

    /** Solves the symmetric positive definite system h x = b. */
    private static double[] cholesky(double[] h, double[] b, int n) {
        double[] l = new double[n * n];
        for (int i = 0; i < n; i++) {
            for (int j = 0; j <= i; j++) {
                double s = h[i * n + j];
                for (int k = 0; k < j; k++) {
                    s -= l[i * n + k] * l[j * n + k];
                }
                if (i == j) {
                    if (s <= 0) {
                        return null;
                    }
                    l[i * n + i] = Math.sqrt(s);
                } else {
                    l[i * n + j] = s / l[j * n + j];
                }
            }
        }
        double[] y = new double[n];
        for (int i = 0; i < n; i++) {
            double s = b[i];
            for (int k = 0; k < i; k++) {
                s -= l[i * n + k] * y[k];
            }
            y[i] = s / l[i * n + i];
        }
        double[] x = new double[n];
        for (int i = n - 1; i >= 0; i--) {
            double s = y[i];
            for (int k = i + 1; k < n; k++) {
                s -= l[k * n + i] * x[k];
            }
            x[i] = s / l[i * n + i];
        }
        return x;
    }
}
