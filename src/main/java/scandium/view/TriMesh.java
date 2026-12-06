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
package scandium.view;

import java.util.Arrays;

/**
 * Indexed triangle mesh (mm) with per-vertex normals and optional per-vertex colours, as shown in
 * the model viewer. A point cloud is a mesh without triangles.
 */
public final class TriMesh {

    public final float[] v;      // xyz per vertex
    public final float[] n;      // unit normal per vertex (may be all zero for points without normals)
    public final int[] rgb;      // colour per vertex, or null for the default material
    public final int[] tri;      // 3 vertex indices per triangle (empty for a point cloud)
    public final int vertexCount;

    public TriMesh(float[] v, float[] n, int[] rgb, int[] tri) {
        this.v = v;
        this.vertexCount = v.length / 3;
        this.tri = tri == null ? new int[0] : tri;
        this.rgb = rgb;
        this.n = n != null ? n : (this.tri.length > 0 ? vertexNormals(v, this.tri) : new float[v.length]);
    }

    public int triangleCount() {
        return tri.length / 3;
    }

    public boolean isPointCloud() {
        return tri.length == 0;
    }

    /** Axis-aligned bounds: {minX, minY, minZ, maxX, maxY, maxZ}. */
    public float[] bounds() {
        float[] b = {Float.MAX_VALUE, Float.MAX_VALUE, Float.MAX_VALUE, -Float.MAX_VALUE, -Float.MAX_VALUE, -Float.MAX_VALUE};
        for (int i = 0; i < vertexCount; i++) {
            for (int a = 0; a < 3; a++) {
                float c = v[3 * i + a];
                b[a] = Math.min(b[a], c);
                b[a + 3] = Math.max(b[a + 3], c);
            }
        }
        return b;
    }

    /** Area-weighted vertex normals from the triangles. */
    static float[] vertexNormals(float[] v, int[] tri) {
        var n = new float[v.length];
        for (int t = 0; t < tri.length; t += 3) {
            int a = 3 * tri[t];
            int b = 3 * tri[t + 1];
            int c = 3 * tri[t + 2];
            float ux = v[b] - v[a];
            float uy = v[b + 1] - v[a + 1];
            float uz = v[b + 2] - v[a + 2];
            float wx = v[c] - v[a];
            float wy = v[c + 1] - v[a + 1];
            float wz = v[c + 2] - v[a + 2];
            float nx = uy * wz - uz * wy;
            float ny = uz * wx - ux * wz;
            float nz = ux * wy - uy * wx;
            for (int k : new int[]{a, b, c}) {
                n[k] += nx;
                n[k + 1] += ny;
                n[k + 2] += nz;
            }
        }
        for (int i = 0; i < n.length; i += 3) {
            float l = (float) Math.sqrt(n[i] * n[i] + n[i + 1] * n[i + 1] + n[i + 2] * n[i + 2]);
            if (l > 0) {
                n[i] /= l;
                n[i + 1] /= l;
                n[i + 2] /= l;
            }
        }
        return n;
    }

    /**
     * Builds an indexed mesh from a triangle soup (as in STL), merging identical vertex positions so
     * that shading is smooth across triangles.
     */
    public static TriMesh fromSoup(float[] soup) {
        int nv = soup.length / 3;
        int cap = Integer.highestOneBit(Math.max(16, nv)) << 2;
        var keys = new long[cap];
        var ids = new int[cap];
        Arrays.fill(ids, -1);
        int mask = cap - 1;
        var v = new float[soup.length];
        var tri = new int[nv];
        int count = 0;
        for (int i = 0; i < nv; i++) {
            float x = soup[3 * i];
            float y = soup[3 * i + 1];
            float z = soup[3 * i + 2];
            long h = Float.floatToIntBits(x) * 0x9E3779B97F4A7C15L ^ Float.floatToIntBits(y) * 0xC2B2AE3D27D4EB4FL
                    ^ Float.floatToIntBits(z) * 0x165667B19E3779F9L;
            int s = (int) (h >>> 33) & mask;
            int found = -1;
            while (ids[s] >= 0) {
                int j = ids[s];
                if (keys[s] == h && v[3 * j] == x && v[3 * j + 1] == y && v[3 * j + 2] == z) {
                    found = j;
                    break;
                }
                s = (s + 1) & mask;
            }
            if (found < 0) {
                found = count++;
                v[3 * found] = x;
                v[3 * found + 1] = y;
                v[3 * found + 2] = z;
                keys[s] = h;
                ids[s] = found;
            }
            tri[i] = found;
        }
        return new TriMesh(Arrays.copyOf(v, count * 3), null, null, tri);
    }
}
