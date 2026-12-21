package ftcsim.cad;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** Mass properties, principal axes, collision boxes and simplification of triangle meshes. */
public final class MeshMath {
    private MeshMath() {
    }

    // ---- mass properties ------------------------------------------------------------------------

    /** Volume, center of mass and inertia tensor (per unit density, about the center of mass). */
    public record MassProps(double volume, double[] com, double[] inertia) {
        static final MassProps EMPTY = new MassProps(0, new double[3], new double[9]);

        /** The same body with mass {@code mass} instead of its density-1 mass. */
        public double[] inertiaForMass(double mass) {
            return volume <= 0 ? new double[9] : Geom3.scale(inertia, mass / volume);
        }
    }

    /**
     * Mass properties of a closed mesh by summing signed tetrahedra to the middle of its bounds. A
     * part whose triangles face inward counts as positive anyway. For a closed mesh the point the
     * tetrahedra meet at doesn't matter; for an open one (a sheet, a face the tessellation left out)
     * the result is approximate, but taken about its own middle it is about its own size: about the
     * origin, a sheet far from it came out as a large solid.
     */
    public static MassProps massProps(MeshPart part) {
        float[] p = part.positions();
        int[] ix = part.indices();
        double[] bounds = part.bounds();
        double[] mid = MeshPart.isEmpty(bounds) ? new double[3]
                : new double[]{(bounds[0] + bounds[3]) / 2, (bounds[1] + bounds[4]) / 2, (bounds[2] + bounds[5]) / 2};
        double vol = 0;
        double[] first = new double[3];
        double[] second = new double[9];   // ∫ x x^T dV, x from mid
        for (int t = 0; t < ix.length; t += 3) {
            double[] a = Geom3.sub(vertex(p, ix[t]), mid), b = Geom3.sub(vertex(p, ix[t + 1]), mid), c = Geom3.sub(vertex(p, ix[t + 2]), mid);
            double v = Geom3.dot(a, Geom3.cross(b, c)) / 6.0;
            vol += v;
            for (int k = 0; k < 3; k++) first[k] += v * (a[k] + b[k] + c[k]) / 4.0;
            double[] s = {a[0] + b[0] + c[0], a[1] + b[1] + c[1], a[2] + b[2] + c[2]};
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    second[i * 3 + j] += v / 20.0 * (a[i] * a[j] + b[i] * b[j] + c[i] * c[j] + s[i] * s[j]);
                }
            }
        }
        if (vol < 0) {
            vol = -vol;
            for (int k = 0; k < 3; k++) first[k] = -first[k];
            for (int k = 0; k < 9; k++) second[k] = -second[k];
        }
        if (vol < 1e-12) return MassProps.EMPTY;
        double[] com = Geom3.scale(first, 1 / vol);
        // Covariance about the center of mass, then inertia = tr(C) I - C.
        double[] cov = new double[9];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) cov[i * 3 + j] = second[i * 3 + j] - vol * com[i] * com[j];
        return new MassProps(vol, Geom3.add(com, mid), covarianceToInertia(cov));
    }

    /** Combines bodies (each with its own mass) into one: total mass, center of mass, inertia about it. */
    public static double[][] combine(List<double[]> masses, List<double[]> coms, List<double[]> inertias) {
        double m = 0;
        double[] c = new double[3];
        for (int i = 0; i < masses.size(); i++) {
            m += masses.get(i)[0];
            c = Geom3.add(c, Geom3.scale(coms.get(i), masses.get(i)[0]));
        }
        if (m <= 0) return new double[][]{{0}, new double[3], new double[9]};
        c = Geom3.scale(c, 1 / m);
        double[] inertia = new double[9];
        for (int i = 0; i < masses.size(); i++) {
            double mi = masses.get(i)[0];
            double[] d = Geom3.sub(coms.get(i), c);
            double[] in = inertias.get(i);
            for (int k = 0; k < 9; k++) inertia[k] += in[k];
            // parallel axis: m (|d|² I - d dᵀ)
            double dd = Geom3.dot(d, d);
            for (int r = 0; r < 3; r++) {
                for (int s = 0; s < 3; s++) {
                    inertia[r * 3 + s] += mi * ((r == s ? dd : 0) - d[r] * d[s]);
                }
            }
        }
        return new double[][]{{m}, c, inertia};
    }

    /** A solid box's inertia (row-major, about its center, box axes). */
    public static double[] boxInertia(double mass, double sx, double sy, double sz) {
        return new double[]{mass * (sy * sy + sz * sz) / 12, 0, 0, 0, mass * (sx * sx + sz * sz) / 12, 0, 0, 0, mass * (sx * sx + sy * sy) / 12};
    }

    private static double[] covarianceToInertia(double[] cov) {
        double tr = cov[0] + cov[4] + cov[8];
        double[] in = new double[9];
        for (int i = 0; i < 9; i++) in[i] = -cov[i];
        in[0] += tr;
        in[4] += tr;
        in[8] += tr;
        return in;
    }

    private static double[] vertex(float[] p, int i) {
        return new double[]{p[i * 3], p[i * 3 + 1], p[i * 3 + 2]};
    }

    // ---- principal axes ---------------------------------------------------------------------------

    /** A part's centroid (area-weighted) and principal directions, longest spread first. */
    public record Axes(double[] center, double[] rotation, double[] spread) {
        public double[] axis(int k) {
            return new double[]{rotation[k], rotation[3 + k], rotation[6 + k]};
        }
    }

    /** Principal axes of the surface of {@code triangles} (vertex indices into {@code p}). */
    public static Axes principalAxes(float[] p, int[] triangles) {
        double area = 0;
        double[] c = new double[3];
        double[] m2 = new double[9];
        for (int t = 0; t < triangles.length; t += 3) {
            double[] a = vertex(p, triangles[t]), b = vertex(p, triangles[t + 1]), d = vertex(p, triangles[t + 2]);
            double ar = Geom3.norm(Geom3.cross(Geom3.sub(b, a), Geom3.sub(d, a))) / 2;
            if (ar <= 0) continue;
            double[] g = Geom3.scale(Geom3.add(Geom3.add(a, b), d), 1 / 3.0);
            area += ar;
            c = Geom3.add(c, Geom3.scale(g, ar));
            // second moment of a triangle: A/12 (Σ v vᵀ + 9 g gᵀ)
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    m2[i * 3 + j] += ar / 12 * (a[i] * a[j] + b[i] * b[j] + d[i] * d[j] + 9 * g[i] * g[j]);
                }
            }
        }
        if (area <= 0) {
            double[] b = new MeshPart("", 0, p, triangles).bounds();
            return new Axes(new double[]{(b[0] + b[3]) / 2, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2}, Geom3.IDENTITY.clone(), new double[3]);
        }
        c = Geom3.scale(c, 1 / area);
        double[] cov = new double[9];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) cov[i * 3 + j] = m2[i * 3 + j] / area - c[i] * c[j];
        double[] vals = new double[3];
        double[] rot = Geom3.eigenSymmetric(cov, vals);
        return new Axes(c, rot, vals);
    }

    /**
     * The axis a part turns or slides along: a shaft or rail's long axis, or a disk's (a servo
     * horn, a gear) short axis. Returns {point, unit direction}.
     */
    public static double[][] partAxis(MeshPart part) {
        Axes ax = principalAxes(part.positions(), part.indices());
        double[] s = ax.spread();
        double s0 = Math.max(s[0], 1e-12), s1 = Math.max(s[1], 1e-12), s2 = Math.max(s[2], 1e-12);
        boolean rod = s0 / s1 >= s1 / s2;
        double[] dir = ax.axis(rod ? 0 : 2);
        return new double[][]{ax.center(), dir};
    }

    // ---- collision boxes --------------------------------------------------------------------------

    /** An oriented box: center, rotation (box axes as columns) and full edge lengths. */
    public record Box(double[] center, double[] rotation, double[] size) {
        public double volume() {
            return size[0] * size[1] * size[2];
        }
    }

    /**
     * Boxes that cover a part: one oriented box when it fits the part well, or smaller boxes for
     * the pieces of a bent or curved part (an intake ramp, a hood), so balls can still go where
     * the real part leaves room.
     */
    public static List<Box> fitBoxes(MeshPart part, double minThickness) {
        List<Box> out = new ArrayList<>();
        int[] tris = new int[part.indices().length / 3];
        for (int i = 0; i < tris.length; i++) tris[i] = i;
        fit(part.positions(), part.indices(), tris, minThickness, 0, out);
        return out;
    }

    /** How many times a part may be cut in two (so at most 2^4 = 16 boxes per part). */
    private static final int MAX_SPLIT_DEPTH = 4;
    /** A cut is kept when its two boxes together are at most this share of the whole box. */
    private static final double SPLIT_GAIN = 0.7;
    /** Where the cuts are tried, as a share of the part's triangles along each axis. */
    private static final double[] SPLIT_AT = {0.25, 0.5, 0.75};

    private static void fit(float[] p, int[] ix, int[] tris, double minThickness, int depth, List<Box> out) {
        int[] sub = new int[tris.length * 3];
        for (int i = 0; i < tris.length; i++) System.arraycopy(ix, tris[i] * 3, sub, i * 3, 3);
        Box box = principalBox(p, sub, minThickness);
        if (depth < MAX_SPLIT_DEPTH && tris.length >= 8) {
            // Try cutting the part across each of its box's axes, a quarter, half and three
            // quarters of the way through its triangles, and keep the cut whose two boxes hug it
            // best, if they are clearly smaller than the whole box. A part shaped like an L or a
            // frame (a bar across the top with a leg down one side) comes apart at its corner this
            // way; cutting only across its longest side would leave a smaller L, and one box
            // around an L fills the empty corner, which then collides with what the part misses.
            int[] bestLeft = null, bestRight = null;
            double bestVolume = SPLIT_GAIN * box.volume();
            double[] keys = new double[tris.length];
            Integer[] order = new Integer[tris.length];
            for (int k = 0; k < 3; k++) {
                double[] axis = {box.rotation()[k], box.rotation()[3 + k], box.rotation()[6 + k]};
                for (int i = 0; i < tris.length; i++) {
                    int t = tris[i];
                    double[] g = Geom3.scale(Geom3.add(Geom3.add(vertex(p, ix[t * 3]), vertex(p, ix[t * 3 + 1])), vertex(p, ix[t * 3 + 2])), 1 / 3.0);
                    keys[i] = Geom3.dot(g, axis);
                    order[i] = i;
                }
                Arrays.sort(order, (a, b) -> Double.compare(keys[a], keys[b]));
                for (double cut : SPLIT_AT) {
                    int n = Math.max(4, Math.min(tris.length - 4, (int) Math.round(cut * tris.length)));
                    int[] left = new int[n], right = new int[tris.length - n];
                    for (int i = 0; i < n; i++) left[i] = tris[order[i]];
                    for (int i = n; i < tris.length; i++) right[i - n] = tris[order[i]];
                    // Each half gets its own box: measured along the whole box's axes instead, the
                    // halves of a part whose box is diagonal look no smaller, and no cut is kept.
                    double v = principalBox(p, gather(ix, left), minThickness).volume()
                            + principalBox(p, gather(ix, right), minThickness).volume();
                    if (v < bestVolume) {
                        bestVolume = v;
                        bestLeft = left;
                        bestRight = right;
                    }
                }
            }
            if (bestLeft != null) {
                fit(p, ix, bestLeft, minThickness, depth + 1, out);
                fit(p, ix, bestRight, minThickness, depth + 1, out);
                return;
            }
        }
        // Whether to split is judged on the quick boxes; the box kept is fitted closely.
        Box fitted = obb(p, sub, minThickness);
        Box square = boxAlong(p, sub, Geom3.IDENTITY, minThickness);
        if (reachesPast(fitted, square)) {
            // The smallest box around an odd shape (a wedge-shaped ramp, a bent panel) can be
            // diagonal with its corners well past the piece itself: below the floor, holding the
            // robot up off its wheels, or out of its side. Cut the piece in two along its longest
            // side and fit each half, or take its square box when it can't be cut any further.
            if (depth < MAX_SPLIT_DEPTH && tris.length >= 8) {
                // Across whichever side's middle leaves the two halves the smallest square boxes:
                // a wedge comes apart along its slope, into a staircase that hugs it.
                int[] bestLeft = null, bestRight = null;
                double bestVolume = Double.MAX_VALUE;
                double[] keys = new double[tris.length];
                Integer[] order = new Integer[tris.length];
                for (int axis = 0; axis < 3; axis++) {
                    for (int i = 0; i < tris.length; i++) {
                        int t = tris[i];
                        keys[i] = p[ix[t * 3] * 3 + axis] + p[ix[t * 3 + 1] * 3 + axis] + p[ix[t * 3 + 2] * 3 + axis];
                        order[i] = i;
                    }
                    Arrays.sort(order, (a, b) -> Double.compare(keys[a], keys[b]));
                    int n = tris.length / 2;
                    int[] left = new int[n], right = new int[tris.length - n];
                    for (int i = 0; i < n; i++) left[i] = tris[order[i]];
                    for (int i = n; i < tris.length; i++) right[i - n] = tris[order[i]];
                    double v = boxAlong(p, gather(ix, left), Geom3.IDENTITY, minThickness).volume()
                            + boxAlong(p, gather(ix, right), Geom3.IDENTITY, minThickness).volume();
                    if (v < bestVolume) {
                        bestVolume = v;
                        bestLeft = left;
                        bestRight = right;
                    }
                }
                fit(p, ix, bestLeft, minThickness, depth + 1, out);
                fit(p, ix, bestRight, minThickness, depth + 1, out);
                return;
            }
            fitted = square;
        }
        out.add(fitted);
    }

    /** How far a box may reach past its piece's own (axis-aligned) bounds. */
    private static final double MAX_REACH_PAST_M = 0.005;

    /** Whether box {@code b}'s corners reach more than {@link #MAX_REACH_PAST_M} past {@code bounds}' sides. */
    private static boolean reachesPast(Box b, Box bounds) {
        double[] r = b.rotation(), s = b.size();
        for (int k = 0; k < 3; k++) {
            double ext = 0;
            for (int j = 0; j < 3; j++) ext += Math.abs(r[k * 3 + j]) * s[j] / 2;
            double lo = bounds.center()[k] - bounds.size()[k] / 2, hi = bounds.center()[k] + bounds.size()[k] / 2;
            if (b.center()[k] - ext < lo - MAX_REACH_PAST_M || b.center()[k] + ext > hi + MAX_REACH_PAST_M) return true;
        }
        return false;
    }

    /** The box along the principal axes alone: quick, and good for a long part. */
    private static Box principalBox(float[] p, int[] triangles, double minThickness) {
        return boxAlong(p, triangles, principalAxes(p, triangles).rotation(), minThickness);
    }

    private static int[] gather(int[] ix, int[] tris) {
        int[] sub = new int[tris.length * 3];
        for (int i = 0; i < tris.length; i++) System.arraycopy(ix, tris[i] * 3, sub, i * 3, 3);
        return sub;
    }

    /**
     * The oriented bounding box of the vertices the triangles use. It starts along their principal
     * axes, which fit a long part well. A part about as wide as it is tall (a squarish plate) has
     * no clear long axis, and its principal axes can come out diagonal, which makes a box whose
     * corners reach well past the part: a plate flush with the robot's side then gets a box poking
     * out of it. So the box is also turned about each of its axes to the smallest one that holds
     * the part, and the smallest of all is kept.
     */
    public static Box obb(float[] p, int[] triangles, double minThickness) {
        double[] r = principalAxes(p, triangles).rotation();
        Box best = boxAlong(p, triangles, r, minThickness);
        for (int k = 0; k < 3; k++) {
            Box b = turnedToFit(p, triangles, r, k, minThickness);
            if (b != null && b.volume() < best.volume() - 1e-12) best = b;
        }
        return best;
    }

    /**
     * The smallest box with axis {@code k} of {@code r} kept and the other two turned about it:
     * the smallest rectangle around the part seen along that axis, which has a side along an edge
     * of the outline's convex hull. Null when the part is too small to tell.
     */
    private static Box turnedToFit(float[] p, int[] triangles, double[] r, int k, double minThickness) {
        int k1 = (k + 1) % 3, k2 = (k + 2) % 3;
        double[] a = {r[k], r[3 + k], r[6 + k]}, u0 = {r[k1], r[3 + k1], r[6 + k1]}, v0 = {r[k2], r[3 + k2], r[6 + k2]};
        java.util.BitSet seen = new java.util.BitSet(p.length / 3);
        int n = 0;
        for (int i : triangles) if (!seen.get(i)) { seen.set(i); n++; }
        double[] pu = new double[n], pv = new double[n];
        double aLo = Double.MAX_VALUE, aHi = -Double.MAX_VALUE;
        int m = 0;
        for (int i = seen.nextSetBit(0); i >= 0; i = seen.nextSetBit(i + 1)) {
            double x = p[i * 3], y = p[i * 3 + 1], z = p[i * 3 + 2];
            double d = a[0] * x + a[1] * y + a[2] * z;
            aLo = Math.min(aLo, d);
            aHi = Math.max(aHi, d);
            pu[m] = u0[0] * x + u0[1] * y + u0[2] * z;
            pv[m] = v0[0] * x + v0[1] * y + v0[2] * z;
            m++;
        }
        int[] hull = convexHull(pu, pv);
        if (hull.length < 3) return null;
        double bestArea = Double.MAX_VALUE, bestC = 1, bestS = 0;
        double[] bestMid = null, bestSize = null;
        for (int h = 0; h < hull.length; h++) {
            int i = hull[h], j = hull[(h + 1) % hull.length];
            double du = pu[j] - pu[i], dv = pv[j] - pv[i], len = Math.hypot(du, dv);
            if (len < 1e-12) continue;
            double c = du / len, s = dv / len;
            double uLo = Double.MAX_VALUE, uHi = -Double.MAX_VALUE, vLo = Double.MAX_VALUE, vHi = -Double.MAX_VALUE;
            for (int q : hull) {
                double x = c * pu[q] + s * pv[q], y = -s * pu[q] + c * pv[q];
                uLo = Math.min(uLo, x);
                uHi = Math.max(uHi, x);
                vLo = Math.min(vLo, y);
                vHi = Math.max(vHi, y);
            }
            double su = Math.max(minThickness, uHi - uLo), sv = Math.max(minThickness, vHi - vLo);
            if (su * sv < bestArea) {
                bestArea = su * sv;
                bestC = c;
                bestS = s;
                bestMid = new double[]{(uLo + uHi) / 2, (vLo + vHi) / 2};
                bestSize = new double[]{su, sv};
            }
        }
        if (bestMid == null) return null;
        // The turned axes replace columns k1 and k2 (a turn within their plane keeps r a rotation).
        double[] u = Geom3.add(Geom3.scale(u0, bestC), Geom3.scale(v0, bestS));
        double[] v = Geom3.add(Geom3.scale(u0, -bestS), Geom3.scale(v0, bestC));
        double[] rot = r.clone();
        for (int row = 0; row < 3; row++) {
            rot[row * 3 + k1] = u[row];
            rot[row * 3 + k2] = v[row];
        }
        double[] size = new double[3];
        size[k] = Math.max(minThickness, aHi - aLo);
        size[k1] = bestSize[0];
        size[k2] = bestSize[1];
        double[] center = Geom3.add(Geom3.add(Geom3.scale(a, (aLo + aHi) / 2), Geom3.scale(u, bestMid[0])), Geom3.scale(v, bestMid[1]));
        return new Box(center, rot, size);
    }

    /** Indices of the convex hull of points (x, y), counter-clockwise (Andrew's monotone chain). */
    private static int[] convexHull(double[] x, double[] y) {
        if (x.length < 3) return new int[0];
        // Points inside the octagon of the outermost points along x, y and the diagonals can't be
        // on the hull: most of a part's vertices, so the sort below has far fewer to order.
        // Directions 0..7 counter-clockwise: +x, +x+y, +y, -x+y, -x, -x-y, -y, +x-y.
        int[] ext = new int[8];
        double[] best = new double[8];
        java.util.Arrays.fill(best, -Double.MAX_VALUE);
        for (int i = 0; i < x.length; i++) {
            double a = x[i], b = y[i];
            if (a > best[0]) { best[0] = a; ext[0] = i; }
            if (a + b > best[1]) { best[1] = a + b; ext[1] = i; }
            if (b > best[2]) { best[2] = b; ext[2] = i; }
            if (b - a > best[3]) { best[3] = b - a; ext[3] = i; }
            if (-a > best[4]) { best[4] = -a; ext[4] = i; }
            if (-a - b > best[5]) { best[5] = -a - b; ext[5] = i; }
            if (-b > best[6]) { best[6] = -b; ext[6] = i; }
            if (a - b > best[7]) { best[7] = a - b; ext[7] = i; }
        }
        int[] keep = new int[x.length];
        int n = 0;
        for (int i = 0; i < x.length; i++) {
            boolean inside = true;
            for (int d = 0; d < 8 && inside; d++) {
                int a = ext[d], b = ext[(d + 1) % 8];
                if (a == b) continue;
                inside = cross(x, y, a, b, i) > 0;   // strictly left of each edge, counter-clockwise
            }
            if (!inside) keep[n++] = i;
        }
        if (n < 3) return new int[0];
        Integer[] order = new Integer[n];
        for (int i = 0; i < n; i++) order[i] = keep[i];
        Arrays.sort(order, (i, j) -> x[i] != x[j] ? Double.compare(x[i], x[j]) : Double.compare(y[i], y[j]));
        int[] h = new int[2 * n];
        int k = 0;
        for (int t = 0; t < n; t++) {
            int i = order[t];
            while (k >= 2 && cross(x, y, h[k - 2], h[k - 1], i) <= 0) k--;
            h[k++] = i;
        }
        for (int t = n - 2, lower = k + 1; t >= 0; t--) {
            int i = order[t];
            while (k >= lower && cross(x, y, h[k - 2], h[k - 1], i) <= 0) k--;
            h[k++] = i;
        }
        return Arrays.copyOf(h, Math.max(0, k - 1));
    }

    private static double cross(double[] x, double[] y, int o, int a, int b) {
        return (x[a] - x[o]) * (y[b] - y[o]) - (y[a] - y[o]) * (x[b] - x[o]);
    }

    /** The box around the vertices the triangles use, along the axes of rotation {@code r}. */
    private static Box boxAlong(float[] p, int[] triangles, double[] r, double minThickness) {
        double[] lo = {Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE};
        double[] hi = {-Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
        for (int i : triangles) {
            double x = p[i * 3], y = p[i * 3 + 1], z = p[i * 3 + 2];
            for (int k = 0; k < 3; k++) {
                double d = r[k] * x + r[3 + k] * y + r[6 + k] * z;
                lo[k] = Math.min(lo[k], d);
                hi[k] = Math.max(hi[k], d);
            }
        }
        double[] size = new double[3];
        double[] mid = new double[3];
        for (int k = 0; k < 3; k++) {
            size[k] = Math.max(minThickness, hi[k] - lo[k]);
            mid[k] = (lo[k] + hi[k]) / 2;
        }
        double[] center = Geom3.mul(r, mid);
        return new Box(center, r, size);
    }

    // ---- simplification --------------------------------------------------------------------------

    /**
     * Vertex clustering: merges vertices that fall in the same {@code cell}-sized grid cube and
     * drops triangles that collapse. Good enough for the webcam renderer, which only needs the
     * silhouette and colors of other robots.
     */
    /** A triangle's corners, smallest first: equal for the same triangle whatever its winding. */
    private record Corners(int lo, int mid, int hi) {
    }

    public static MeshPart simplify(MeshPart part, double cell) {
        float[] p = part.positions();
        int[] ix = part.indices();
        Map<Long, Integer> cells = new HashMap<>();
        int[] remap = new int[p.length / 3];
        List<float[]> sums = new ArrayList<>();
        List<Integer> counts = new ArrayList<>();
        for (int i = 0; i < remap.length; i++) {
            long cx = (long) Math.floor(p[i * 3] / cell), cy = (long) Math.floor(p[i * 3 + 1] / cell), cz = (long) Math.floor(p[i * 3 + 2] / cell);
            long key = (cx & 0x1fffff) | ((cy & 0x1fffff) << 21) | ((cz & 0x1fffff) << 42);
            Integer id = cells.get(key);
            if (id == null) {
                id = sums.size();
                cells.put(key, id);
                sums.add(new float[3]);
                counts.add(0);
            }
            float[] s = sums.get(id);
            s[0] += p[i * 3];
            s[1] += p[i * 3 + 1];
            s[2] += p[i * 3 + 2];
            counts.set(id, counts.get(id) + 1);
            remap[i] = id;
        }
        float[] pos = new float[sums.size() * 3];
        for (int i = 0; i < sums.size(); i++) {
            float n = counts.get(i);
            pos[i * 3] = sums.get(i)[0] / n;
            pos[i * 3 + 1] = sums.get(i)[1] / n;
            pos[i * 3 + 2] = sums.get(i)[2] / n;
        }
        int[] out = new int[ix.length];
        int n = 0;
        java.util.Set<Corners> seen = new java.util.HashSet<>();
        for (int t = 0; t < ix.length; t += 3) {
            int a = remap[ix[t]], b = remap[ix[t + 1]], c = remap[ix[t + 2]];
            if (a == b || b == c || a == c) continue;
            // drop exact duplicates (same three corners in any order)
            int lo = Math.min(a, Math.min(b, c)), hi = Math.max(a, Math.max(b, c)), mid = a + b + c - lo - hi;
            if (!seen.add(new Corners(lo, mid, hi))) continue;
            out[n++] = a;
            out[n++] = b;
            out[n++] = c;
        }
        return new MeshPart(part.path(), part.rgb(), pos, Arrays.copyOf(out, n));
    }
}
