using System.Drawing;
using System.Drawing.Imaging;
using System.Numerics;
using System.Runtime.InteropServices;

namespace TruckPilot.App;

/// <summary>A surface finish: its color and how shiny it is (0 = matt, 1 = glossy paint).</summary>
internal readonly record struct MeshMaterial(Color Color, float Gloss);

/// <summary>
/// A 3D model as triangles, in the truck's own coordinates: x = right, y = ahead, z = up, meters, origin on the
/// ground under the truck's reference point. Each corner has a normal so curved surfaces shade smoothly.
/// </summary>
internal sealed class TruckMesh
{
    public readonly List<Vector3> Positions = new(), Normals = new();
    public readonly List<int> Indices = new();              // three per triangle
    public readonly List<byte> TriangleMaterial = new();    // one per triangle
    public readonly List<MeshMaterial> Materials = new();
    /// <summary>Rear lamps to draw on top (red, amber while blinking): center, half width, half height. Left first.</summary>
    public readonly List<(Vector3 Center, float HalfWidth, float HalfHeight)> TailLights = new();
    public string Name = "";

    public (Vector3 Min, Vector3 Max) Bounds()
    {
        var min = new Vector3(float.MaxValue); var max = new Vector3(float.MinValue);
        foreach (var p in Positions) { min = Vector3.Min(min, p); max = Vector3.Max(max, p); }
        return (min, max);
    }

    public byte Material(Color color, float gloss = 0.3f)
    {
        Materials.Add(new MeshMaterial(color, gloss));
        return (byte)(Materials.Count - 1);
    }

    /// <summary>A flat polygon (corners in order) with one normal.</summary>
    public void Face(byte material, params Vector3[] corners)
    {
        var normal = Vector3.Normalize(Vector3.Cross(corners[1] - corners[0], corners[2] - corners[0]));
        int first = Positions.Count;
        foreach (var c in corners) { Positions.Add(c); Normals.Add(normal); }
        for (int i = 1; i + 1 < corners.Length; i++)
        {
            Indices.Add(first); Indices.Add(first + i); Indices.Add(first + i + 1);
            TriangleMaterial.Add(material);
        }
    }

    public void Box(byte material, float x0, float x1, float y0, float y1, float z0, float z1)
    {
        Vector3 P(float x, float y, float z) => new(x, y, z);
        Face(material, P(x0, y0, z0), P(x0, y0, z1), P(x0, y1, z1), P(x0, y1, z0));
        Face(material, P(x1, y0, z0), P(x1, y1, z0), P(x1, y1, z1), P(x1, y0, z1));
        Face(material, P(x0, y0, z0), P(x1, y0, z0), P(x1, y0, z1), P(x0, y0, z1));
        Face(material, P(x0, y1, z0), P(x0, y1, z1), P(x1, y1, z1), P(x1, y1, z0));
        Face(material, P(x0, y0, z1), P(x1, y0, z1), P(x1, y1, z1), P(x0, y1, z1));
        Face(material, P(x0, y0, z0), P(x0, y1, z0), P(x1, y1, z0), P(x1, y0, z0));
    }

    /// <summary>A side profile (y ahead, z up; must bulge outward everywhere) pushed out sideways between x0 and x1.</summary>
    public void Extrude(byte material, float x0, float x1, params (float Y, float Z)[] profile)
    {
        Face(material, profile.Select(p => new Vector3(x0, p.Y, p.Z)).ToArray());
        Face(material, profile.Select(p => new Vector3(x1, p.Y, p.Z)).ToArray());
        for (int i = 0; i < profile.Length; i++)
        {
            var a = profile[i]; var b = profile[(i + 1) % profile.Length];
            Face(material, new Vector3(x0, a.Y, a.Z), new Vector3(x1, a.Y, a.Z), new Vector3(x1, b.Y, b.Z), new Vector3(x0, b.Y, b.Z));
        }
    }

    /// <summary>A wheel: a cylinder lying across the truck, smooth around its tread.</summary>
    public void Wheel(byte tire, byte rim, float xInner, float xOuter, float y, float radius)
    {
        const int n = 20;
        float outward = MathF.Sign(xOuter - xInner);
        for (int i = 0; i < n; i++)
        {
            float a0 = i * MathF.Tau / n, a1 = (i + 1) * MathF.Tau / n;
            Vector3 d0 = new(0, MathF.Cos(a0), MathF.Sin(a0)), d1 = new(0, MathF.Cos(a1), MathF.Sin(a1));
            Vector3 c = new(0, y, radius);
            int first = Positions.Count;
            Positions.Add(c + d0 * radius + new Vector3(xInner, 0, 0)); Normals.Add(d0);
            Positions.Add(c + d0 * radius + new Vector3(xOuter, 0, 0)); Normals.Add(d0);
            Positions.Add(c + d1 * radius + new Vector3(xOuter, 0, 0)); Normals.Add(d1);
            Positions.Add(c + d1 * radius + new Vector3(xInner, 0, 0)); Normals.Add(d1);
            Indices.AddRange([first, first + 1, first + 2, first, first + 2, first + 3]);
            TriangleMaterial.Add(tire); TriangleMaterial.Add(tire);
            foreach (float x in (ReadOnlySpan<float>)[xInner, xOuter])
            {
                Face(tire, new Vector3(x, y, radius) + d0 * radius, new Vector3(x, y, radius) + d1 * radius, new Vector3(x, y, radius) + d1 * radius * 0.62f, new Vector3(x, y, radius) + d0 * radius * 0.62f);
                Face(rim, new Vector3(x + outward * 0.01f, y, radius), new Vector3(x + outward * 0.01f, y, radius) + d0 * radius * 0.62f, new Vector3(x + outward * 0.01f, y, radius) + d1 * radius * 0.62f);
            }
        }
    }

    /// <summary>
    /// The truck shown on screen: a plain European cab-over tractor unit (2.5 m wide, 6 m long, 3.7 m high)
    /// built from a few simple shapes. The game's trucks have their reference point about halfway along,
    /// 3 m behind the front bumper, so the shapes are moved forward to match at the end.
    /// </summary>
    public static TruckMesh BuiltIn()
    {
        var m = new TruckMesh { Name = "tractor" };
        byte paint = m.Material(Color.FromArgb(236, 239, 244), 1f);
        byte frame = m.Material(Color.FromArgb(74, 78, 86), 0.2f);
        byte dark = m.Material(Color.FromArgb(30, 32, 36), 0.1f);
        byte tire = m.Material(Color.FromArgb(24, 25, 28), 0f);
        byte rim = m.Material(Color.FromArgb(150, 155, 164), 0.6f);
        byte glass = m.Material(Color.FromArgb(22, 26, 34), 1f);

        // Recessed rear panel, roof hatch and the two vertical fairing seams.
        byte trim = m.Material(Color.FromArgb(156, 166, 181), 0.35f);
        byte inset = m.Material(Color.FromArgb(208, 215, 225), 0.45f);
        m.Box(trim, -0.55f, 0.55f, 0.39f, 1.26f, 3.72f, 3.75f);
        m.Box(inset, -0.51f, 0.51f, 0.43f, 1.22f, 3.75f, 3.77f);
        m.Box(inset, -0.98f, 0.98f, -0.28f, -0.25f, 1.2f, 3.13f);
        foreach (float x in new[] { -1.08f, 1.08f })
            m.Box(trim, x - 0.035f, x + 0.035f, -0.31f, -0.25f, 1.1f, 3.37f);
        for (int i = 0; i < 5; i++)
            m.Box(trim, -0.89f, 0.89f, -0.30f, -0.28f, 1.58f + i * 0.26f, 1.62f + i * 0.26f);
        // Cab: side profile from the rear wall up over the roof and down the windshield to the bumper
        m.Extrude(paint, -1.25f, 1.25f, (-0.25f, 0.95f), (-0.25f, 3.45f), (0.15f, 3.72f), (1.55f, 3.72f), (2.0f, 3.25f), (2.22f, 1.95f), (2.25f, 0.55f), (1.0f, 0.55f));
        m.Face(glass, new(-1.12f, 2.03f, 3.2f), new(1.12f, 2.03f, 3.2f), new(1.12f, 2.24f, 2.0f), new(-1.12f, 2.24f, 2.0f));      // windshield
        foreach (float side in (ReadOnlySpan<float>)[-1f, 1f])
        {
            m.Face(glass, new(side * 1.26f, 0.95f, 2.15f), new(side * 1.26f, 1.95f, 2.15f), new(side * 1.26f, 1.85f, 3.0f), new(side * 1.26f, 0.95f, 3.0f)); // door window
            m.Box(dark, side * 1.52f - 0.08f, side * 1.52f + 0.08f, 2.0f, 2.14f, 2.05f, 2.85f);                                   // mirror
            m.Box(dark, MathF.Min(side * 1.25f, side * 1.5f), MathF.Max(side * 1.25f, side * 1.5f), 2.04f, 2.1f, 2.55f, 2.62f);   // mirror arm
            m.Box(paint, MathF.Min(side * 1.25f, side * 1.3f), MathF.Max(side * 1.25f, side * 1.3f), -1.35f, -0.25f, 1.0f, 3.3f); // side air deflector
            m.Box(frame, MathF.Min(side * 0.42f, side * 0.5f), MathF.Max(side * 0.42f, side * 0.5f), -3.55f, 1.2f, 0.72f, 1.0f);  // frame rail
            m.Box(frame, MathF.Min(side * 0.55f, side * 1.22f), MathF.Max(side * 0.55f, side * 1.22f), -0.75f, 0.45f, 0.35f, 0.95f); // fuel tank
            m.Wheel(tire, rim, side * 0.78f, side * 1.25f, 1.25f, 0.52f);                                                         // front wheel
            m.Wheel(tire, rim, side * 0.62f, side * 1.25f, -2.45f, 0.52f);                                                        // rear twin wheels
            // rear mudguard: a plate over the wheels with a flap behind them
            m.Box(dark, MathF.Min(side * 0.6f, side * 1.27f), MathF.Max(side * 0.6f, side * 1.27f), -3.0f, -1.9f, 1.08f, 1.13f);
            m.Box(dark, MathF.Min(side * 0.6f, side * 1.27f), MathF.Max(side * 0.6f, side * 1.27f), -3.12f, -3.0f, 0.5f, 1.13f);
            m.Box(dark, MathF.Min(side * 0.6f, side * 1.27f), MathF.Max(side * 0.6f, side * 1.27f), -1.9f, -1.8f, 0.8f, 1.13f);
            m.Box(dark, MathF.Min(side * 0.55f, side * 1.05f), MathF.Max(side * 0.55f, side * 1.05f), -3.62f, -3.52f, 0.72f, 1.02f); // lamp carrier
        }
        m.Box(frame, -0.5f, 0.5f, -3.5f, -3.38f, 0.72f, 1.0f);                                                                   // rear cross member
        m.Box(dark, -0.62f, 0.62f, -3.05f, -1.85f, 1.0f, 1.14f);                                                                 // fifth wheel plate
        m.Box(frame, -1.05f, 1.05f, -1.2f, -0.35f, 1.0f, 1.06f);                                                                 // catwalk
        // Cast coupling with an open throat and a ribbed tread plate.
        for (int i = 0; i < 8; i++)
            m.Box(rim, -0.86f, 0.86f, -1.18f + i * 0.1f, -1.14f + i * 0.1f, 1.06f, 1.08f);
        for (int i = 0; i < 26; i++)
        {
            Vector3 Ring(int k, float r) => new(r * MathF.Cos((k - 5) * MathF.Tau / 32),
                -2.44f + r * MathF.Sin((k - 5) * MathF.Tau / 32), 1.16f);
            m.Face(frame, Ring(i, 0.13f), Ring(i, 0.58f), Ring(i+1, 0.58f), Ring(i+1, 0.13f));
        }
        m.Box(inset, -0.23f, 0.23f, -3.55f, -3.5f, 0.77f, 0.94f);
        const float forward = 0.75f;
        for (int i = 0; i < m.Positions.Count; i++) m.Positions[i] += new Vector3(0, forward, 0);
        m.TailLights.Add((new Vector3(-0.8f, -3.63f + forward, 0.87f), 0.2f, 0.11f));
        m.TailLights.Add((new Vector3(0.8f, -3.63f + forward, 0.87f), 0.2f, 0.11f));
        return m;
    }
}

/// <summary>
/// Draws a <see cref="TruckMesh"/> into a picture: every triangle is filled point by point with a depth check,
/// so parts cover each other correctly however many triangles the model has. The camera never moves relative
/// to the truck, so the picture is made once per window size and then just pasted into each frame.
/// </summary>
internal static class TruckSprite
{
    /// <param name="toCamera">Truck coordinates to camera coordinates (x right, y up, z depth).</param>
    /// <param name="toViewer">Direction from the truck towards the camera, truck coordinates.</param>
    /// <returns>The picture and where its top-left corner goes, relative to the screen's principal point.</returns>
    public static (Bitmap Image, Point Offset) Render(TruckMesh mesh, Func<Vector3, Vector3> toCamera, float focal, Vector3 toViewer, bool lightMode = false)
    {
        const int ss = 3;                                   // samples per pixel side, for smooth edges
        int count = mesh.Positions.Count;
        var sx = new float[count]; var sy = new float[count]; var sz = new float[count];
        float minX = float.MaxValue, minY = float.MaxValue, maxX = float.MinValue, maxY = float.MinValue;
        for (int i = 0; i < count; i++)
        {
            var c = toCamera(mesh.Positions[i]);
            float z = MathF.Max(c.Z, 0.5f);
            sx[i] = focal * c.X / z; sy[i] = -focal * c.Y / z; sz[i] = 1f / z;
            minX = MathF.Min(minX, sx[i]); maxX = MathF.Max(maxX, sx[i]); minY = MathF.Min(minY, sy[i]); maxY = MathF.Max(maxY, sy[i]);
        }
        int left = (int)MathF.Floor(minX) - 1, top = (int)MathF.Floor(minY) - 1;
        int width = Math.Clamp((int)MathF.Ceiling(maxX) - left + 2, 1, 2048), height = Math.Clamp((int)MathF.Ceiling(maxY) - top + 2, 1, 2048);
        int w = width * ss, h = height * ss;
        var depth = new float[w * h];                       // 1/z of the nearest surface so far; 0 = empty
        var color = new int[w * h];

        toViewer = Vector3.Normalize(toViewer);
        var light = Vector3.Normalize(new Vector3(-0.3f, -0.55f, 0.8f));
        var halfway = Vector3.Normalize(light + toViewer);
        for (int t = 0; t < mesh.Indices.Count / 3; t++)
        {
            int ia = mesh.Indices[3 * t], ib = mesh.Indices[3 * t + 1], ic = mesh.Indices[3 * t + 2];
            float ax = (sx[ia] - left) * ss, ay = (sy[ia] - top) * ss, bx = (sx[ib] - left) * ss, by = (sy[ib] - top) * ss, cx = (sx[ic] - left) * ss, cy = (sy[ic] - top) * ss;
            float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
            if (MathF.Abs(area) < 1e-5f) continue;
            int x0 = Math.Max(0, (int)MathF.Floor(MathF.Min(ax, MathF.Min(bx, cx)))), x1 = Math.Min(w - 1, (int)MathF.Ceiling(MathF.Max(ax, MathF.Max(bx, cx))));
            int y0 = Math.Max(0, (int)MathF.Floor(MathF.Min(ay, MathF.Min(by, cy)))), y1 = Math.Min(h - 1, (int)MathF.Ceiling(MathF.Max(ay, MathF.Max(by, cy))));
            var material = mesh.Materials[mesh.TriangleMaterial[t]];
            Vector3 na = mesh.Normals[ia], nb = mesh.Normals[ib], nc = mesh.Normals[ic];
            float inv = 1f / area;
            for (int y = y0; y <= y1; y++)
            {
                float py = y + 0.5f;
                for (int x = x0; x <= x1; x++)
                {
                    float px = x + 0.5f;
                    float wa = ((bx - px) * (cy - py) - (by - py) * (cx - px)) * inv;
                    float wb = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) * inv;
                    float wc = 1 - wa - wb;
                    if (wa < 0 || wb < 0 || wc < 0) continue;
                    float z = wa * sz[ia] + wb * sz[ib] + wc * sz[ic];
                    int at = y * w + x;
                    if (z <= depth[at]) continue;
                    depth[at] = z;
                    var n = Vector3.Normalize(wa * na + wb * nb + wc * nc);
                    if (Vector3.Dot(n, toViewer) < 0) n = -n;                       // both sides of a surface are lit the same
                    float diffuse = MathF.Max(0, Vector3.Dot(n, light));
                    float sky = 0.5f + 0.5f * n.Z;                                  // light from all of the sky, less from below
                    float shade = 0.2f + 0.3f * sky + 0.55f * diffuse;
                    if (lightMode)
                    {
                        // Subtle grazing-angle rim contrast so the bright tractor cab separates cleanly from the light background.
                        float ndotv = MathF.Max(0f, Vector3.Dot(n, toViewer));
                        float rim = 1f - 0.22f * MathF.Pow(1f - ndotv, 1.8f);
                        shade = (0.16f + 0.26f * sky + 0.50f * diffuse) * rim;
                    }
                    float shine = material.Gloss * (lightMode ? 0.35f : 0.5f) * MathF.Pow(MathF.Max(0, Vector3.Dot(n, halfway)), 48);
                    int r = (int)Math.Clamp(material.Color.R * shade + 255 * shine, 0, 255);
                    int g = (int)Math.Clamp(material.Color.G * shade + 255 * shine, 0, 255);
                    int b = (int)Math.Clamp(material.Color.B * shade + 255 * shine, 0, 255);
                    color[at] = r << 16 | g << 8 | b;
                }
            }
        }

        // Average the samples of each pixel; pixels only partly covered become partly transparent.
        var pixels = new int[width * height];
        for (int y = 0; y < height; y++)
            for (int x = 0; x < width; x++)
            {
                int r = 0, g = 0, b = 0, covered = 0;
                for (int v = 0; v < ss; v++)
                    for (int u = 0; u < ss; u++)
                    {
                        int at = (y * ss + v) * w + x * ss + u;
                        if (depth[at] <= 0) continue;
                        int c = color[at];
                        r += c >> 16 & 255; g += c >> 8 & 255; b += c & 255; covered++;
                    }
                if (covered > 0) pixels[y * width + x] = (255 * covered / (ss * ss)) << 24 | (r / covered) << 16 | (g / covered) << 8 | (b / covered);
            }
        var image = new Bitmap(width, height, PixelFormat.Format32bppArgb);
        var data = image.LockBits(new Rectangle(0, 0, width, height), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb);
        for (int y = 0; y < height; y++) Marshal.Copy(pixels, y * width, data.Scan0 + y * data.Stride, width);
        image.UnlockBits(data);
        return (image, new Point(left, top));
    }
}
