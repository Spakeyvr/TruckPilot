using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Numerics;
using TruckPilot.Map;
using TruckPilot.Map.Scs;

namespace TruckPilot.MapTool;

/// <summary>Draws road centerlines and junction prefabs around a point, north up, with an optional truck marker.</summary>
internal static class RenderCommand
{
    public static int Run(string gameDir, float cx, float cz, float radius, string outPath, float? truckX, float? truckZ, float? headingUnit, int size = 1600)
    {
        var map = new GameMap();
        map.LoadArchive(Path.Combine(gameDir, "base_map.scs"));
        if (map.Failures.Count > 0) Console.WriteLine($"warning: {map.Failures.Count} sectors failed to parse");

        float scale = size / (2 * radius);                       // pixels per meter
        PointF ToPx(float x, float z) => new((x - cx) * scale + size / 2f, (z - cz) * scale + size / 2f);
        bool Near(Vector3 p, float margin) => MathF.Abs(p.X - cx) < radius + margin && MathF.Abs(p.Z - cz) < radius + margin;

        using var bmp = new Bitmap(size, size, PixelFormat.Format24bppRgb);
        using var g = Graphics.FromImage(bmp);
        g.SmoothingMode = SmoothingMode.AntiAlias;
        g.Clear(Color.FromArgb(24, 26, 30));

        // 1 km grid
        using (var gridPen = new Pen(Color.FromArgb(44, 48, 56), 1))
        using (var gridFont = new Font("Segoe UI", 8))
        using (var gridBrush = new SolidBrush(Color.FromArgb(110, 116, 128)))
        {
            float step = radius > 6000 ? 4000 : radius > 1500 ? 1000 : radius > 300 ? 100 : 20;
            for (float x = MathF.Floor((cx - radius) / step) * step; x <= cx + radius; x += step)
            {
                var a = ToPx(x, cz - radius); g.DrawLine(gridPen, a.X, 0, a.X, size);
                g.DrawString($"{x:0}", gridFont, gridBrush, a.X + 2, 2);
            }
            for (float z = MathF.Floor((cz - radius) / step) * step; z <= cz + radius; z += step)
            {
                var a = ToPx(cx - radius, z); g.DrawLine(gridPen, 0, a.Y, size, a.Y);
                g.DrawString($"{z:0}", gridFont, gridBrush, 2, a.Y + 2);
            }
        }

        int roadsDrawn = 0, prefabsDrawn = 0;
        float roadWidth = Math.Clamp(7f * scale, 1.2f, 40f);     // ~7 m wide stroke once zoomed in
        using var roadPen = new Pen(Color.FromArgb(214, 218, 226), roadWidth) { StartCap = LineCap.Round, EndCap = LineCap.Round, LineJoin = LineJoin.Round };
        using var hiddenPen = new Pen(Color.FromArgb(120, 126, 138), roadWidth) { StartCap = LineCap.Round, EndCap = LineCap.Round, LineJoin = LineJoin.Round };
        foreach (var road in map.Roads)
        {
            if (!map.Nodes.TryGetValue(road.Node0Uid, out var a) || !map.Nodes.TryGetValue(road.Node1Uid, out var b)) continue;
            if (!Near(a.Position, 1000) && !Near(b.Position, 1000)) continue;
            int steps = Math.Clamp((int)(road.Length * scale / 4), 2, 48);
            var pts = new PointF[steps + 1];
            for (int i = 0; i <= steps; i++) { var p = GameMap.RoadPoint(a, b, road.Length, i / (float)steps); pts[i] = ToPx(p.X, p.Z); }
            g.DrawLines(road.HiddenInUiMap ? hiddenPen : roadPen, pts);
            roadsDrawn++;
        }

        // Prefabs (junctions, company yards...): no geometry yet, so show their connection nodes joined to the centroid.
        using var prefabPen = new Pen(Color.FromArgb(255, 176, 64), Math.Clamp(2f * scale, 1f, 6f));
        using var prefabBrush = new SolidBrush(Color.FromArgb(255, 176, 64));
        using var labelFont = new Font("Segoe UI", 8);
        foreach (var prefab in map.Prefabs)
        {
            var nodes = prefab.NodeUids.Select(u => map.Nodes.GetValueOrDefault(u)).Where(n => n != null).Select(n => n!).ToList();
            if (nodes.Count == 0 || !nodes.Any(n => Near(n.Position, 0))) continue;
            var c = new Vector3(nodes.Average(n => n.Position.X), 0, nodes.Average(n => n.Position.Z));
            var cp = ToPx(c.X, c.Z);
            float dot = Math.Clamp(3f * scale, 2f, 7f);
            foreach (var n in nodes)
            {
                var np = ToPx(n.Position.X, n.Position.Z);
                g.DrawLine(prefabPen, cp, np);
                g.FillEllipse(prefabBrush, np.X - dot, np.Y - dot, dot * 2, dot * 2);
            }
            if (scale > 0.6f) g.DrawString(Token.ToString(prefab.Model), labelFont, prefabBrush, cp.X + 6, cp.Y - 6);
            prefabsDrawn++;
        }

        if (truckX is float tx && truckZ is float tz)
        {
            var tp = ToPx(tx, tz);
            float h = (headingUnit ?? 0) * 2 * MathF.PI;         // counterclockwise from north (-Z)
            var fwd = new PointF(-MathF.Sin(h), -MathF.Cos(h));
            var left = new PointF(fwd.Y, -fwd.X);
            float len = Math.Max(16, 16.5f * scale), half = Math.Max(6, 1.3f * scale);
            var tri = new[]
            {
                new PointF(tp.X + fwd.X * len * 0.6f, tp.Y + fwd.Y * len * 0.6f),
                new PointF(tp.X - fwd.X * len * 0.4f + left.X * half, tp.Y - fwd.Y * len * 0.4f + left.Y * half),
                new PointF(tp.X - fwd.X * len * 0.4f - left.X * half, tp.Y - fwd.Y * len * 0.4f - left.Y * half),
            };
            using var truckBrush = new SolidBrush(Color.FromArgb(64, 156, 255));
            using var outline = new Pen(Color.White, 1.5f);
            g.FillPolygon(truckBrush, tri);
            g.DrawPolygon(outline, tri);
        }

        using (var font = new Font("Segoe UI", 10, FontStyle.Bold))
        using (var brush = new SolidBrush(Color.White))
            g.DrawString($"center {cx:0}, {cz:0}   radius {radius:0} m   roads {roadsDrawn}   prefabs {prefabsDrawn}   north up", font, brush, 8, size - 26);

        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(outPath))!);
        bmp.Save(outPath, ImageFormat.Png);
        Console.WriteLine($"wrote {outPath}: {roadsDrawn} roads, {prefabsDrawn} prefabs");
        return 0;
    }
}
