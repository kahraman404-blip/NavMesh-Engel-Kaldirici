using System.Text.Json;
using System.Text.Json.Nodes;

namespace NavMeshEngelKaldirici;

internal readonly record struct Point2(double X, double Y);

internal sealed class NodeAnalysis
{
    public List<Point2> KeptPolygon { get; init; } = new();
    public List<List<Point2>> RemovedPolygons { get; init; } = new();
    public int ProcessedSegments { get; init; }
    public int UnresolvedSegments { get; init; }
    public bool Changed => ProcessedSegments > 0;
}

internal sealed class RegionCleanSummary
{
    public int NodesChanged { get; set; }
    public int RemovedSegments { get; set; }
    public int UnresolvedSegments { get; set; }
}

internal static class GeometryCleaner
{
    private const double BoundaryTolerance = 0.05;
    private const double MinimumArea = 0.0001;

    public static NodeAnalysis Analyze(JsonObject node)
    {
        var original = ReadVertices(node["Vertices"] as JsonArray);
        var blockers = node["Blockers"] as JsonArray;
        if (!string.Equals(node["Kind"]?.GetValue<string>(), "terrain", StringComparison.OrdinalIgnoreCase)
            || original.Count < 3 || blockers is null || blockers.Count == 0)
        {
            return new NodeAnalysis { KeptPolygon = original };
        }

        var kept = original;
        var removed = new List<List<Point2>>();
        var processed = 0;
        var unresolved = 0;

        foreach (var blockerNode in blockers)
        {
            if (blockerNode is not JsonObject blocker
                || !TryReadPoint(blocker["Start"], out var start)
                || !TryReadPoint(blocker["End"], out var end)
                || !TryReadPoint(blocker["WalkablePoint"], out var walkablePoint))
            {
                unresolved++;
                continue;
            }

            if (!TrySplitByBoundaryChord(kept, start, end, out var first, out var second))
            {
                unresolved++;
                continue;
            }

            var firstContains = PointInPolygonStrict(walkablePoint, first);
            var secondContains = PointInPolygonStrict(walkablePoint, second);
            if (firstContains == secondContains)
            {
                unresolved++;
                continue;
            }

            var walkable = firstContains ? first : second;
            var blocked = firstContains ? second : first;
            removed.Add(blocked);
            kept = walkable;
            processed++;
        }

        return new NodeAnalysis
        {
            KeptPolygon = kept,
            RemovedPolygons = removed,
            ProcessedSegments = processed,
            UnresolvedSegments = unresolved
        };
    }

    public static string CleanRegionJson(string json, RegionCleanSummary summary)
    {
        var root = JsonNode.Parse(json) as JsonObject
            ?? throw new InvalidDataException("Bölge JSON kök nesnesi değil.");

        if (root["Nodes"] is not JsonArray nodes)
            throw new InvalidDataException("Bölge JSON içinde Nodes dizisi bulunamadı.");

        foreach (var node in nodes.OfType<JsonObject>())
        {
            var analysis = Analyze(node);
            summary.RemovedSegments += analysis.ProcessedSegments;
            summary.UnresolvedSegments += analysis.UnresolvedSegments;

            if (!analysis.Changed)
                continue;

            node["Vertices"] = ToJsonVertices(analysis.KeptPolygon);
            summary.NodesChanged++;
        }

        return root.ToJsonString(new JsonSerializerOptions { WriteIndented = true });
    }

    public static List<Point2> ReadVertices(JsonArray? vertices)
    {
        var result = new List<Point2>();
        if (vertices is null)
            return result;

        foreach (var item in vertices)
        {
            if (TryReadPoint(item, out var point))
                result.Add(point);
        }

        return result;
    }

    public static bool TryReadPoint(JsonNode? node, out Point2 point)
    {
        point = default;
        if (node is not JsonObject obj
            || !TryReadNumber(obj["X"], out var x)
            || !TryReadNumber(obj["Y"], out var y))
            return false;

        point = new Point2(x, y);
        return true;
    }

    private static bool TryReadNumber(JsonNode? node, out double value)
    {
        value = 0;
        if (node is null)
            return false;

        try
        {
            value = node.GetValue<double>();
            return double.IsFinite(value);
        }
        catch
        {
            return false;
        }
    }

    private static JsonArray ToJsonVertices(IEnumerable<Point2> points)
    {
        var array = new JsonArray();
        foreach (var point in points)
        {
            array.Add(new JsonObject
            {
                ["X"] = point.X,
                ["Y"] = point.Y
            });
        }
        return array;
    }

    private static bool TrySplitByBoundaryChord(
        IReadOnlyList<Point2> polygon,
        Point2 start,
        Point2 end,
        out List<Point2> first,
        out List<Point2> second)
    {
        first = new List<Point2>();
        second = new List<Point2>();
        if (polygon.Count < 3 || DistanceSquared(start, end) < 1e-10)
            return false;

        var ring = polygon.ToList();
        if (!InsertBoundaryPoint(ring, start, out var startIndex)
            || !InsertBoundaryPoint(ring, end, out var endIndex)
            || startIndex == endIndex)
            return false;

        first = BuildPath(ring, startIndex, endIndex);
        second = BuildPath(ring, endIndex, startIndex);

        if (first.Count < 3 || second.Count < 3
            || Math.Abs(SignedArea(first)) < MinimumArea
            || Math.Abs(SignedArea(second)) < MinimumArea)
        {
            first.Clear();
            second.Clear();
            return false;
        }

        return true;
    }

    private static bool InsertBoundaryPoint(List<Point2> ring, Point2 point, out int index)
    {
        for (var i = 0; i < ring.Count; i++)
        {
            if (DistanceSquared(ring[i], point) <= BoundaryTolerance * BoundaryTolerance)
            {
                index = i;
                return true;
            }
        }

        for (var i = 0; i < ring.Count; i++)
        {
            var next = (i + 1) % ring.Count;
            if (!TryProjectToSegment(point, ring[i], ring[next], out var t, out var projected)
                || t <= 1e-8 || t >= 1 - 1e-8
                || DistanceSquared(projected, point) > BoundaryTolerance * BoundaryTolerance)
                continue;

            ring.Insert(i + 1, point);
            index = i + 1;
            return true;
        }

        index = -1;
        return false;
    }

    private static List<Point2> BuildPath(IReadOnlyList<Point2> ring, int from, int to)
    {
        var path = new List<Point2>();
        var index = from;
        path.Add(ring[index]);

        while (index != to && path.Count <= ring.Count + 1)
        {
            index = (index + 1) % ring.Count;
            path.Add(ring[index]);
        }

        return path;
    }

    private static bool TryProjectToSegment(Point2 p, Point2 a, Point2 b, out double t, out Point2 projected)
    {
        var dx = b.X - a.X;
        var dy = b.Y - a.Y;
        var lengthSquared = dx * dx + dy * dy;
        if (lengthSquared < 1e-16)
        {
            t = 0;
            projected = a;
            return false;
        }

        t = ((p.X - a.X) * dx + (p.Y - a.Y) * dy) / lengthSquared;
        projected = new Point2(a.X + t * dx, a.Y + t * dy);
        return t >= -1e-8 && t <= 1 + 1e-8;
    }

    private static bool PointInPolygonStrict(Point2 point, IReadOnlyList<Point2> polygon)
    {
        var inside = false;
        for (var i = 0, j = polygon.Count - 1; i < polygon.Count; j = i++)
        {
            var a = polygon[j];
            var b = polygon[i];

            if (DistanceToSegmentSquared(point, a, b) <= 1e-10)
                return false;

            var intersects = ((a.Y > point.Y) != (b.Y > point.Y))
                && point.X < (b.X - a.X) * (point.Y - a.Y) / (b.Y - a.Y) + a.X;
            if (intersects)
                inside = !inside;
        }
        return inside;
    }

    private static double DistanceToSegmentSquared(Point2 p, Point2 a, Point2 b)
    {
        if (!TryProjectToSegment(p, a, b, out var t, out var projected))
            return DistanceSquared(p, a);

        t = Math.Clamp(t, 0, 1);
        projected = new Point2(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t);
        return DistanceSquared(p, projected);
    }

    private static double SignedArea(IReadOnlyList<Point2> polygon)
    {
        double area = 0;
        for (var i = 0; i < polygon.Count; i++)
        {
            var next = (i + 1) % polygon.Count;
            area += polygon[i].X * polygon[next].Y - polygon[next].X * polygon[i].Y;
        }
        return area / 2;
    }

    private static double DistanceSquared(Point2 a, Point2 b)
    {
        var dx = a.X - b.X;
        var dy = a.Y - b.Y;
        return dx * dx + dy * dy;
    }
}
