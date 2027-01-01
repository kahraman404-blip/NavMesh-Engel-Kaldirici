using System.Text.Json.Nodes;

namespace NavMeshEngelKaldirici;

internal static class ObstacleCleaner
{
    internal readonly record struct CleanResult(int Processed, int Skipped)
    {
        public static CleanResult operator +(CleanResult a, CleanResult b) =>
            new(a.Processed + b.Processed, a.Skipped + b.Skipped);
    }

    private readonly record struct P(double X, double Y)
    {
        public static P operator +(P a, P b) => new(a.X + b.X, a.Y + b.Y);
        public static P operator -(P a, P b) => new(a.X - b.X, a.Y - b.Y);
        public static P operator *(P a, double s) => new(a.X * s, a.Y * s);
        public double Length => Math.Sqrt(X * X + Y * Y);
        public double Dot(P b) => X * b.X + Y * b.Y;
        public double Cross(P b) => X * b.Y - Y * b.X;
    }

    private readonly record struct Blocker(P Start, P End, P WalkablePoint)
    {
        public P Direction => End - Start;
        public double Length => Direction.Length;
        public double Side(P point) => Direction.Cross(point - Start) *
            Math.Sign(Direction.Cross(WalkablePoint - Start));
    }

    // NavMesh hücrelerinin geometrisini değiştirmez. Yalnızca engel sınırını
    // kesen veya sınırın yürünebilir tarafındaki güvenlik bandına giren walk edge'lerini kaldırır.
    public static CleanResult ProcessRegion(JsonNode root, double margin)
    {
        var nodes = EnumerateObjects(root["Nodes"]).ToList();
        var blockers = new List<Blocker>();
        int skipped = 0;

        foreach (var node in nodes)
        {
            if (node["Blockers"] is not JsonArray blockerArray)
                continue;

            foreach (var item in blockerArray.OfType<JsonObject>())
            {
                if (!TryReadPoint(item["Start"], out var start) ||
                    !TryReadPoint(item["End"], out var end) ||
                    !TryReadPoint(item["WalkablePoint"], out var walkable) ||
                    (end - start).Length < 1e-6 ||
                    Math.Abs((end - start).Cross(walkable - start)) < 1e-8)
                {
                    skipped++;
                    continue;
                }

                blockers.Add(new Blocker(start, end, walkable));
            }
        }

        if (root["Edges"] is not JsonObject edges || blockers.Count == 0)
            return new CleanResult(0, skipped);

        var removeKeys = new List<string>();
        foreach (var pair in edges)
        {
            if (pair.Value is not JsonObject edge ||
                !string.Equals((string?)edge["Type"], "walk", StringComparison.OrdinalIgnoreCase) ||
                edge["Line"] is not JsonArray line ||
                line.Count < 2 ||
                !TryReadPoint(line[0], out var a) ||
                !TryReadPoint(line[1], out var b) ||
                (b - a).Length < 1e-6)
                continue;

            if (blockers.Any(blocker => BlocksConnection(a, b, blocker, Math.Max(0, margin))))
                removeKeys.Add(pair.Key);
        }

        foreach (var key in removeKeys)
            edges.Remove(key);

        return new CleanResult(removeKeys.Count, skipped);
    }

    private static bool BlocksConnection(P a, P b, Blocker blocker, double margin)
    {
        // Portal çizgisi fiziksel engel sınırını kesiyorsa bağlantı kesinlikle kaldırılır.
        if (SegmentsIntersect(a, b, blocker.Start, blocker.End))
            return true;

        // Sınırın yalnızca WalkablePoint tarafındaki 2B güvenlik bandı uygulanır.
        // Portalın iki ucu da yürünebilir tarafta olmalı; engelin arka tarafı genişletilmez.
        if (blocker.Side(a) < -1e-7 || blocker.Side(b) < -1e-7)
            return false;

        return SegmentDistance(a, b, blocker.Start, blocker.End) <= margin + 1e-7;
    }

    private static bool SegmentsIntersect(P a, P b, P c, P d)
    {
        static double Orient(P p, P q, P r) => (q - p).Cross(r - p);
        static bool OnSegment(P p, P q, P r) =>
            q.X >= Math.Min(p.X, r.X) - 1e-8 && q.X <= Math.Max(p.X, r.X) + 1e-8 &&
            q.Y >= Math.Min(p.Y, r.Y) - 1e-8 && q.Y <= Math.Max(p.Y, r.Y) + 1e-8;

        var o1 = Orient(a, b, c);
        var o2 = Orient(a, b, d);
        var o3 = Orient(c, d, a);
        var o4 = Orient(c, d, b);

        if (((o1 > 1e-8 && o2 < -1e-8) || (o1 < -1e-8 && o2 > 1e-8)) &&
            ((o3 > 1e-8 && o4 < -1e-8) || (o3 < -1e-8 && o4 > 1e-8)))
            return true;

        return (Math.Abs(o1) <= 1e-8 && OnSegment(a, c, b)) ||
               (Math.Abs(o2) <= 1e-8 && OnSegment(a, d, b)) ||
               (Math.Abs(o3) <= 1e-8 && OnSegment(c, a, d)) ||
               (Math.Abs(o4) <= 1e-8 && OnSegment(c, b, d));
    }

    private static double SegmentDistance(P a, P b, P c, P d)
    {
        if (SegmentsIntersect(a, b, c, d)) return 0;
        return Math.Min(
            Math.Min(PointSegmentDistance(a, c, d), PointSegmentDistance(b, c, d)),
            Math.Min(PointSegmentDistance(c, a, b), PointSegmentDistance(d, a, b)));
    }

    private static double PointSegmentDistance(P p, P a, P b)
    {
        var ab = b - a;
        var lengthSquared = ab.Dot(ab);
        if (lengthSquared < 1e-12) return (p - a).Length;
        var t = Math.Clamp((p - a).Dot(ab) / lengthSquared, 0, 1);
        return (p - (a + ab * t)).Length;
    }

    private static IEnumerable<JsonObject> EnumerateObjects(JsonNode? node) => node switch
    {
        JsonObject obj => obj.Select(p => p.Value).OfType<JsonObject>(),
        JsonArray array => array.OfType<JsonObject>(),
        _ => Enumerable.Empty<JsonObject>()
    };

    private static bool TryReadPoint(JsonNode? node, out P point)
    {
        point = default;
        if (node is not JsonObject obj ||
            !TryNumber(obj["X"], out var x) ||
            !TryNumber(obj["Y"], out var y))
            return false;

        point = new P(x, y);
        return true;
    }

    private static bool TryNumber(JsonNode? node, out double value)
    {
        value = 0;
        return node is JsonValue json && json.TryGetValue<double>(out value);
    }
}
