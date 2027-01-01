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

    public static CleanResult ProcessRegion(JsonNode root, double margin)
    {
        // Exporter Nodes alanını NodeId anahtarlı JSON object olarak yazar.
        // Eski/alternatif array biçimini de destekle.
        var nodes = root["Nodes"];
        IEnumerable<JsonObject> nodeItems = nodes switch
        {
            JsonObject obj => obj.Select(p => p.Value).OfType<JsonObject>(),
            JsonArray array => array.OfType<JsonObject>(),
            _ => Enumerable.Empty<JsonObject>()
        };
        int processed = 0, skipped = 0;

        foreach (var node in nodeItems)
        {
            if (!string.Equals((string?)node["Kind"], "terrain", StringComparison.OrdinalIgnoreCase) ||
                !string.Equals((string?)node["Shape"], "quad", StringComparison.OrdinalIgnoreCase) ||
                node["Vertices"] is not JsonArray vertexArray ||
                node["Blockers"] is not JsonArray blockers)
                continue;

            var original = ReadPoints(vertexArray);
            if (original.Count < 3 || Math.Abs(SignedArea(original)) < 1e-6) continue;
            var polygon = original.ToList();
            var nodeProcessed = 0;

            foreach (var blocker in blockers.OfType<JsonObject>())
            {
                if (margin <= 0 ||
                    !TryReadPoint(blocker["Start"], out var a) ||
                    !TryReadPoint(blocker["End"], out var b) ||
                    !TryReadPoint(blocker["WalkablePoint"], out var walkable) ||
                    (b - a).Length < 1e-6 ||
                    !OnBoundary(a, original) ||
                    !OnBoundary(b, original))
                {
                    skipped++;
                    continue;
                }

                var direction = b - a;
                var length = direction.Length;
                // WalkablePoint, exporter tarafından DstCell yürünebilir üçgeninin
                // merkezinden üretilir. Quad dışında kalabilmesi normaldir; yalnızca
                // segmentin hangi tarafının yürünebilir olduğunu belirlemek için kullanılır.
                var sideValue = direction.Cross(walkable - a);
                if (Math.Abs(sideValue) < 1e-8)
                {
                    skipped++;
                    continue;
                }

                var side = Math.Sign(sideValue);
                // Engel çizgisini yalnızca WalkablePoint tarafına doğru öteleriz.
                var walkableNormal = new P(-direction.Y / length * side, direction.X / length * side);
                var shiftedA = a + walkableNormal * margin;
                var clipped = ClipToWalkableSide(polygon, shiftedA, walkableNormal);

                if (clipped.Count < 3 || Math.Abs(SignedArea(clipped)) < 1e-5)
                {
                    skipped++;
                    continue;
                }

                polygon = clipped;
                nodeProcessed++;
                processed++;
            }

            if (nodeProcessed > 0)
            {
                var output = new JsonArray();
                foreach (var p in polygon)
                    output.Add(new JsonObject { ["X"] = p.X, ["Y"] = p.Y });
                node["Vertices"] = output;
            }
        }

        return new CleanResult(processed, skipped);
    }

    private static List<P> ClipToWalkableSide(List<P> polygon, P linePoint, P normal)
    {
        var result = new List<P>();
        if (polygon.Count == 0) return result;
        var previous = polygon[^1];
        var previousDistance = (previous - linePoint).Dot(normal);
        var previousInside = previousDistance >= -1e-8;

        foreach (var current in polygon)
        {
            var currentDistance = (current - linePoint).Dot(normal);
            var currentInside = currentDistance >= -1e-8;
            if (currentInside != previousInside)
            {
                var denominator = previousDistance - currentDistance;
                if (Math.Abs(denominator) > 1e-12)
                {
                    var t = previousDistance / denominator;
                    result.Add(previous + (current - previous) * t);
                }
            }
            if (currentInside) result.Add(current);
            previous = current;
            previousDistance = currentDistance;
            previousInside = currentInside;
        }
        return RemoveDuplicatePoints(result);
    }

    private static List<P> RemoveDuplicatePoints(List<P> points)
    {
        var result = new List<P>();
        foreach (var p in points)
            if (result.Count == 0 || (p - result[^1]).Length > 1e-6) result.Add(p);
        if (result.Count > 1 && (result[0] - result[^1]).Length <= 1e-6) result.RemoveAt(result.Count - 1);
        return result;
    }

    private static bool OnBoundary(P p, List<P> polygon)
    {
        for (int i = 0; i < polygon.Count; i++)
        {
            var a = polygon[i];
            var b = polygon[(i + 1) % polygon.Count];
            var ab = b - a;
            var ap = p - a;
            var crossDistance = Math.Abs(ab.Cross(ap)) / Math.Max(ab.Length, 1e-12);
            var projection = ap.Dot(ab);
            if (crossDistance <= 0.05 && projection >= -0.05 && projection <= ab.Dot(ab) + 0.05)
                return true;
        }
        return false;
    }

    private static double SignedArea(List<P> polygon)
    {
        double area = 0;
        for (int i = 0; i < polygon.Count; i++)
            area += polygon[i].Cross(polygon[(i + 1) % polygon.Count]);
        return area / 2;
    }

    private static List<P> ReadPoints(JsonArray array)
    {
        var result = new List<P>();
        foreach (var item in array)
            if (TryReadPoint(item, out var p)) result.Add(p);
        return result;
    }

    private static bool TryReadPoint(JsonNode? node, out P point)
    {
        point = default;
        if (node is not JsonObject obj ||
            !TryNumber(obj["X"], out var x) ||
            !TryNumber(obj["Y"], out var y)) return false;
        point = new P(x, y);
        return true;
    }

    private static bool TryNumber(JsonNode? node, out double value)
    {
        value = 0;
        return node is JsonValue json && json.TryGetValue<double>(out value);
    }
}
