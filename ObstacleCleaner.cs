using NetTopologySuite.Geometries;
using NetTopologySuite.Operation.Union;
using System.Text.Json.Nodes;

namespace NavMeshEngelKaldirici;

internal static class ObstacleCleaner
{
    internal readonly record struct CleanResult(int Processed, int Skipped)
    {
        public static CleanResult operator +(CleanResult a, CleanResult b) =>
            new(a.Processed + b.Processed, a.Skipped + b.Skipped);
    }

    private sealed record NodeEntry(string Id, JsonObject Json, Polygon? Original);

    private static readonly GeometryFactory GeometryFactory = new();

    // Engel parçaları bütün bölgeden toplanır. Böylece komşu hücrelerde devam
    // eden çizgiler tek bir global engel sınırı olarak değerlendirilir.
    public static CleanResult ProcessRegion(JsonNode root)
    {
        var nodes = EnumerateNodes(root["Nodes"]).ToList();
        var lines = new List<Geometry>();
        int skipped = 0;

        foreach (var entry in nodes)
        {
            if (entry.Json["Blockers"] is not JsonArray blockers)
                continue;

            foreach (var item in blockers.OfType<JsonObject>())
            {
                if (!TryReadPoint(item["Start"], out var a) ||
                    !TryReadPoint(item["End"], out var b) ||
                    a.Distance(b) < 1e-7)
                {
                    skipped++;
                    continue;
                }

                // Hücre sınırlarında oluşan küçük kayan nokta farklarını birleştir.
                a = Snap(a);
                b = Snap(b);
                if (a.Distance(b) < 1e-7)
                {
                    skipped++;
                    continue;
                }

                lines.Add(GeometryFactory.CreateLineString(new[] { a, b }));
            }
        }

        if (lines.Count == 0)
        {
            RemoveBlockerData(nodes);
            return new CleanResult(0, skipped);
        }

        Geometry linework;
        try
        {
            linework = UnaryUnionOp.Union(lines);
        }
        catch
        {
            linework = GeometryFactory.CreateMultiLineString(lines.Cast<LineString>().ToArray());
        }

        // Her bağlantılı blocker grubu, etrafını tamamen kapsayan tek bir kareye
        // dönüştürülür. Kareler büyütülmez; engel geometrisine tampon uygulanmaz.
        Geometry obstacleArea = BuildSquareObstacleArea(linework);

        int changedNodes = 0;
        var disconnectedNodes = new Dictionary<string, List<Polygon>>();
        foreach (var entry in nodes)
        {
            if (entry.Original is null || obstacleArea.IsEmpty ||
                !entry.Original.EnvelopeInternal.Intersects(obstacleArea.EnvelopeInternal))
                continue;

            try
            {
                var clipped = entry.Original.Difference(obstacleArea);
                if (clipped.Area >= entry.Original.Area - 1e-7)
                    continue;

                var parts = ExtractPolygons(clipped)
                    .Where(p => p.Area > 1e-7)
                    .OrderByDescending(p => p.Area)
                    .ToList();

                entry.Json["WalkableParts"] = SerializeParts(parts);
                // WalkableParts tek kaynak geometri alanıdır; Vertices tekrarı kaldırılır.
                entry.Json.Remove("Vertices");
                if (parts.Count != 1)
                    disconnectedNodes[entry.Id] = parts;

                changedNodes++;
            }
            catch
            {
                skipped++;
            }
        }

        int removedEdges = RemoveBlockedWalkEdges(root["Edges"], obstacleArea);
        int splitNodes = RewriteDisconnectedNodes(root["Nodes"], root["Edges"], disconnectedNodes);

        // Node bölme sırasında oluşturulan kopyalar da kaynak Blockers alanını
        // DeepClone ile taşıyabilir. Bu nedenle son temizlik, yeni Nodes ağacında
        // (orijinal ve oluşturulan tüm Node kayıtlarında) tekrar uygulanır.
        RemoveBlockerData(root["Nodes"]);
        RemoveBlockerData(nodes);

        return new CleanResult(changedNodes + removedEdges + splitNodes, skipped);
    }

    private static void RemoveBlockerData(IEnumerable<NodeEntry> nodes)
    {
        foreach (var entry in nodes)
            entry.Json.Remove("Blockers");
    }

    private static void RemoveBlockerData(JsonNode? nodesNode)
    {
        if (nodesNode is JsonObject nodesObject)
        {
            foreach (var item in nodesObject.ToList())
            {
                if (item.Value is JsonObject node)
                    node.Remove("Blockers");
            }
        }
        else if (nodesNode is JsonArray nodesArray)
        {
            foreach (var item in nodesArray)
                if (item is JsonObject node)
                    node.Remove("Blockers");
        }
    }

    // Tek Node içinde birbirinden kopuk yürünebilir adalar oluştuysa Node'u
    // parçalara ayırır ve mevcut Edge From/To referanslarını ilgili parçaya taşır.
    private static int RewriteDisconnectedNodes(
        JsonNode? nodesNode,
        JsonNode? edgesNode,
        IReadOnlyDictionary<string, List<Polygon>> disconnected)
    {
        if (nodesNode is not JsonObject nodes || disconnected.Count == 0)
            return 0;

        var remap = new Dictionary<string, List<(string Id, Polygon Polygon)>>(StringComparer.Ordinal);
        var reserved = new HashSet<string>(nodes.Select(p => p.Key), StringComparer.Ordinal);
        int created = 0;

        foreach (var item in disconnected)
        {
            if (!nodes.TryGetPropertyValue(item.Key, out var originalNode) ||
                originalNode is not JsonObject original)
                continue;

            nodes.Remove(item.Key);
            var replacements = new List<(string Id, Polygon Polygon)>();

            for (int i = 0; i < item.Value.Count; i++)
            {
                var polygon = item.Value[i];
                string newId = $"{item.Key}_part{i + 1}";
                int suffix = i + 1;
                while (!reserved.Add(newId))
                    newId = $"{item.Key}_part{++suffix}";

                var clone = (JsonObject)original.DeepClone();
                clone.Remove("Vertices");
                clone["WalkableParts"] = SerializeParts(new[] { polygon });
                nodes[newId] = clone;
                replacements.Add((newId, polygon));
                created++;
            }

            remap[item.Key] = replacements;
        }

        if (edgesNode is JsonObject edges && remap.Count > 0)
        {
            var removeEdges = new List<string>();
            foreach (var pair in edges)
            {
                if (pair.Value is not JsonObject edge)
                    continue;

                bool needsFrom = TryReadString(edge["From"], out var fromId) && remap.ContainsKey(fromId);
                bool needsTo = TryReadString(edge["To"], out var toId) && remap.ContainsKey(toId);
                if (!needsFrom && !needsTo)
                    continue;

                if (edge["Line"] is not JsonArray line || line.Count < 2 ||
                    !TryReadPoint(line[0], out var first) ||
                    !TryReadPoint(line[^1], out var last))
                {
                    removeEdges.Add(pair.Key);
                    continue;
                }

                if (needsFrom)
                {
                    var replacement = FindNearestPart(remap[fromId], first);
                    if (replacement is null)
                    {
                        removeEdges.Add(pair.Key);
                        continue;
                    }
                    edge["From"] = replacement.Value.Id;
                }

                if (needsTo)
                {
                    var replacement = FindNearestPart(remap[toId], last);
                    if (replacement is null)
                    {
                        removeEdges.Add(pair.Key);
                        continue;
                    }
                    edge["To"] = replacement.Value.Id;
                }
            }

            foreach (var key in removeEdges)
                edges.Remove(key);
        }

        return created;
    }

    private static (string Id, Polygon Polygon)? FindNearestPart(
        IReadOnlyList<(string Id, Polygon Polygon)> parts,
        Coordinate point)
    {
        if (parts.Count == 0)
            return null;

        var geometryPoint = GeometryFactory.CreatePoint(point);
        return parts.OrderBy(part => part.Polygon.Distance(geometryPoint)).First();
    }

    private static bool TryReadString(JsonNode? node, out string value)
    {
        value = "";
        return node is JsonValue json && json.TryGetValue<string>(out value);
    }

    private static int RemoveBlockedWalkEdges(JsonNode? node, Geometry obstacleArea)
    {
        if (node is not JsonObject edges || obstacleArea.IsEmpty)
            return 0;

        var remove = new List<string>();
        foreach (var pair in edges)
        {
            if (pair.Value is not JsonObject edge ||
                !string.Equals((string?)edge["Type"], "walk", StringComparison.OrdinalIgnoreCase) ||
                edge["Line"] is not JsonArray line ||
                line.Count < 2)
                continue;

            var coordinates = new List<Coordinate>();
            foreach (var point in line)
            {
                if (!TryReadPoint(point, out var coordinate))
                {
                    coordinates.Clear();
                    break;
                }
                coordinates.Add(coordinate);
            }

            if (coordinates.Count < 2)
                continue;

            try
            {
                var portal = GeometryFactory.CreateLineString(coordinates.ToArray());
                if (obstacleArea.Intersects(portal))
                    remove.Add(pair.Key);
            }
            catch
            {
                // Bozuk portal verisini tahmin ederek değiştirme.
            }
        }

        foreach (var key in remove)
            edges.Remove(key);

        return remove.Count;
    }

    private static List<Polygon> ExtractPolygons(Geometry geometry)
    {
        var result = new List<Polygon>();
        switch (geometry)
        {
            case Polygon polygon:
                result.Add(polygon);
                break;
            case MultiPolygon multi:
                for (int i = 0; i < multi.NumGeometries; i++)
                    if (multi.GetGeometryN(i) is Polygon part) result.Add(part);
                break;
            case GeometryCollection collection:
                for (int i = 0; i < collection.NumGeometries; i++)
                    result.AddRange(ExtractPolygons(collection.GetGeometryN(i)));
                break;
        }
        return result;
    }

    private static JsonArray SerializeParts(IReadOnlyList<Polygon> polygons)
    {
        var result = new JsonArray();
        foreach (var polygon in polygons)
        {
            var part = new JsonObject { ["Outer"] = SerializeRing(polygon.ExteriorRing.Coordinates) };
            if (polygon.NumInteriorRings > 0)
            {
                var holes = new JsonArray();
                for (int i = 0; i < polygon.NumInteriorRings; i++)
                    holes.Add(SerializeRing(polygon.GetInteriorRingN(i).Coordinates));
                part["Holes"] = holes;
            }
            result.Add(part);
        }
        return result;
    }

    private static JsonArray SerializeRing(IReadOnlyList<Coordinate> coordinates)
    {
        var result = new JsonArray();
        int count = coordinates.Count;
        if (count > 1 && coordinates[0].Equals2D(coordinates[^1]))
            count--;

        var points = new List<Coordinate>(count);
        for (int i = 0; i < count; i++) points.Add(coordinates[i]);
        bool changed = true;
        while (changed && points.Count > 3)
        {
            changed = false;
            for (int i = 0; i < points.Count; i++)
            {
                var a = points[(i - 1 + points.Count) % points.Count];
                var b = points[i];
                var d = points[(i + 1) % points.Count];
                double abx = b.X - a.X, aby = b.Y - a.Y;
                double bdx = d.X - b.X, bdy = d.Y - b.Y;
                double cross = abx * bdy - aby * bdx;
                double scale = Math.Sqrt((abx * abx + aby * aby) * (bdx * bdx + bdy * bdy));
                double dot = (b.X - a.X) * (b.X - d.X) + (b.Y - a.Y) * (b.Y - d.Y);
                if (Math.Abs(cross) <= 1e-10 * Math.Max(1, scale) && dot <= 1e-10)
                { points.RemoveAt(i); changed = true; break; }
            }
        }
        foreach (var point in points)
            result.Add(new JsonObject { ["X"] = point.X, ["Y"] = point.Y });
        return result;
    }

    private static IEnumerable<NodeEntry> EnumerateNodes(JsonNode? node)
    {
        if (node is JsonObject obj)
        {
            foreach (var pair in obj)
                if (pair.Value is JsonObject item)
                    yield return CreateNodeEntry(pair.Key, item);
        }
        else if (node is JsonArray array)
        {
            for (int i = 0; i < array.Count; i++)
                if (array[i] is JsonObject item)
                    yield return CreateNodeEntry(i.ToString(), item);
        }
    }

    private static NodeEntry CreateNodeEntry(string id, JsonObject node)
    {
        Polygon? polygon = null;
        if (string.Equals((string?)node["Kind"], "terrain", StringComparison.OrdinalIgnoreCase) &&
            node["Vertices"] is JsonArray vertices)
        {
            var coordinates = new List<Coordinate>();
            foreach (var item in vertices)
            {
                if (!TryReadPoint(item, out var point))
                {
                    coordinates.Clear();
                    break;
                }
                coordinates.Add(point);
            }

            if (coordinates.Count >= 3)
            {
                if (!coordinates[0].Equals2D(coordinates[^1]))
                    coordinates.Add(new Coordinate(coordinates[0]));
                try
                {
                    var ring = GeometryFactory.CreateLinearRing(coordinates.ToArray());
                    polygon = GeometryFactory.CreatePolygon(ring);
                    if (!polygon.IsValid)
                        polygon = (Polygon)polygon.Buffer(0);
                }
                catch
                {
                    polygon = null;
                }
            }
        }

        return new NodeEntry(id, node, polygon);
    }

    private static Geometry BuildSquareObstacleArea(Geometry linework)
    {
        var lines = new List<LineString>();
        CollectLineStrings(linework, lines);
        if (lines.Count == 0) return GeometryFactory.CreatePolygon();
        var parent = Enumerable.Range(0, lines.Count).ToArray();
        int Find(int value)
        {
            while (parent[value] != value) { parent[value] = parent[parent[value]]; value = parent[value]; }
            return value;
        }
        void Join(int a, int b) { int ra = Find(a), rb = Find(b); if (ra != rb) parent[rb] = ra; }
        var owners = new Dictionary<(long X, long Y), int>();
        for (int i = 0; i < lines.Count; i++)
            foreach (var point in lines[i].Coordinates)
            {
                var key = ((long)Math.Round(point.X * 100), (long)Math.Round(point.Y * 100));
                if (owners.TryGetValue(key, out int owner)) Join(i, owner); else owners[key] = i;
            }
        var groups = new Dictionary<int, List<Coordinate>>();
        for (int i = 0; i < lines.Count; i++)
        {
            int root = Find(i);
            if (!groups.TryGetValue(root, out var points)) groups[root] = points = new List<Coordinate>();
            points.AddRange(lines[i].Coordinates);
        }
        var squares = new List<Geometry>(groups.Count);
        foreach (var points in groups.Values)
        {
            double minX = points.Min(p => p.X), maxX = points.Max(p => p.X);
            double minY = points.Min(p => p.Y), maxY = points.Max(p => p.Y);
            double side = Math.Max(maxX - minX, maxY - minY);
            if (side < 0.01) side = 0.01;
            double cx = (minX + maxX) / 2, cy = (minY + maxY) / 2, half = side / 2;
            double left = cx - half, right = cx + half, bottom = cy - half, top = cy + half;
            var ring = GeometryFactory.CreateLinearRing(new[]
            {
                new Coordinate(left, bottom), new Coordinate(right, bottom),
                new Coordinate(right, top), new Coordinate(left, top), new Coordinate(left, bottom)
            });
            squares.Add(GeometryFactory.CreatePolygon(ring));
        }
        return squares.Count == 1 ? squares[0] : UnaryUnionOp.Union(squares);
    }

    private static void CollectLineStrings(Geometry geometry, List<LineString> result)
    {
        if (geometry is LineString line)
        {
            if (!line.IsEmpty && line.NumPoints >= 2) result.Add(line);
            return;
        }
        for (int i = 0; i < geometry.NumGeometries; i++)
            CollectLineStrings(geometry.GetGeometryN(i), result);
    }

    private static Coordinate Snap(Coordinate point) =>
        new(Math.Round(point.X, 2), Math.Round(point.Y, 2));

    private static bool TryReadPoint(JsonNode? node, out Coordinate point)
    {
        point = new Coordinate();
        if (node is not JsonObject obj ||
            !TryNumber(obj["X"], out var x) ||
            !TryNumber(obj["Y"], out var y))
            return false;

        point = new Coordinate(x, y);
        return true;
    }

    private static bool TryNumber(JsonNode? node, out double value)
    {
        value = 0;
        if (node is not JsonValue json)
            return false;

        if (json.TryGetValue<double>(out value)) return true;
        if (json.TryGetValue<long>(out var integer))
        {
            value = integer;
            return true;
        }
        return false;
    }
}
