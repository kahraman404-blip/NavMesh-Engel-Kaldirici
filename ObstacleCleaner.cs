using NetTopologySuite.Geometries;
using NetTopologySuite.Operation.Polygonize;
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
    public static CleanResult ProcessRegion(JsonNode root, double margin)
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

        // Açık çizgiler 360 derece yuvarlak uçlu tamponla kaplanır.
        Geometry obstacleArea = margin > 0
            ? linework.Buffer(margin, 12)
            : GeometryFactory.CreatePolygon();

        // Birbirine bağlanan blocker çizgilerinin kapalı halkaları bulunur.
        // Halkaların yalnızca çizgi kalınlığı değil, iç alanı da engeldir.
        try
        {
            var polygonizer = new Polygonizer();
            polygonizer.Add(linework);
            var enclosed = polygonizer.GetPolygons().OfType<Polygon>().ToList();
            if (enclosed.Count > 0)
            {
                var filled = UnaryUnionOp.Union(enclosed.Cast<Geometry>().ToList());
                var expandedFilled = margin > 0 ? filled.Buffer(margin, 12) : filled;
                obstacleArea = obstacleArea.IsEmpty
                    ? expandedFilled
                    : obstacleArea.Union(expandedFilled);
            }
        }
        catch
        {
            // Açık çizgi tamponları yine de kullanılabilir; polygonize edilemeyen
            // kapalı halkalar sessizce geçilmez, aşağıdaki Skip sayısına eklenir.
            skipped++;
        }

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
                if (parts.Count != 1)
                    disconnectedNodes[entry.Id] = parts;

                // Eski tek-poligon tüketicileri için yalnızca tek ve deliksiz
                // sonuçta Vertices tutulur. Çoklu parça/delik varsa yanlış bir
                // dolu alan göstermemek için Vertices boşaltılır; doğru geometri
                // WalkableParts içinde eksiksiz saklanır.
                if (parts.Count == 1 && parts[0].NumInteriorRings == 0)
                    entry.Json["Vertices"] = SerializeRing(parts[0].ExteriorRing.Coordinates);
                else
                    entry.Json["Vertices"] = new JsonArray();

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
                clone["Vertices"] = polygon.NumInteriorRings == 0
                    ? SerializeRing(polygon.ExteriorRing.Coordinates)
                    : new JsonArray();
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
            var holes = new JsonArray();
            for (int i = 0; i < polygon.NumInteriorRings; i++)
                holes.Add(SerializeRing(polygon.GetInteriorRingN(i).Coordinates));

            result.Add(new JsonObject
            {
                ["Outer"] = SerializeRing(polygon.ExteriorRing.Coordinates),
                ["Holes"] = holes
            });
        }
        return result;
    }

    private static JsonArray SerializeRing(IReadOnlyList<Coordinate> coordinates)
    {
        var result = new JsonArray();
        int count = coordinates.Count;
        if (count > 1 && coordinates[0].Equals2D(coordinates[^1]))
            count--;

        for (int i = 0; i < count; i++)
        {
            result.Add(new JsonObject
            {
                ["X"] = coordinates[i].X,
                ["Y"] = coordinates[i].Y
            });
        }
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
