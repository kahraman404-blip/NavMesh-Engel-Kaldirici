using NetTopologySuite.Geometries;
using NetTopologySuite.Algorithm.Hull;
using NetTopologySuite.Operation.Union;
using NetTopologySuite.Operation.Polygonize;
using NetTopologySuite.Simplify;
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
    private sealed record BlockerSegment(LineString Line, Coordinate WalkablePoint);

    private static readonly GeometryFactory GeometryFactory = new();

    // Engel parçaları bütün bölgeden toplanır. Böylece komşu hücrelerde devam
    // eden çizgiler tek bir global engel sınırı olarak değerlendirilir.
    public static CleanResult ProcessRegion(JsonNode root)
    {
        var nodes = EnumerateNodes(root["Nodes"]).ToList();
        // Engel sınırları komşu terrain hücrelerinde devam edebilir.
        // Bu nedenle tüm bölgenin segmentleri tek havuzda tutulur.
        var blockerSegments = new List<BlockerSegment>();
        int skipped = 0;

        foreach (var entry in nodes)
        {
            if (entry.Json["Blockers"] is not JsonArray blockers)
                continue;

            foreach (var item in blockers.OfType<JsonObject>())
            {
                if (!TryReadPoint(item["Start"], out var a) ||
                    !TryReadPoint(item["End"], out var b) ||
                    a.Distance(b) < 1e-7 ||
                    !TryReadPoint(item["WalkablePoint"], out var walkablePoint))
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

                var line = GeometryFactory.CreateLineString(new[] { a, b });
                blockerSegments.Add(new BlockerSegment(line, walkablePoint));
            }
        }

        // Engel sınırlarını bölge genelinde birleştir. Kapalı konturlar tek bir
        // gerçek footprint üretir; C/L biçimindeki girintiler poligonun dışında
        // kaldığı için yürünebilir boşluklar korunur.
        Geometry obstacleArea = BuildGlobalObstacleArea(blockerSegments, out int rejectedContours);

        int changedNodes = 0;
        var disconnectedNodes = new Dictionary<string, List<Polygon>>();
        var blockedAreas = new List<Geometry>();

        foreach (var entry in nodes)
        {
            if (entry.Original is null || obstacleArea.IsEmpty)
                continue;

            try
            {
                var blocked = obstacleArea.Intersection(entry.Original);
                if (blocked.IsEmpty || blocked.Area <= 1e-7)
                    continue;

                var clipped = SimplifyGeometry(entry.Original.Difference(blocked));
                if (clipped.Area >= entry.Original.Area - 1e-7)
                    continue;

                var parts = ExtractPolygons(clipped)
                    .Where(p => p.Area > 1e-7)
                    .OrderByDescending(p => p.Area)
                    .ToList();

                entry.Json["WalkableParts"] = SerializeParts(parts);
                entry.Json.Remove("Vertices");
                if (parts.Count != 1)
                    disconnectedNodes[entry.Id] = parts;

                blockedAreas.Add(blocked);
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
        // DeepClone ile taşıyabilir. Son temizlik tüm Node kayıtlarına uygulanır.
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
        // GeometryCollection derinliği dış veriden gelebilir. Özyineleme
        // StackOverflowException oluşturabileceği için açık yığın kullanılır.
        var result = new List<Polygon>();
        var pending = new Stack<Geometry>();
        pending.Push(geometry);

        while (pending.Count > 0)
        {
            var current = pending.Pop();
            if (current is Polygon polygon)
            {
                result.Add(polygon);
                continue;
            }

            for (int i = current.NumGeometries - 1; i >= 0; i--)
            {
                var child = current.GetGeometryN(i);
                if (!ReferenceEquals(child, current))
                    pending.Push(child);
            }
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

    private static Geometry BuildObstacleArea(
        Polygon walkableCell,
        IReadOnlyList<BlockerSegment> allBlockerSegments)
    {
        // Bölgenin tamamından gelen çizgileri mevcut hücreyle kesiştikleri
        // bölümde kullan. Böylece hücre sınırında bölünmüş engeller kopmaz.
        var linework = new List<Geometry> { walkableCell.Boundary };
        var localWalkablePoints = new List<NetTopologySuite.Geometries.Point>();
        foreach (var segment in allBlockerSegments)
        {
            if (!segment.Line.EnvelopeInternal.Intersects(walkableCell.EnvelopeInternal))
                continue;

            Geometry clipped;
            try { clipped = segment.Line.Intersection(walkableCell); }
            catch { continue; }

            AddLinework(clipped, linework);
            var point = GeometryFactory.CreatePoint(segment.WalkablePoint);
            if (walkableCell.Covers(point))
                localWalkablePoints.Add(point);
        }

        if (linework.Count == 1)
            return GeometryFactory.CreatePolygon();

        Geometry noded;
        try
        {
            noded = UnaryUnionOp.Union(linework);
        }
        catch
        {
            return GeometryFactory.CreatePolygon();
        }

        var polygonizer = new Polygonizer();
        polygonizer.Add(noded);
        var faces = polygonizer.GetPolygons().OfType<Polygon>()
            .Where(face => face.Area > 1e-7 && walkableCell.Covers(face.InteriorPoint))
            .ToList();

        if (faces.Count <= 1)
            return GeometryFactory.CreatePolygon();

        // Sadece bu hücre içindeki WalkablePoint örnekleri güvenli yüzü belirler.
        // Açık/eksik çizgiler yüz oluşturamıyorsa tahmini hull veya buffer
        // üretilmez; o hücreye dokunulmaz.
        var walkableFaces = faces
            .Where(face => localWalkablePoints.Any(point => face.Covers(point)))
            .Cast<Geometry>()
            .ToList();

        if (walkableFaces.Count == 0 || walkableFaces.Count == faces.Count)
            return GeometryFactory.CreatePolygon();

        Geometry preservedArea = UnaryUnionOp.Union(walkableFaces);
        Geometry blockedArea = walkableCell.Difference(preservedArea);
        return blockedArea.IsEmpty ? GeometryFactory.CreatePolygon() : blockedArea;
    }

    private static Geometry BuildGlobalObstacleArea(
        IReadOnlyList<BlockerSegment> segments,
        out int rejectedContours)
    {
        rejectedContours = 0;
        if (segments.Count == 0)
            return GeometryFactory.CreatePolygon();

        // Yalnızca gerçek blocker çizgilerini birleştiriyoruz. Terrain hücre
        // sınırlarıyla yapay kapatma, buffer, kare ızgara veya convex hull yok.
        var linework = segments
            .Select(segment => (Geometry)segment.Line)
            .ToList();

        Geometry noded;
        try
        {
            noded = UnaryUnionOp.Union(linework);
        }
        catch
        {
            return GeometryFactory.CreatePolygon();
        }

        var polygonizer = new Polygonizer();
        polygonizer.Add(noded);
        var contours = polygonizer.GetPolygons().OfType<Polygon>()
            .Where(polygon => polygon.Area > 1e-7 && polygon.IsValid)
            .ToList();

        if (contours.Count == 0)
            return GeometryFactory.CreatePolygon();

        // WalkablePoint burada yüzleri bölerek NavMesh üretmek için kullanılmaz.
        // Yalnızca kapalı konturun hangi tarafının gerçek engel footprint'i
        // olduğunu doğrular: yürünebilir örnek içeren kapalı alan engel değildir.
        var walkablePoints = segments
            .Select(segment => GeometryFactory.CreatePoint(segment.WalkablePoint))
            .ToList();

        var obstacleContours = new List<Geometry>();
        foreach (var contour in contours)
        {
            bool containsWalkableSample = walkablePoints.Any(point =>
                contour.Covers(point) || contour.Distance(point) <= 1e-6);

            if (containsWalkableSample)
                continue;

            // Kapalı halka içinde yürünebilir örnek yok: iç alanın tamamı
            // engeldir. C/L girintileri halka poligonunun dışında kalır.
            obstacleContours.Add(SimplifyGeometry(contour));
        }

        rejectedContours = contours.Count - obstacleContours.Count;
        if (obstacleContours.Count == 0)
            return GeometryFactory.CreatePolygon();

        try
        {
            return UnaryUnionOp.Union(obstacleContours);
        }
        catch
        {
            return GeometryFactory.CreatePolygon();
        }
    }

    private static void AddLinework(Geometry geometry, List<Geometry> linework)
    {
        // Intersection sonucu iç içe GeometryCollection dönebilir. Derin
        // koleksiyonlarda çağrı yığınını tüketmemek için iteratif dolaş.
        var pending = new Stack<Geometry>();
        pending.Push(geometry);

        while (pending.Count > 0)
        {
            var current = pending.Pop();
            if (current.IsEmpty)
                continue;

            if (current is LineString line)
            {
                if (line.NumPoints >= 2 && line.Length > 1e-8)
                    linework.Add(line);
                continue;
            }

            for (int i = current.NumGeometries - 1; i >= 0; i--)
            {
                var child = current.GetGeometryN(i);
                if (!ReferenceEquals(child, current))
                    pending.Push(child);
            }
        }
    }

    private static Geometry SimplifyGeometry(Geometry geometry)
    {
        if (geometry.IsEmpty || geometry.NumPoints <= 4)
            return geometry;

        var envelope = geometry.EnvelopeInternal;
        double extent = Math.Max(envelope.Width, envelope.Height);
        if (extent <= 0)
            return geometry;

        // Hücre/engel ölçeğinin %0,5'i; en az 0,01 birim.
        // Tampon oluşturmaz; gereksiz kırılma noktalarını azaltır.
        double tolerance = Math.Max(0.01, extent * 0.005);
        return TopologyPreservingSimplifier.Simplify(geometry, tolerance);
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
