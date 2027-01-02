using NetTopologySuite.Geometries;
using NetTopologySuite.Operation.Buffer;
using NetTopologySuite.Operation.Union;
using NetTopologySuite.Operation.Polygonize;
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
    // WalkableSeed: blocker'ın WalkablePoint'in bulunduğu tarafındaki, segmentin
    // hemen yanındaki bir nokta. Komşu hücredeki WalkablePoint'ler de bu tarafı
    // belirler; böylece hücre sınırında kalan şeritler yanlışlıkla engel olmaz.
    private sealed record BlockerSegment(LineString Line, Coordinate WalkablePoint, Coordinate WalkableSeed);
    private const double SeedOffset = 0.02;
    private const double BlockerBandWidth = 0.5;
    private const double MaximumGap = 1.0;

    private static readonly GeometryFactory GeometryFactory = new();

    // Her terrain hücresi kendi sınırı ve kendi blocker segmentleriyle ayrı
    // işlenir. Hücre sınırı da çizgi olarak eklenir; böylece engel sınırı hücre
    // kenarına değdiğinde bile kapalı bir yüz oluşur.
    public static CleanResult ProcessRegion(JsonNode root)
    {
        var nodes = EnumerateNodes(root["Nodes"]).ToList();
        int skipped = 0;
        int changedNodes = 0;
        var disconnectedNodes = new Dictionary<string, List<Polygon>>();
        var obstacleParts = new List<Geometry>();

        foreach (var entry in nodes)
        {
            var segments = ReadBlockerSegments(entry.Json, ref skipped);
            if (entry.Original is null || segments.Count == 0)
                continue;

            try
            {
                // Sabit geometrik toleranslarla küçük uç açıklıkları kapatılır.
                var gapConnections = BuildGapConnections(segments, MaximumGap);
                var interior = BuildCellObstacleArea(entry.Original, segments, gapConnections);
                var band = BuildBlockerBand(segments, gapConnections);
                var blocked = UnaryUnionOp.Union(new Geometry[] { interior, band });
                if (blocked.IsEmpty || blocked.Area <= 1e-7)
                    continue;

                obstacleParts.Add(blocked);

                var clipped = entry.Original.Difference(blocked);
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

                changedNodes++;
            }
            catch
            {
                skipped++;
            }
        }

        Geometry obstacleArea = obstacleParts.Count == 0
            ? GeometryFactory.CreatePolygon()
            : UnaryUnionOp.Union(obstacleParts);

        int removedEdges = RemoveBlockedWalkEdges(root["Edges"], obstacleArea);
        int splitNodes = RewriteDisconnectedNodes(root["Nodes"], root["Edges"], disconnectedNodes);

        // Kesim sonrası komşu mesh parçalarında oluşan çok küçük koordinat
        // farklılıklarını ortak bir hassasiyet ızgarasına oturt. Bu işlem yalnızca
        // sayısal hizalama yapar; karakter yarıçapı kadar alan genişletmez.
        int weldedVertices = WeldMeshVertices(root["Nodes"], root["Edges"]);

        // Node bölme sırasında oluşturulan kopyalar da kaynak Blockers alanını
        // DeepClone ile taşıyabilir. Son temizlik tüm Node kayıtlarına uygulanır.
        RemoveBlockerData(root["Nodes"]);
        RemoveBlockerData(nodes);

        return new CleanResult(changedNodes + removedEdges + splitNodes + weldedVertices, skipped);
    }

    // Birbirine tolerans mesafesinden yakın tüm mesh köşelerini kümeler.
    // Aynı kümeye giren köşeler tek bir ortak koordinata taşınır.
    // İşlem Nodes, WalkableParts ve Edges koordinatlarının tamamına uygulanır.
    private const double VertexWeldTolerance = 0.001;

    private static int WeldMeshVertices(JsonNode? nodesNode, JsonNode? edgesNode)
    {
        var points = new List<JsonObject>();

        void CollectPoint(JsonNode? node)
        {
            if (node is JsonObject point &&
                TryNumber(point["X"], out _) &&
                TryNumber(point["Y"], out _))
                points.Add(point);
        }

        void CollectPointArray(JsonNode? node)
        {
            if (node is JsonArray array)
                foreach (var item in array)
                    CollectPoint(item);
        }

        IEnumerable<JsonObject> EnumerateNodeObjects(JsonNode? node)
        {
            if (node is JsonObject objectNodes)
                return objectNodes.Select(pair => pair.Value).OfType<JsonObject>();
            if (node is JsonArray arrayNodes)
                return arrayNodes.OfType<JsonObject>();
            return Enumerable.Empty<JsonObject>();
        }

        foreach (var node in EnumerateNodeObjects(nodesNode))
        {
            CollectPointArray(node["Vertices"]);
            if (node["WalkableParts"] is not JsonArray parts)
                continue;

            foreach (var part in parts.OfType<JsonObject>())
            {
                CollectPointArray(part["Outer"]);
                if (part["Holes"] is JsonArray holes)
                    foreach (var hole in holes)
                        CollectPointArray(hole);
            }
        }

        if (edgesNode is JsonObject edges)
            foreach (var edge in edges.Select(pair => pair.Value).OfType<JsonObject>())
                CollectPointArray(edge["Line"]);

        if (points.Count < 2)
            return 0;

        var coordinates = new Coordinate[points.Count];
        var parent = new int[points.Count];
        var rank = new byte[points.Count];

        for (int i = 0; i < points.Count; i++)
        {
            TryNumber(points[i]["X"], out double x);
            TryNumber(points[i]["Y"], out double y);
            coordinates[i] = new Coordinate(x, y);
            parent[i] = i;
        }

        int Find(int value)
        {
            while (parent[value] != value)
            {
                parent[value] = parent[parent[value]];
                value = parent[value];
            }
            return value;
        }

        void Union(int a, int b)
        {
            int rootA = Find(a);
            int rootB = Find(b);
            if (rootA == rootB)
                return;

            if (rank[rootA] < rank[rootB])
                parent[rootA] = rootB;
            else if (rank[rootA] > rank[rootB])
                parent[rootB] = rootA;
            else
            {
                parent[rootB] = rootA;
                rank[rootA]++;
            }
        }

        // Komşu hücrelerdeki noktaları da kontrol ederek hücre sınırını aşan
        // yakın köşelerin kaçırılmasını önle.
        var buckets = new Dictionary<(long X, long Y), List<int>>();
        double toleranceSquared = VertexWeldTolerance * VertexWeldTolerance;

        for (int i = 0; i < coordinates.Length; i++)
        {
            var point = coordinates[i];
            long cellX = (long)Math.Floor(point.X / VertexWeldTolerance);
            long cellY = (long)Math.Floor(point.Y / VertexWeldTolerance);

            for (long dx = -1; dx <= 1; dx++)
            for (long dy = -1; dy <= 1; dy++)
            {
                if (!buckets.TryGetValue((cellX + dx, cellY + dy), out var candidates))
                    continue;

                foreach (int candidate in candidates)
                {
                    double x = point.X - coordinates[candidate].X;
                    double y = point.Y - coordinates[candidate].Y;
                    if (x * x + y * y <= toleranceSquared)
                        Union(i, candidate);
                }
            }

            if (!buckets.TryGetValue((cellX, cellY), out var bucket))
                buckets[(cellX, cellY)] = bucket = new List<int>();
            bucket.Add(i);
        }

        // Küme başına tek temsilci koordinat üret. Böylece ikiden fazla köşe
        // birbirine yakınsa hepsi aynı noktaya oturur.
        var sums = new Dictionary<int, (double X, double Y, int Count)>();
        for (int i = 0; i < coordinates.Length; i++)
        {
            int root = Find(i);
            sums.TryGetValue(root, out var sum);
            sums[root] = (sum.X + coordinates[i].X, sum.Y + coordinates[i].Y, sum.Count + 1);
        }

        int changed = 0;
        for (int i = 0; i < points.Count; i++)
        {
            var sum = sums[Find(i)];
            if (sum.Count < 2)
                continue;

            double x = sum.X / sum.Count;
            double y = sum.Y / sum.Count;
            if (Math.Abs(coordinates[i].X - x) <= 1e-12 &&
                Math.Abs(coordinates[i].Y - y) <= 1e-12)
                continue;

            points[i]["X"] = x;
            points[i]["Y"] = y;
            changed++;
        }

        return changed;
    }

    private static List<BlockerSegment> ReadBlockerSegments(JsonObject node, ref int skipped)
    {
        var result = new List<BlockerSegment>();
        if (node["Blockers"] is not JsonArray blockers)
            return result;

        foreach (var item in blockers.OfType<JsonObject>())
        {
            if (!TryReadPoint(item["Start"], out var a) ||
                !TryReadPoint(item["End"], out var b) ||
                !TryReadPoint(item["WalkablePoint"], out var walkablePoint))
            {
                skipped++;
                continue;
            }

            // Koordinatlar olduğu gibi kullanılır: kesim sınırı engel köşeleriyle birebir aynı olmalı.
            if (a.Distance(b) < 1e-7)
            {
                skipped++;
                continue;
            }

            var line = GeometryFactory.CreateLineString(new[] { a, b });
            result.Add(new BlockerSegment(line, walkablePoint, ComputeWalkableSeed(a, b, walkablePoint)));
        }

        return result;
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

    // Her blocker çizgisinin çevresine BlockerBand kadar uzanan düz uçlu bant.
    private static Geometry BuildBlockerBand(
        IReadOnlyList<BlockerSegment> segments,
        IReadOnlyList<LineString> gapConnections)
    {
        if (segments.Count == 0)
            return GeometryFactory.CreatePolygon();

        var bands = segments
            .Select(segment => (Geometry)segment.Line.Buffer(BlockerBandWidth, 8, EndCapStyle.Flat))
            .Concat(gapConnections.Select(line => (Geometry)line.Buffer(BlockerBandWidth, 8, EndCapStyle.Flat)))
            .ToList();

        return UnaryUnionOp.Union(bands);
    }

    // Birbirine karakter çapından daha yakın, henüz eşleşmemiş blocker uçlarını
    // en kısa mesafeden başlayarak bire bir bağlar. Böylece küçük açıklıklar
    // kapatılırken aynı ucun birden fazla çizgiye bağlanması önlenir.
    private static List<LineString> BuildGapConnections(
        IReadOnlyList<BlockerSegment> segments,
        double maximumGap)
    {
        var connections = new List<LineString>();
        if (maximumGap <= 1e-7 || segments.Count < 2)
            return connections;

        var endpoints = new List<(int SegmentIndex, Coordinate Point)>();
        for (int i = 0; i < segments.Count; i++)
        {
            var coordinates = segments[i].Line.Coordinates;
            endpoints.Add((i, coordinates[0]));
            endpoints.Add((i, coordinates[^1]));
        }

        var candidates = new List<(int A, int B, double Distance)>();
        for (int i = 0; i < endpoints.Count; i++)
        {
            for (int j = i + 1; j < endpoints.Count; j++)
            {
                if (endpoints[i].SegmentIndex == endpoints[j].SegmentIndex)
                    continue;

                double distance = endpoints[i].Point.Distance(endpoints[j].Point);
                if (distance > 1e-7 && distance <= maximumGap)
                    candidates.Add((i, j, distance));
            }
        }

        var used = new HashSet<int>();
        foreach (var candidate in candidates.OrderBy(item => item.Distance))
        {
            if (!used.Add(candidate.A))
                continue;
            if (!used.Add(candidate.B))
            {
                used.Remove(candidate.A);
                continue;
            }

            connections.Add(GeometryFactory.CreateLineString(new[]
            {
                new Coordinate(endpoints[candidate.A].Point),
                new Coordinate(endpoints[candidate.B].Point)
            }));
        }

        return connections;
    }

    // Segmentin, WalkablePoint'in bulunduğu yanında SeedOffset kadar kaydırılmış
    // orta nokta. Yönü WalkablePoint'in segmentin hangi tarafında olduğundan bulunur.
    private static Coordinate ComputeWalkableSeed(Coordinate a, Coordinate b, Coordinate walkable)
    {
        double dx = b.X - a.X, dy = b.Y - a.Y;
        double len = Math.Sqrt(dx * dx + dy * dy);
        double cross = dx * (walkable.Y - a.Y) - dy * (walkable.X - a.X);
        double sign = cross >= 0 ? 1 : -1;
        double nx = -dy / len * sign, ny = dx / len * sign;
        double mx = (a.X + b.X) / 2, my = (a.Y + b.Y) / 2;
        return new Coordinate(mx + nx * SeedOffset, my + ny * SeedOffset);
    }

    // Hücre sınırı + blocker çizgileri noding ile küçük yüzlere ayrılır.
    // Her yüz, yalnızca komşu olduğu blocker segmentlerinin WalkablePoint yönüyle
    // karşılaştırılır. Başka bir segmentin WalkablePoint'inin bu yüzde bulunmaması
    // yüzün engel sayılması için yeterli değildir.
    private static Geometry BuildCellObstacleArea(
        Polygon cell,
        IReadOnlyList<BlockerSegment> segments,
        IReadOnlyList<LineString> gapConnections)
    {
        var ring = cell.ExteriorRing.Coordinates;
        var linework = new List<Geometry>(ring.Length + segments.Count);
        for (int i = 0; i < ring.Length - 1; i++)
            linework.Add(GeometryFactory.CreateLineString(new[] { ring[i], ring[i + 1] }));
        foreach (var segment in segments)
            linework.Add(segment.Line);
        foreach (var connection in gapConnections)
            linework.Add(connection);

        Geometry noded = UnaryUnionOp.Union(linework);
        var polygonizer = new Polygonizer();
        polygonizer.Add(noded);

        var obstacleFaces = new List<Geometry>();
        foreach (var face in polygonizer.GetPolygons().OfType<Polygon>())
        {
            if (face.Area <= 1e-7 || !face.IsValid)
                continue;

            // Yüzün iç noktasını her komşu blocker çizgisine göre ayrı değerlendir.
            // Yalnızca o çizginin WalkableSeed noktasının karşı tarafındaki yüz,
            // o blocker tarafından engel tarafı olarak işaretlenir.
            var sample = face.InteriorPoint.Coordinate;
            bool isObstacle = false;

            foreach (var segment in segments)
            {
                if (!face.Boundary.Intersects(segment.Line))
                    continue;

                var coordinates = segment.Line.Coordinates;
                var a = coordinates[0];
                var b = coordinates[^1];

                double walkableSide = Cross(a, b, segment.WalkableSeed);
                double faceSide = Cross(a, b, sample);

                if (Math.Abs(walkableSide) <= 1e-10 || Math.Abs(faceSide) <= 1e-10)
                    continue;

                if (walkableSide * faceSide < 0)
                {
                    isObstacle = true;
                    break;
                }
            }

            if (isObstacle)
                obstacleFaces.Add(face);
        }

        if (obstacleFaces.Count == 0)
            return GeometryFactory.CreatePolygon();

        return UnaryUnionOp.Union(obstacleFaces);
    }

    private static double Cross(Coordinate a, Coordinate b, Coordinate point) =>
        (b.X - a.X) * (point.Y - a.Y) - (b.Y - a.Y) * (point.X - a.X);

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
