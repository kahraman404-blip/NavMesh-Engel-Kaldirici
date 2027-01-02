using System.Globalization;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace NavMeshEngelKaldirici;

public sealed class MainForm : Form
{
    private readonly Button openButton = new() { Text = "Navigation klasörünü aç", AutoSize = true };
    private readonly Button cleanButton = new() { Text = "Tüm bölgeleri temizle", AutoSize = true, Enabled = false };
    private readonly Button cleanCurrentButton = new() { Text = "Sadece geçerli bölgeyi temizle", AutoSize = true, Enabled = false };
    private readonly ComboBox regionBox = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 150 };
    private readonly CheckBox showMesh = new() { Text = "NavMesh", Checked = true, AutoSize = true };
    private readonly CheckBox showBlockers = new() { Text = "Engel sınırları", Checked = true, AutoSize = true };
    private readonly CheckBox showNpcs = new() { Text = "NPC konumları", Checked = true, AutoSize = true };
    private readonly List<NpcPosition> npcPositions = new();
    private readonly Label status = new() { AutoSize = true, Text = "Navigation klasörü bekleniyor." };
    private readonly Canvas canvas = new();
    private string? rootPath;
    private RegionData? current;

    public MainForm()
    {
        Text = "NavMesh Engel Kaldırıcı";
        Width = 1280;
        Height = 850;
        MinimumSize = new Size(850, 600);
        StartPosition = FormStartPosition.CenterScreen;

        var toolbar = new FlowLayoutPanel { Dock = DockStyle.Top, Height = 46, Padding = new Padding(8), WrapContents = false };
        toolbar.Controls.Add(openButton);
        toolbar.Controls.Add(new Label { Text = "WalkablePoint ile engel alanları ayrılır", AutoSize = true, Padding = new Padding(10, 8, 0, 0) });
        toolbar.Controls.Add(cleanButton);
        toolbar.Controls.Add(cleanCurrentButton);
        toolbar.Controls.Add(new Label { Text = "Bölge:", AutoSize = true, Padding = new Padding(10, 8, 0, 0) });
        toolbar.Controls.Add(regionBox);
        toolbar.Controls.Add(showMesh);
        toolbar.Controls.Add(showBlockers);
        toolbar.Controls.Add(showNpcs);
        toolbar.Controls.Add(new Label { Text = "Yakınlaştırmak için fare tekerleği", AutoSize = true, Padding = new Padding(10, 8, 0, 0) });
        var footer = new Panel { Dock = DockStyle.Bottom, Height = 30, Padding = new Padding(8, 5, 8, 0) };
        footer.Controls.Add(status);
        canvas.Dock = DockStyle.Fill;
        Controls.Add(canvas);
        Controls.Add(footer);
        Controls.Add(toolbar);

        openButton.Click += (_, _) => OpenNavigation();
        cleanButton.Click += (_, _) => CleanNavigation();
        cleanCurrentButton.Click += (_, _) => CleanCurrentRegion();
        regionBox.SelectedIndexChanged += (_, _) => LoadSelectedRegion();
        showMesh.CheckedChanged += (_, _) => canvas.Invalidate();
        showBlockers.CheckedChanged += (_, _) => canvas.Invalidate();
        showNpcs.CheckedChanged += (_, _) => canvas.Invalidate();
        LoadNpcPositions();
        canvas.PaintScene = DrawScene;
    }

    private void LoadNpcPositions()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Data", "World", "Npcs", "positions.json");
        if (!File.Exists(path)) return;

        try
        {
            using var document = JsonDocument.Parse(File.ReadAllText(path));
            if (document.RootElement.ValueKind != JsonValueKind.Array) return;

            foreach (var item in document.RootElement.EnumerateArray())
            {
                if (!item.TryGetProperty("region", out var regionValue) ||
                    !item.TryGetProperty("x", out var xValue) ||
                    !item.TryGetProperty("z", out var zValue) ||
                    !regionValue.TryGetInt32(out var region) ||
                    !xValue.TryGetDouble(out var x) ||
                    !zValue.TryGetDouble(out var z))
                    continue;

                var id = item.TryGetProperty("id", out var idValue) && idValue.TryGetInt32(out var parsedId)
                    ? parsedId
                    : 0;
                npcPositions.Add(new NpcPosition(id, region, x, z));
            }
        }
        catch (Exception ex)
        {
            MessageBox.Show(this, $"NPC konum verileri okunamadı:\n{ex.Message}", "NPC verisi", MessageBoxButtons.OK, MessageBoxIcon.Warning);
        }
    }

    private void OpenNavigation()
    {
        using var dialog = new FolderBrowserDialog { Description = "Index.json ve Regions klasörünü içeren Navigation klasörünü seçin." };
        if (dialog.ShowDialog(this) != DialogResult.OK) return;
        var index = Path.Combine(dialog.SelectedPath, "Index.json");
        var regions = Path.Combine(dialog.SelectedPath, "Regions");
        if (!File.Exists(index) || !Directory.Exists(regions))
        {
            MessageBox.Show(this, "Seçilen klasörde Index.json veya Regions klasörü bulunamadı.", "Geçersiz klasör", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return;
        }

        rootPath = dialog.SelectedPath;
        cleanButton.Enabled = true;
        regionBox.Items.Clear();
        foreach (var file in Directory.GetFiles(regions, "*.json").OrderBy(Path.GetFileName, StringComparer.OrdinalIgnoreCase))
            regionBox.Items.Add(Path.GetFileNameWithoutExtension(file));
        if (regionBox.Items.Count > 0) regionBox.SelectedIndex = 0;
        status.Text = $"{regionBox.Items.Count} bölge bulundu. Kaynak dosyalar salt okunur açıldı.";
    }


    private void CleanNavigation()
    {
        if (rootPath is null) return;
        var parent = Directory.GetParent(Path.GetFullPath(rootPath));
        if (parent is null)
        {
            MessageBox.Show(this, "Navigation klasörünün üst dizini bulunamadı.", "Hata", MessageBoxButtons.OK, MessageBoxIcon.Error);
            return;
        }

        var outputRoot = Path.Combine(parent.FullName, "Navigation-Cleaned");
        var outputRegions = Path.Combine(outputRoot, "Regions");
        Directory.CreateDirectory(outputRegions);

        try
        {
            var total = new ObstacleCleaner.CleanResult();
            var files = Directory.GetFiles(Path.Combine(rootPath, "Regions"), "*.json");
            foreach (var file in files)
            {
                var json = JsonNode.Parse(File.ReadAllText(file))
                    ?? throw new InvalidDataException($"JSON boş: {Path.GetFileName(file)}");
                total += ObstacleCleaner.ProcessRegion(json);
                var outputFile = Path.Combine(outputRegions, Path.GetFileName(file));
                File.WriteAllText(outputFile, json.ToJsonString(new JsonSerializerOptions { WriteIndented = false }));
            }

            File.Copy(Path.Combine(rootPath, "Index.json"), Path.Combine(outputRoot, "Index.json"), true);
            status.Text = $"Temizleme tamamlandı | {total.Processed:N0} geometri/bağlantı güncellendi | {total.Skipped:N0} güvenli biçimde uygulanamadı | Çıktı: {outputRoot}";
            MessageBox.Show(this,
                $"Temizleme tamamlandı.\n\nDeğiştirilen geometri/bağlantı: {total.Processed:N0}\nAtlanan engel: {total.Skipped:N0}\n\nTemizlenmiş veriler:\n{outputRoot}",
                "İşlem tamamlandı", MessageBoxButtons.OK, MessageBoxIcon.Information);
        }
        catch (Exception ex)
        {
            MessageBox.Show(this, $"Temizleme sırasında hata oluştu:\n{ex.Message}", "Temizleme hatası", MessageBoxButtons.OK, MessageBoxIcon.Error);
        }
    }


    private void CleanCurrentRegion()
    {
        if (rootPath is null || regionBox.SelectedItem is not string id) return;

        var sourceFile = Path.Combine(rootPath, "Regions", id + ".json");
        if (!File.Exists(sourceFile))
        {
            MessageBox.Show(this, $"Geçerli bölgenin kaynak dosyası bulunamadı: {sourceFile}", "Dosya bulunamadı", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return;
        }

        var parent = Directory.GetParent(Path.GetFullPath(rootPath));
        if (parent is null)
        {
            MessageBox.Show(this, "Navigation klasörünün üst dizini bulunamadı.", "Hata", MessageBoxButtons.OK, MessageBoxIcon.Error);
            return;
        }

        var outputRoot = Path.Combine(parent.FullName, "Navigation-Cleaned");
        var outputRegions = Path.Combine(outputRoot, "Regions");

        try
        {
            Directory.CreateDirectory(outputRegions);

            // Her çalıştırmada daima orijinal Navigation kaynağı okunur.
            // Önceden temizlenmiş çıktı tekrar girdi olarak kullanılmaz.
            var json = JsonNode.Parse(File.ReadAllText(sourceFile))
                ?? throw new InvalidDataException($"JSON boş: {Path.GetFileName(sourceFile)}");
            var result = ObstacleCleaner.ProcessRegion(json);

            var outputFile = Path.Combine(outputRegions, Path.GetFileName(sourceFile));
            File.WriteAllText(outputFile, json.ToJsonString(new JsonSerializerOptions { WriteIndented = false }));
            File.Copy(Path.Combine(rootPath, "Index.json"), Path.Combine(outputRoot, "Index.json"), true);

            status.Text = $"Bölge {id} temizlendi | {result.Processed:N0} geometri/bağlantı güncellendi | {result.Skipped:N0} atlandı";
            MessageBox.Show(this,
                $"Yalnızca geçerli bölge temizlendi: {id}\n\nDeğiştirilen geometri/bağlantı: {result.Processed:N0}\nAtlanan engel: {result.Skipped:N0}\n\nÇıktı dosyası:\n{outputFile}\n\nDiğer bölgeler değiştirilmedi.",
                "Bölge temizleme tamamlandı", MessageBoxButtons.OK, MessageBoxIcon.Information);
        }
        catch (Exception ex)
        {
            MessageBox.Show(this, $"Geçerli bölge temizlenirken hata oluştu:\n{ex.Message}", "Temizleme hatası", MessageBoxButtons.OK, MessageBoxIcon.Error);
        }
    }

    private void LoadSelectedRegion()
    {
        if (rootPath is null || regionBox.SelectedItem is not string id) return;
        var path = Path.Combine(rootPath, "Regions", id + ".json");
        try
        {
            using var doc = JsonDocument.Parse(File.ReadAllText(path));
            var data = RegionData.Parse(doc.RootElement);
            current = data;
            cleanCurrentButton.Enabled = true;
            canvas.ResetView();
            canvas.Invalidate();
            status.Text = $"Bölge {id} | Node: {data.Nodes.Count:N0} | Engel segmenti: {data.Nodes.Sum(n => n.Blockers.Count):N0} | Edge: {data.EdgeCount:N0}";
        }
        catch (Exception ex)
        {
            current = null;
            cleanCurrentButton.Enabled = false;
            canvas.Invalidate();
            MessageBox.Show(this, $"Bölge JSON dosyası okunamadı:\n{ex.Message}", "JSON hatası", MessageBoxButtons.OK, MessageBoxIcon.Error);
        }
    }

    private void DrawScene(Graphics g, Rectangle bounds)
    {
        g.Clear(Color.FromArgb(25, 29, 35));
        if (current is null || current.Nodes.Count == 0)
        {
            using var empty = new SolidBrush(Color.Gainsboro);
            g.DrawString("Navigation klasörünü açarak bir bölge yükleyin.", Font, empty, 24, 24);
            return;
        }

        var points = current.Nodes.SelectMany(n => n.WalkableParts.SelectMany(p => p))
            .Concat(current.Nodes.SelectMany(n => n.WalkableHoles.SelectMany(p => p))).ToList();
        if (points.Count == 0) points = current.Nodes.SelectMany(n => n.Vertices).ToList();
        if (points.Count == 0) points = current.Nodes.Select(n => new Point2(n.X, n.Y)).ToList();
        var minX = points.Min(p => p.X); var maxX = points.Max(p => p.X);
        var minY = points.Min(p => p.Y); var maxY = points.Max(p => p.Y);
        var spanX = Math.Max(0.001, maxX - minX); var spanY = Math.Max(0.001, maxY - minY);
        var scale = Math.Min((bounds.Width - 50) / spanX, (bounds.Height - 50) / spanY) * canvas.ZoomFactor;
        var ox = (bounds.Width - spanX * scale) / 2 + canvas.PanX;
        var oy = (bounds.Height - spanY * scale) / 2 + canvas.PanY;
        PointF Map(Point2 p) => new((float)(ox + (p.X - minX) * scale), (float)(bounds.Height - oy - (p.Y - minY) * scale));

        if (showMesh.Checked)
        {
            using var fill = new SolidBrush(Color.FromArgb(95, 70, 155, 125));
            using var pen = new Pen(Color.FromArgb(75, 150, 190, 160), 1);
            using var holeFill = new SolidBrush(Color.FromArgb(25, 29, 35));
            foreach (var node in current.Nodes)
            {
                foreach (var part in node.WalkableParts)
                {
                    if (part.Count < 3) continue;
                    var polygon = part.Select(Map).ToArray();
                    g.FillPolygon(fill, polygon);
                    g.DrawPolygon(pen, polygon);
                }
                foreach (var hole in node.WalkableHoles)
                {
                    if (hole.Count < 3) continue;
                    var polygon = hole.Select(Map).ToArray();
                    g.FillPolygon(holeFill, polygon);
                    g.DrawPolygon(pen, polygon);
                }
                if (node.WalkableParts.Count == 0 && node.Vertices.Count >= 3)
                {
                    var polygon = node.Vertices.Select(Map).ToArray();
                    g.FillPolygon(fill, polygon);
                    g.DrawPolygon(pen, polygon);
                }
            }
        }

        if (showBlockers.Checked)
        {
            using var pen = new Pen(Color.OrangeRed, 2.2f);
            foreach (var blocker in current.Nodes.SelectMany(n => n.Blockers))
                g.DrawLine(pen, Map(blocker.Start), Map(blocker.End));
        }

        if (showNpcs.Checked && int.TryParse(regionBox.SelectedItem?.ToString(), NumberStyles.Integer, CultureInfo.InvariantCulture, out var regionId))
        {
            var regionNpcs = npcPositions.Where(n => n.Region == regionId).ToList();
            using var npcBrush = new SolidBrush(Color.Gold);
            using var npcOutline = new Pen(Color.FromArgb(35, 25, 10), 1.2f);
            foreach (var npc in regionNpcs)
            {
                var p = Map(new Point2(npc.X, npc.Z));
                const float markerSize = 7f;
                g.FillEllipse(npcBrush, p.X - markerSize / 2, p.Y - markerSize / 2, markerSize, markerSize);
                g.DrawEllipse(npcOutline, p.X - markerSize / 2, p.Y - markerSize / 2, markerSize, markerSize);
            }
        }

        using var info = new SolidBrush(Color.WhiteSmoke);
        g.DrawString($"Bölge: {regionBox.SelectedItem}   |   Node: {current.Nodes.Count:N0}", Font, info, 12, 10);
    }

    private sealed record NpcPosition(int Id, int Region, double X, double Z);

    private sealed class Canvas : Panel
    {
        public Action<Graphics, Rectangle>? PaintScene { get; set; }
        public double ZoomFactor { get; private set; } = 1.0;
        public float PanX { get; private set; }
        public float PanY { get; private set; }
        public Canvas()
        {
            DoubleBuffered = true;
            BackColor = Color.FromArgb(25, 29, 35);
            TabStop = true;
            MouseEnter += (_, _) => Focus();
            MouseWheel += (_, e) =>
            {
                ZoomFactor = Math.Clamp(ZoomFactor * (e.Delta > 0 ? 1.20 : 1.0 / 1.20), 0.20, 30.0);
                Invalidate();
            };
        }
        protected override void OnPaint(PaintEventArgs e) { base.OnPaint(e); PaintScene?.Invoke(e.Graphics, ClientRectangle); }
        public void ResetView() { ZoomFactor = 1.0; PanX = 0; PanY = 0; Invalidate(); }
    }
}

internal sealed class RegionData
{
    public List<NodeData> Nodes { get; } = new();
    public int EdgeCount { get; private set; }

    public static RegionData Parse(JsonElement root)
    {
        var result = new RegionData();
        if (root.TryGetProperty("Nodes", out var nodes))
        {
            if (nodes.ValueKind == JsonValueKind.Object)
                foreach (var item in nodes.EnumerateObject()) result.Nodes.Add(NodeData.Parse(item.Value));
            else if (nodes.ValueKind == JsonValueKind.Array)
                foreach (var item in nodes.EnumerateArray()) result.Nodes.Add(NodeData.Parse(item));
        }
        if (root.TryGetProperty("Edges", out var edges) && edges.ValueKind == JsonValueKind.Object)
            result.EdgeCount = edges.EnumerateObject().Count();
        return result;
    }
}

internal sealed class NodeData
{
    public double X { get; private set; }
    public double Y { get; private set; }
    public List<Point2> Vertices { get; } = new();
    public List<List<Point2>> WalkableParts { get; } = new();
    public List<List<Point2>> WalkableHoles { get; } = new();
    public List<BlockerData> Blockers { get; } = new();

    public static NodeData Parse(JsonElement json)
    {
        var n = new NodeData { X = Number(json, "X"), Y = Number(json, "Y") };
        if (json.TryGetProperty("Vertices", out var vertices) && vertices.ValueKind == JsonValueKind.Array)
            foreach (var v in vertices.EnumerateArray()) n.Vertices.Add(new Point2(Number(v, "X"), Number(v, "Y")));
        if (json.TryGetProperty("WalkableParts", out var parts) && parts.ValueKind == JsonValueKind.Array)
        {
            foreach (var part in parts.EnumerateArray())
            {
                if (part.TryGetProperty("Outer", out var outer) && outer.ValueKind == JsonValueKind.Array)
                    n.WalkableParts.Add(outer.EnumerateArray().Select(v => new Point2(Number(v, "X"), Number(v, "Y"))).ToList());
                if (part.TryGetProperty("Holes", out var holes) && holes.ValueKind == JsonValueKind.Array)
                    foreach (var hole in holes.EnumerateArray())
                        if (hole.ValueKind == JsonValueKind.Array)
                            n.WalkableHoles.Add(hole.EnumerateArray().Select(v => new Point2(Number(v, "X"), Number(v, "Y"))).ToList());
            }
        }
        if (n.WalkableParts.Count == 0 && n.Vertices.Count >= 3)
            n.WalkableParts.Add(n.Vertices.ToList());
        if (json.TryGetProperty("Blockers", out var blockers) && blockers.ValueKind == JsonValueKind.Array)
            foreach (var b in blockers.EnumerateArray())
            {
                if (!b.TryGetProperty("Start", out var start) || !b.TryGetProperty("End", out var end)) continue;
                n.Blockers.Add(new BlockerData(new Point2(Number(start, "X"), Number(start, "Y")), new Point2(Number(end, "X"), Number(end, "Y"))));
            }
        return n;
    }

    private static double Number(JsonElement e, string name) =>
        e.TryGetProperty(name, out var value) && value.TryGetDouble(out var number) ? number : 0;
}

internal sealed record Point2(double X, double Y);
internal sealed record BlockerData(Point2 Start, Point2 End);