# NavMesh Dünya Görüntüleyici

Silkroad Navigation verilerini ve oyun dünyası konum verilerini görüntülemek için C# Windows Forms uygulaması.

## Gereksinimler
- Windows 10/11
- .NET 8 SDK

## Kullanım
1. Visual Studio ile `NavMeshEngelKaldirici.sln` dosyasını açın.
2. Uygulamayı çalıştırın.
3. `Navigation` klasörünü seçin. Klasörde `Index.json` ve `Regions/*.json` bulunmalıdır.
4. Bölge listesinden haritayı açın.

Uygulama kaynak Navigation dosyalarını değiştirmez.

## Dünya verileri
`Data/World` altındaki JSON veri kümeleri uygulama başlangıcında kullanılmak üzere dağıtım klasörüne kopyalanır:
- `Npcs/positions.json`: NPC konumları
- `Teleports/points.json`: ışınlanma noktaları
- `Teleports/links.json`: ışınlanma bağlantıları
- `Teleports/buildings.json`: ışınlanma binaları
- `Objects/positions.json`: dünya nesneleri

Harita görünümü bölge bazlıdır. NavMesh ve NPC katmanları ayrı ayrı açılıp kapatılabilir.
