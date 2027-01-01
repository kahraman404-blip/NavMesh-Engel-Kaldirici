# NavMesh Engel Kaldırıcı

Silkroad `navmesh-retici` tarafından üretilen `Navigation/Index.json` ve `Navigation/Regions/*.json` verilerini görüntülemek ve engeller nedeniyle geçilmemesi gereken NavMesh graph bağlantılarını kaldırmak için C# Windows Forms uygulaması.

## Gereksinimler
- Windows 10/11
- .NET 8 SDK

## Çalıştırma

Visual Studio ile `NavMeshEngelKaldirici.sln` dosyasını açın veya proje klasöründe:

```powershell
dotnet run --project NavMeshEngelKaldirici.csproj
```

Uygulamada `Navigation` klasörünü açın. Kaynak JSON dosyaları değiştirilmez; çıktı `Navigation-Cleaned` klasörüne yazılır.

## Temizleme davranışı

- NavMesh node/hücre geometrileri ve `Vertices` alanları değiştirilmez.
- Yalnızca `Type = walk` olan, gerçek portal geometrisi `Line` ile verilmiş graph bağlantıları değerlendirilir.
- Portal çizgisi mevcut bir blocker sınırını kesiyorsa o yönlü bağlantı kaldırılır.
- Portal tamamen blocker'ın `WalkablePoint` ile belirlenen yürünebilir tarafında kalıyor ve sınırdan ayarlanan mesafeden (varsayılan 2 oyun birimi) yakınsa bağlantı kaldırılır.
- Genişletme engelin diğer tarafına uygulanmaz.
- Teleport bağlantıları ve çizgi geometrisi olmayan bağlantılar değiştirilmez.
- Blocker verisi eksik veya belirsizse o blocker atlanır; geometri uydurulmaz.
- Hem tüm bölgeleri hem yalnızca seçili bölgeyi temizleme seçenekleri vardır.
- Her çalıştırmada orijinal `Navigation` kaynakları okunur; `Navigation-Cleaned` tekrar girdi olarak kullanılmaz.

Bu işlem hücreleri bölmez veya silmez; engel yakınındaki geçiş bağlantılarını graph'tan kaldırır. Sonuç gerçek oyun rotalarında kullanılmadan önce örnek bölgelerde görsel ve davranışsal olarak doğrulanmalıdır.
