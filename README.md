# NavMesh Engel Kaldırıcı

Silkroad `navmesh-retici` tarafından üretilen `Navigation/Index.json` ve `Navigation/Regions/*.json` verilerini incelemek ve blocker geometrilerini yürünebilir NavMesh alanlarından çıkarmak için C# Windows Forms uygulaması.

## Gereksinimler
- Windows 10/11
- .NET 8 SDK

## Çalıştırma

Visual Studio ile `NavMeshEngelKaldirici.sln` dosyasını açın veya proje klasöründe:

```powershell
dotnet run --project NavMeshEngelKaldirici.csproj
```

Uygulamada `Navigation` klasörünü açın. Kaynak JSON dosyaları değiştirilmez; sonuç `Navigation-Cleaned` klasörüne yazılır.

## Geometrik temizleme

- Bütün Node'lardaki blocker segmentleri birlikte değerlendirilir; komşu hücrelerde devam eden sınır parçaları tek global çizgi ağı olarak birleştirilir.
- Açık engel çizgileri, ayarlanan mesafe kadar 360 derece yuvarlak uçlu tamponla genişletilir. Varsayılan değer 2 oyun birimidir.
- Birbirine bağlanıp kapalı halka oluşturan blocker çizgilerinin iç alanı da engel kabul edilir ve tamponla birlikte yürünebilir alandan çıkarılır.
- Yalnızca `Kind = terrain` yürünebilir hücre geometrileri kesilir. Engel alanının dışında kalan yürünebilir geometri korunur.
- Tek, deliksiz poligon sonucu `Vertices` alanına yazılır. Birden fazla kopuk yürünebilir ada oluşursa Node ayrı Node kayıtlarına bölünür; `Edges.From` ve `Edges.To` ilgili yeni Node kimliklerine taşınır. Delik içeren poligonlarda doğru geometri `WalkableParts` alanında `Outer` ve `Holes` halkalarıyla saklanır; tek-poligon `Vertices` alanı bu durumda boş bırakılır.
- Engel tamponuyla kesişen `walk` portal bağlantıları kaldırılır. Teleport bağlantıları değiştirilmez.
- Geometri işlemi NetTopologySuite kullanır. Hücre sınırlarında devam eden blocker uçları 0,01 birim hassasiyette birleştirilir. Kesim bir Node içinde birden fazla bağımsız yürünebilir alan oluşturursa bu alanlar ayrı Node kimliklerine dönüştürülür ve portal bağlantıları en yakın ilgili parçaya atanır.
- Hem tüm bölgeleri hem yalnızca seçili bölgeyi temizleme seçenekleri vardır.
- Her çalıştırmada orijinal `Navigation` kaynakları okunur; `Navigation-Cleaned` tekrar girdi olarak kullanılmaz.

## Önemli çıktı bilgisi

Çoklu poligon veya delik oluşan Node'larda `WalkableParts` yeni geometri alanıdır. Temizlenmiş JSON'u kullanan sonraki uygulama/rota okuyucusu bu alanı okumalıdır; yalnızca eski `Vertices` alanını kullanan bir okuyucu bu karmaşık geometrileri temsil edemez. Uygulamanın önizlemesi `WalkableParts` alanını destekler.
