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
- Bağlantılı blocker çizgileri engel grupları olarak birleştirilir. Her grubun tamamını kapsayan, dünya eksenlerine paralel en küçük kare oluşturulur; engel geometrisi genişletilmez.
- Engel grubu üçgen, beşgen, çizgi veya düzensiz bir şekil olsa da aynı kare alan üzerinden temizlenir.
- Yalnızca `Kind = terrain` yürünebilir hücre geometrileri kesilir. Engel alanının dışında kalan yürünebilir geometri korunur.
- Kesim sonrası geometri yalnızca `WalkableParts` alanında saklanır. Aynı koordinatlar `Vertices` içinde ikinci kez tutulmaz; boş `Holes` alanları yazılmaz. Aynı doğru üzerindeki gereksiz ara köşeler kaldırılır.
- Kare engel alanıyla kesişen `walk` portal bağlantıları kaldırılır. Teleport bağlantıları değiştirilmez.
- Geometri işlemi NetTopologySuite kullanır. Hücre sınırlarında devam eden blocker uçları 0,01 birim hassasiyette birleştirilir. JSON çıktısı boşluksuz yazılır. Kesim bir Node içinde birden fazla bağımsız yürünebilir alan oluşturursa bu alanlar ayrı Node kimliklerine dönüştürülür ve portal bağlantıları en yakın ilgili parçaya atanır.
- Hem tüm bölgeleri hem yalnızca seçili bölgeyi temizleme seçenekleri vardır.
- Her çalıştırmada orijinal `Navigation` kaynakları okunur; `Navigation-Cleaned` tekrar girdi olarak kullanılmaz.

## Önemli çıktı bilgisi

Çoklu poligon veya delik oluşan Node'larda `WalkableParts` yeni geometri alanıdır. Temizlenmiş JSON'u kullanan sonraki uygulama/rota okuyucusu bu alanı okumalıdır; yalnızca eski `Vertices` alanını kullanan bir okuyucu bu karmaşık geometrileri temsil edemez. Uygulamanın önizlemesi `WalkableParts` alanını destekler.
