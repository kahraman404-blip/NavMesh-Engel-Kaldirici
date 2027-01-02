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

- Bütün Node'lardaki blocker segmentleri birlikte değerlendirilir; komşu hücrelerde devam eden sınır parçaları 0,01 birim hassasiyetle bağlı gruplara ayrılır.
- Kare oluşturma, tampon veya kalınlaştırma yoktur.
- Kapalı blocker çizgi grupları doğrudan poligon alanına dönüştürülür.
- Açık kalan çizgi grupları, yalnızca kendi bağlı noktalarını kapsayan içbükey (concave) hull alanıyla tamamlanır. Güvenli taraftaki `WalkablePoint` bu alanın içine giriyorsa daha sıkı kapsama denenir; güvenli nokta hâlâ içeride kalıyorsa grup kesilmez.
- Bulunan engel alanları ve kesimden sonra kalan yürünebilir geometriler, yerel boyutlarına göre TopologyPreservingSimplifier ile sadeleştirilir. Tolerans, ilgili geometrinin en büyük boyutunun %0,5'i veya en az 0,01 birimdir.
- Yalnızca `Kind = terrain` yürünebilir hücre geometrileri kesilir. Engel alanının dışında kalan yürünebilir geometri korunur.
- Kesim sonrası geometri yalnızca `WalkableParts` alanında saklanır. Aynı koordinatlar `Vertices` içinde ikinci kez tutulmaz; boş `Holes` alanları yazılmaz. Aynı doğru üzerindeki gereksiz ara köşeler kaldırılır.
- Kesilmiş engel alanıyla kesişen `walk` portal bağlantıları kaldırılır. Teleport bağlantıları değiştirilmez.
- JSON çıktısı boşluksuz yazılır. Kesim bir Node içinde birden fazla bağımsız yürünebilir alan oluşturursa bu alanlar ayrı Node kimliklerine dönüştürülür ve portal bağlantıları en yakın ilgili parçaya atanır.
- Hem tüm bölgeleri hem yalnızca seçili bölgeyi temizleme seçenekleri vardır.
- Her çalıştırmada orijinal `Navigation` kaynakları okunur; `Navigation-Cleaned` tekrar girdi olarak kullanılmaz.

## Önemli çıktı bilgisi

Çoklu poligon veya delik oluşan Node'larda `WalkableParts` yeni geometri alanıdır. Temizlenmiş JSON'u kullanan sonraki uygulama/rota okuyucusu bu alanı okumalıdır; yalnızca eski `Vertices` alanını kullanan bir okuyucu bu karmaşık geometrileri temsil edemez. Uygulamanın önizlemesi `WalkableParts` alanını destekler.
