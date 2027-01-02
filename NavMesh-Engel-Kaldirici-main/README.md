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

- Her terrain hücresi kendi dörtgen sınırı ve o hücreye ait blocker segmentleriyle ayrı ayrı bölünür.
- Blocker çizgileri, hücre sınırıyla birlikte nodelanıp Polygonizer ile gerçek yüzlere ayrılır.
- Her yüz, blocker kayıtlarındaki `WalkablePoint` örnekleriyle sınıflandırılır: yürünebilir taraftaki yüzler korunur, örnek noktası bulunmayan karşı yüzler engel alanı kabul edilerek NavMesh geometrisinden çıkarılır.
- Engel çizgilerinin çevresindeki karakter geçiş payı, arayüzdeki **Karakter yarıçapı** ayarıyla buffer olarak uygulanır. Bu değer başlangıçta 0,5 birimdir; daha küçük değer daha dar, büyük değer daha geniş temizleme alanı üretir. Çizgiler kapalı bir yüz oluşturacak kadar tamamlanmamışsa yüz sınıflandırması güvenli tarafta kalır.
- Yalnızca `Kind = terrain` yürünebilir hücre geometrileri kesilir. Engel alanının dışında kalan yürünebilir geometri korunur.
- Kesim sonrası geometri yalnızca `WalkableParts` alanında saklanır. Aynı koordinatlar `Vertices` içinde ikinci kez tutulmaz; boş `Holes` alanları yazılmaz. Aynı doğru üzerindeki gereksiz ara köşeler kaldırılır.
- Kesilen engel alanıyla kesişen `walk` portal bağlantıları kaldırılır. Teleport bağlantıları değiştirilmez.
- JSON çıktısı boşluksuz yazılır. Kesim bir Node içinde birden fazla bağımsız yürünebilir alan oluşturursa bu alanlar ayrı Node kimliklerine dönüştürülür ve portal bağlantıları en yakın ilgili parçaya atanır.
- Temizlenmiş Node kayıtlarından `Blockers` alanı tamamen kaldırılır.
- Harita önizlemesinde fare tekerleğiyle yakınlaştırma/uzaklaştırma yapılabilir.
- Hem tüm bölgeleri hem yalnızca seçili bölgeyi temizleme seçenekleri vardır.
- Her çalıştırmada orijinal `Navigation` kaynakları okunur; `Navigation-Cleaned` tekrar girdi olarak kullanılmaz.

## Deneysel karakter geçiş payı

Karakter yarıçapı ayarı, blocker segmentlerinin çevresindeki temizleme bandını genişletir. Karşılıklı engeller arasındaki geçiş mesafesi bu bantlar nedeniyle daralabilir veya kapanabilir. Bu ilk deneme, gerçek oyun karakteri çarpışma ölçüsünü otomatik keşfetmez ve tüm erişilebilirlik/topolojik takılma durumlarını tek başına garanti etmez; farklı yarıçap değerleriyle önizleme ve oyun içi test yapılmalıdır.

## Önemli çıktı bilgisi

Çoklu poligon veya delik oluşan Node'larda `WalkableParts` yeni geometri alanıdır. Temizlenmiş JSON'u kullanan sonraki uygulama/rota okuyucusu bu alanı okumalıdır; yalnızca eski `Vertices` alanını kullanan bir okuyucu bu karmaşık geometrileri temsil edemez. Uygulamanın önizlemesi `WalkableParts` alanını destekler.
