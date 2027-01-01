# NavMesh Engel Kaldırıcı

Silkroad `navmesh-retici` tarafından üretilen `Navigation/Index.json` ve `Navigation/Regions/*.json` verilerini görüntülemek ve güvenli engel temizleme araçlarını geliştirmek için C# Windows Forms uygulaması.

## Gereksinimler
- Windows 10/11
- .NET 8 SDK

## Çalıştırma
Visual Studio ile `NavMeshEngelKaldirici.sln` dosyasını açın veya proje klasöründe:

```powershell
dotnet run --project NavMeshEngelKaldirici.csproj
```

Uygulamada `Navigation` klasörünü açın. Kaynak JSON dosyaları değiştirilmez.

## Veri biçimi
Girdi, [navmesh-retici](https://github.com/kahraman404-blip/navmesh-retici) projesinin ürettiği `Index.json` ve `Regions/<region-id>.json` dosyalarıdır. Koordinat düzleminde `X/Y` zemin düzlemi, `Height` yüksekliktir.

## Güvenlik
Bu ilk aşama görüntüleyicidir. Açık/eksik blocker çizgilerinden engel poligonu uydurup NavMesh silmez. Temizleme algoritması, kapalı sınırlar ve yürünebilir taraf doğrulaması tamamlanmadan otomatik silme yapmayacaktır.
