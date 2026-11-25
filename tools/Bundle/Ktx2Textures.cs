// PNG -> KTX2 for the mod, with the game's own libraries: Brutal.Stb reads the PNG, and the game's
// Ktx.dll (libktx 4.4) builds the mip chain into a KTX2, Basis-UASTC encodes it, Zstandard-compresses
// it and writes it. Beside each .ktx2 goes a .toml (KSA.TextureManifest) naming the GPU format the
// game transcodes it to on load: BC7 for colour and PBR, BC5 for normal maps, the formats stock parts
// ship in. UASTC is built to transcode to BC7 with little loss.
using System.Text;
using Brutal;
using Brutal.KtxApi;

static class Ktx2Textures
{
    public enum Kind { Colour, Normal }

    const uint VkFormatR8G8B8A8Unorm = 37;   // linear, as stock diffuse (BC7_UNORM) and the PNG path

    public static KtxTranscodeFmt GpuFormat(Kind kind) => kind == Kind.Normal ? KtxTranscodeFmt.Bc5Rg : KtxTranscodeFmt.Bc7Rgba;

    /// Writes ktxPath (and its .toml) from pngPath unless both are newer than the PNG.
    /// Returns true if it encoded.
    public static bool Encode(string pngPath, string ktxPath, Kind kind)
    {
        string tomlPath = Path.ChangeExtension(ktxPath, ".toml");
        DateTime source = File.GetLastWriteTimeUtc(pngPath);
        bool fresh = File.Exists(ktxPath) && File.Exists(tomlPath)
            && File.GetLastWriteTimeUtc(ktxPath) >= source && File.GetLastWriteTimeUtc(tomlPath) >= source;
        if (!fresh)
        {
            var (width, height, rgba) = ReadPng(pngPath);
            var levels = MipChain(width, height, rgba, kind);
            WriteKtx2(ktxPath, width, height, levels);
            File.WriteAllText(tomlPath, $"mipMaps = true\nscblockformatfamily = {(int)GpuFormat(kind)}\n");
        }
        return !fresh;
    }

    static (int, int, byte[]) ReadPng(string path)
    {
        var texture = Brutal.TextureApi.Stb.Loader.LoadFromFile(path, Brutal.TextureApi.Stb.Loader.LoadSettings.ForceRgba8);
        try
        {
            return (texture.Extent.X, texture.Extent.Y, texture.Data.ToArray());
        }
        finally
        {
            texture.Destroy();
        }
    }

    /// Box-filtered halvings down to 1 x 1. A normal map's halvings are renormalised (x, y in R, G).
    static List<byte[]> MipChain(int width, int height, byte[] rgba, Kind kind)
    {
        var levels = new List<byte[]> { rgba };
        int w = width, h = height;
        Span<float> sum = stackalloc float[4];
        while (w > 1 || h > 1)
        {
            int nw = Math.Max(1, w / 2), nh = Math.Max(1, h / 2);
            byte[] src = levels[^1], dst = new byte[nw * nh * 4];
            for (int y = 0; y < nh; y++)
                for (int x = 0; x < nw; x++)
                {
                    sum.Clear();
                    int n = 0;
                    for (int dy = 0; dy < 2; dy++)
                        for (int dx = 0; dx < 2; dx++)
                        {
                            int sx = Math.Min(w - 1, 2 * x + dx), sy = Math.Min(h - 1, 2 * y + dy);
                            int i = (sy * w + sx) * 4;
                            for (int c = 0; c < 4; c++)
                                sum[c] += src[i + c];
                            n++;
                        }
                    int o = (y * nw + x) * 4;
                    if (kind == Kind.Normal)
                    {
                        double nx = sum[0] / n / 127.5 - 1, ny = sum[1] / n / 127.5 - 1, nz = sum[2] / n / 127.5 - 1;
                        double len = Math.Max(1e-6, Math.Sqrt(nx * nx + ny * ny + nz * nz));
                        dst[o] = ToByte((nx / len + 1) * 127.5);
                        dst[o + 1] = ToByte((ny / len + 1) * 127.5);
                        dst[o + 2] = ToByte((nz / len + 1) * 127.5);
                        dst[o + 3] = ToByte(sum[3] / n);
                    }
                    else
                        for (int c = 0; c < 4; c++)
                            dst[o + c] = ToByte(sum[c] / n);
                }
            levels.Add(dst);
            w = nw;
            h = nh;
        }
        return levels;
    }

    static byte ToByte(double v) => (byte)Math.Clamp(Math.Round(v), 0, 255);

    static void WriteKtx2(string path, int width, int height, List<byte[]> levels)
    {
        var info = new KtxTextureCreateInfo
        {
            VkFormat = VkFormatR8G8B8A8Unorm,
            BaseWidth = (uint)width,
            BaseHeight = (uint)height,
            BaseDepth = 1,
            NumDimensions = 2,
            NumLevels = (uint)levels.Count,
            NumLayers = 1,
            NumFaces = 1,
            IsArray = false,
            GenerateMipmaps = false,
        };
        Check(KtxTexture2.Create(in info, KtxTextureCreateStorageEnum.TextureCreateAllocStorage, out KtxTexture2Handle texture), "create");
        try
        {
            for (int level = 0; level < levels.Count; level++)
                Check(texture.SetImageFromMemory((uint)level, 0, 0, levels[level]), $"level {level}");
            var basis = KtxBasisParams.Create();
            basis.Uastc = true;
            basis.UastcFlags = KtxPackUastcFlagBits.LevelDefault | KtxPackUastcFlagBits.FavorBc7Error;
            basis.ThreadCount = (uint)Environment.ProcessorCount;
            Check(texture.CompressBasisEx(in basis), "UASTC encode");
            Check(texture.DeflateZstd(18), "Zstandard");
            Check(texture.WriteToNamedFile(Encoding.UTF8.GetBytes(path + "\0")), "write");
        }
        finally
        {
            texture.Destroy();
        }
    }

    static void Check(KtxErrorCode code, string what)
    {
        if (code != KtxErrorCode.Success)
            throw new InvalidOperationException($"KTX2 {what}: {code}");
    }

    /// Loads ktxPath as the game does (transcoding to the .toml's GPU format) and says what came out.
    /// Also transcodes level 0 to RGBA and compares it with the PNG: the PSNR of the round trip.
    public static string Verify(string ktxPath, string pngPath, Kind kind)
    {
        var settings = new Brutal.TextureApi.Ktx.Loader.LoadSettings { SuperCompressionTranscodeFormat = GpuFormat(kind) };
        var gpu = Brutal.TextureApi.Ktx.Loader.LoadFromFile(ktxPath, settings);
        string format;
        int levels;
        try
        {
            format = gpu.Format.ToString();
            levels = gpu.LevelCount;
        }
        finally
        {
            gpu.Destroy();
        }
        var rgbaSettings = new Brutal.TextureApi.Ktx.Loader.LoadSettings { SuperCompressionTranscodeFormat = KtxTranscodeFmt.Rgba32 };
        var rgba = Brutal.TextureApi.Ktx.Loader.LoadFromFile(ktxPath, rgbaSettings);
        double psnr;
        try
        {
            byte[] decoded = rgba.ImageData(0, 0, 0).ToArray();
            var (_, _, source) = ReadPng(pngPath);
            int channels = kind == Kind.Normal ? 2 : 3;
            double se = 0;
            long count = 0;
            for (int i = 0; i + 3 < Math.Min(decoded.Length, source.Length); i += 4)
                for (int c = 0; c < channels; c++)
                {
                    double d = decoded[i + c] - source[i + c];
                    se += d * d;
                    count++;
                }
            double mse = se / Math.Max(1, count);
            psnr = mse <= 1e-12 ? double.PositiveInfinity : 10 * Math.Log10(255.0 * 255.0 / mse);
        }
        finally
        {
            rgba.Destroy();
        }
        return $"{format}, {levels} mips, {(double.IsPositiveInfinity(psnr) ? "lossless" : $"{psnr:F1} dB")} vs PNG";
    }
}
