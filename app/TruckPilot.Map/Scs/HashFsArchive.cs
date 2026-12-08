// Reader for SCS "HashFS v2" archives (.scs files, game version 1.50+).
// Format per the community documentation and the MIT-licensed ts-map project (c) 2017 Dario Wouters.
using System.Buffers.Binary;
using System.IO.Compression;
using System.Text;

namespace TruckPilot.Map.Scs;

public sealed class HashFsArchive : IDisposable
{
    private const uint Magic = 0x23534353;      // "SCS#"
    private const uint HashMethodCity = 0x59544943; // "CITY"

    private enum Compression { None = 0, Zlib = 1, ZlibHeaderless = 2, GDeflate = 3, Zstd = 4 }

    private readonly record struct Entry(bool IsDirectory, bool HasPlain, long Offset, uint CompressedSize, uint Size, Compression Method);

    private readonly FileStream _stream;
    private readonly Dictionary<ulong, Entry> _entries = new();
    private readonly object _lock = new();

    public string Path { get; }
    public ushort Salt { get; }
    public int EntryCount => _entries.Count;

    public HashFsArchive(string path)
    {
        Path = path;
        _stream = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite);
        try
        {
            Span<byte> h = stackalloc byte[0x2C];
            _stream.ReadExactly(h);
            if (BinaryPrimitives.ReadUInt32LittleEndian(h) != Magic) throw new InvalidDataException($"{path}: not an SCS# archive");
            ushort version = BinaryPrimitives.ReadUInt16LittleEndian(h[4..]);
            if (version != 2) throw new NotSupportedException($"{path}: HashFS version {version} is not supported (need 2)");
            Salt = BinaryPrimitives.ReadUInt16LittleEndian(h[6..]);
            if (BinaryPrimitives.ReadUInt32LittleEndian(h[8..]) != HashMethodCity) throw new InvalidDataException($"{path}: unknown hash method");
            uint entryCount = BinaryPrimitives.ReadUInt32LittleEndian(h[0x0C..]);
            uint entryTableSize = BinaryPrimitives.ReadUInt32LittleEndian(h[0x10..]);
            uint metadataCount = BinaryPrimitives.ReadUInt32LittleEndian(h[0x14..]);
            uint metadataTableSize = BinaryPrimitives.ReadUInt32LittleEndian(h[0x18..]);
            long entryTableOffset = BinaryPrimitives.ReadInt64LittleEndian(h[0x1C..]);
            long metadataTableOffset = BinaryPrimitives.ReadInt64LittleEndian(h[0x24..]);

            byte[] entries = Inflate(ReadRaw(entryTableOffset, (int)entryTableSize), (int)entryCount * 16, Compression.Zlib);
            byte[] meta = Inflate(ReadRaw(metadataTableOffset, (int)metadataTableSize), (int)metadataCount * 4, Compression.Zlib);

            for (int i = 0; i < entryCount; i++)
            {
                var e = entries.AsSpan(i * 16, 16);
                ulong hash = BinaryPrimitives.ReadUInt64LittleEndian(e);
                int metaIndex = (int)BinaryPrimitives.ReadUInt32LittleEndian(e[8..]);
                int metaCount = BinaryPrimitives.ReadUInt16LittleEndian(e[12..]);
                bool isDir = (BinaryPrimitives.ReadUInt16LittleEndian(e[14..]) & 1) != 0;

                var entry = new Entry(isDir, false, 0, 0, 0, Compression.None);
                bool hasPrimary = false;
                for (int j = 0; j < metaCount; j++)
                {
                    uint m = BinaryPrimitives.ReadUInt32LittleEndian(meta.AsSpan((metaIndex + j) * 4));
                    uint type = m >> 24;
                    int at = (int)(m & 0xFFFFFF) * 4;
                    // 128 plain, 129 directory, 130..132 mip payloads: prefer primary 128/129 over mip payloads.
                    if (type is >= 128 and <= 132 && (!hasPrimary || type is 128 or 129))
                    {
                        uint d0 = BinaryPrimitives.ReadUInt32LittleEndian(meta.AsSpan(at));
                        uint d1 = BinaryPrimitives.ReadUInt32LittleEndian(meta.AsSpan(at + 4));
                        uint d3 = BinaryPrimitives.ReadUInt32LittleEndian(meta.AsSpan(at + 12));
                        entry = new Entry(isDir, true, d3 * 16L, d0 & 0x0FFFFFFF, d1 & 0x0FFFFFFF, (Compression)(d0 >> 28));
                        if (type is 128 or 129) hasPrimary = true;
                    }
                }
                _entries[hash] = entry;
            }
        }
        catch
        {
            _stream.Dispose();
            throw;
        }
    }

    private ulong HashOf(string path)
    {
        path = path.Replace('\\', '/').Trim('/');
        return CityHash.Hash64(Salt != 0 ? Salt + path : path);
    }

    public bool Exists(string path) => _entries.ContainsKey(HashOf(path));

    /// <summary>Reads a file's uncompressed contents, or null if the archive doesn't contain it.</summary>
    public byte[]? ReadFile(string path)
    {
        if (!_entries.TryGetValue(HashOf(path), out var e) || !e.HasPlain) return null;
        return ReadEntry(e);
    }

    /// <summary>Lists a directory. Returns null if it doesn't exist in this archive.</summary>
    public (List<string> Dirs, List<string> Files)? ListDirectory(string path)
    {
        if (!_entries.TryGetValue(HashOf(path), out var e) || !e.IsDirectory || !e.HasPlain) return null;
        byte[] d = ReadEntry(e);
        var dirs = new List<string>();
        var files = new List<string>();
        if (d.Length < 4) return (dirs, files);
        int count = (int)BinaryPrimitives.ReadUInt32LittleEndian(d);
        if (count < 0 || 4L + count > d.Length) throw new InvalidDataException($"{Path}: invalid directory listing count {count}");
        int strAt = 4 + count;
        for (int i = 0; i < count; i++)
        {
            int len = d[4 + i];
            if (strAt + len > d.Length) throw new InvalidDataException($"{Path}: directory entry runs past end");
            string name = Encoding.UTF8.GetString(d, strAt, len);
            strAt += len;
            if (name.StartsWith('/')) dirs.Add(name[1..]); else files.Add(name);
        }
        return (dirs, files);
    }

    private byte[] ReadEntry(Entry e)
    {
        byte[] raw = ReadRaw(e.Offset, (int)e.CompressedSize);
        if (e.Method == Compression.None) return raw;
        return Inflate(raw, (int)e.Size, e.Method);
    }

    private byte[] ReadRaw(long offset, int size)
    {
        var buf = new byte[size];
        lock (_lock)
        {
            _stream.Position = offset;
            _stream.ReadExactly(buf);
        }
        return buf;
    }

    private byte[] Inflate(byte[] raw, int size, Compression method)
    {
        var dest = new byte[size];
        using var ms = new MemoryStream(raw);
        using Stream z = method switch
        {
            Compression.Zlib => new ZLibStream(ms, CompressionMode.Decompress),
            Compression.ZlibHeaderless => new DeflateStream(ms, CompressionMode.Decompress),
            _ => throw new NotSupportedException($"{Path}: compression method {method} is not supported yet"),
        };
        int read = 0;
        while (read < size)
        {
            int n = z.Read(dest, read, size - read);
            if (n == 0) break;
            read += n;
        }
        if (read != size) throw new InvalidDataException($"{Path}: expected {size} bytes, inflated {read}");
        return dest;
    }

    public void Dispose() => _stream.Dispose();
}
