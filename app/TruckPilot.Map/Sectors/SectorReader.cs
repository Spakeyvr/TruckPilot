// Reader for map sector ".base" files, map format version 907 (game 1.59 - 1.62).
// Item layouts per the community map-docs wiki and the MIT-licensed ts-map project (c) 2017 Dario Wouters.
// Items have no length prefix, so every item type in the file must be walked exactly; a successful
// parse ends precisely at the end of the file, which Parse() enforces.
using System.Buffers.Binary;
using System.Numerics;

namespace TruckPilot.Map.Sectors;

public static class SectorReader
{
    public const int SupportedVersion = 907;
    private const int KdopItemSize = 57;       // u32 type, u64 uid, 10 floats k-DOP, u32 flags, u8 view distance
    private const int VegetationSphereSize = 0x14;
    private const int NodeSize = 56;

    public static Sector Parse(string name, byte[] data)
    {
        var sector = new Sector { Name = name };
        var r = new Cursor(data);
        sector.Version = (int)r.U32();
        if (sector.Version != SupportedVersion)
            throw new NotSupportedException($"{name}: map format version {sector.Version}, this reader supports {SupportedVersion}");
        r.Skip(8 + 4);                         // game id token, game map version
        sector.ItemCount = r.Count();

        int prevType = 0, prevStart = 0;
        for (int i = 0; i < sector.ItemCount; i++)
        {
            int start = r.Pos;
            int type = (int)r.U32();
            if (type is < 1 or > 49)
                throw new InvalidDataException($"{name}: item {i} at 0x{start:X} has invalid type {type}; previous item was type {prevType} at 0x{prevStart:X}");
            ulong uid = r.U64();
            r.Skip(40);                        // k-DOP bounding box
            uint flags = r.U32();
            r.Skip(1);                         // view distance
            sector.ItemTypeCounts[type] = sector.ItemTypeCounts.GetValueOrDefault(type) + 1;

            switch (type)
            {
                case 1:  // Terrain (only here when parented by a far model)
                    r.Skip(0xEE); r.SkipItems(r.Count(), VegetationSphereSize); QuadInfo(ref r); QuadInfo(ref r); r.Skip(0x20); break;
                case 2:  // Buildings
                    r.Skip(0x2C); r.SkipItems(r.Count(), 4); break;
                case 3:  // Road
                    sector.Roads.Add(ReadRoad(ref r, uid, flags)); break;
                case 4:  // Prefab
                    sector.Prefabs.Add(ReadPrefab(ref r, uid, flags)); break;
                case 5:  // Model
                    r.Skip(0x18); r.SkipItems(r.Count(), 8); r.Skip(0x24); break;
                case 6:  // Company: city token, prefab uid, company token, node uid (order checked on the 1.62 map), then spots
                {
                    var company = new CompanyItem { Uid = uid, City = r.U64(), PrefabUid = r.U64() };
                    company.Company = r.U64(); company.NodeUid = r.U64();
                    sector.Companies.Add(company);
                    r.SkipItems(r.Count(), 12); break;
                }
                case 7:  // Service
                case 35: // Fuel pump
                    r.Skip(0x10); r.SkipItems(r.Count(), 8); break;
                case 8:  // Cut plane
                    r.SkipItems(r.Count(), 8); break;
                case 12: // City
                    r.Skip(8 + 4 + 4 + 8); break;
                case 18: // Map overlay
                    r.Skip(8 + 8); break;
                case 19: // Ferry
                    r.Skip(8 + 8 + 8 + 12); break;
                case 22: // Garage
                    r.Skip(0x1C); r.SkipItems(r.Count(), 8); break;
                case 34: SkipTrigger(ref r); break;
                case 36: SkipSign(ref r); break;
                case 37: // Bus stop: city token, linked prefab uid, node uid
                    r.Skip(8 + 8 + 8); break;
                case 38: // Traffic area
                    r.SkipItems(r.Count(), 8); r.SkipItems(r.Count(), 8); r.Skip(12); break;
                case 39: // Bezier patch
                    r.Skip(0xF1); r.SkipItems(r.Count(), VegetationSphereSize); QuadInfo(ref r); break;
                case 41: // Trajectory
                    r.SkipItems(r.Count(), 8); r.Skip(8); r.SkipItems(r.Count(), 0x1C); r.SkipItems(r.Count(), 0x10); r.SkipItems(r.Count(), 8); break;
                case 42: // Map area
                {
                    int areaNodes = r.Count();
                    var nodes = new ulong[areaNodes];
                    for (int n = 0; n < areaNodes; n++) nodes[n] = r.U64();
                    sector.MapAreas.Add(new MapAreaItem { Uid = uid, Flags = flags, NodeUids = nodes, ColorIndex = r.U32() });
                    break;
                }
                case 44: SkipCurve(ref r); break;
                case 46: SkipCutscene(ref r); break;
                case 48: // Visibility area
                    r.Skip(0x10); r.SkipItems(r.Count(), 8); break;
                default:
                    throw new InvalidDataException($"{name}: item {i} at 0x{start:X} has unhandled type {type}; previous item was type {prevType} at 0x{prevStart:X}");
            }
            prevType = type; prevStart = start;
        }

        int nodeCount = r.Count();
        sector.Nodes.Capacity = nodeCount;
        for (int i = 0; i < nodeCount; i++)
        {
            var n = new MapNode { Uid = r.U64() };
            n.Position = new Vector3(r.S32() / 256f, r.S32() / 256f, r.S32() / 256f);
            float w = r.F32(), x = r.F32(), y = r.F32(), z = r.F32();
            n.Rotation = new Quaternion(x, y, z, w);
            n.BackwardItemUid = r.U64();
            n.ForwardItemUid = r.U64();
            n.Flags = r.U32();
            sector.Nodes.Add(n);
        }
        r.SkipItems(r.Count(), 8);             // UIDs of items shown only inside a visibility area

        if (r.Pos != data.Length)
            throw new InvalidDataException($"{name}: parse ended at 0x{r.Pos:X} but the file is 0x{data.Length:X} bytes");
        return sector;
    }

    private static RoadItem ReadRoad(ref Cursor r, ulong uid, uint flags)
    {
        var road = new RoadItem { Uid = uid, Flags = flags };
        road.RoadFlags = r.U32();
        road.RoadLook = r.U64();
        road.RightLanesVariant = r.U64();
        road.LeftLanesVariant = r.U64();
        road.RightTemplateVariant = r.U64();
        road.LeftTemplateVariant = r.U64();
        r.Skip(4 * 8);                         // edge models
        r.Skip(8 + 4 + 8 + 4);                 // terrain profiles + coefficients
        road.RightTemplateLook = r.U64();
        road.LeftTemplateLook = r.U64();
        r.Skip(8);                             // road material (legacy roads)
        r.Skip(3 * (8 + 2 + 8 + 2));           // railings
        r.Skip(4 + 4);                         // road height offsets
        road.Node0Uid = r.U64();
        road.Node1Uid = r.U64();
        road.Length = r.F32();
        return road;
    }

    private static PrefabItem ReadPrefab(ref Cursor r, ulong uid, uint flags)
    {
        var p = new PrefabItem { Uid = uid, Flags = flags };
        p.Model = r.U64();
        p.Variant = r.U64();
        r.SkipItems(r.Count(), 8);             // additional parts
        int nodeCount = r.Count();
        p.NodeUids = new ulong[nodeCount];
        for (int i = 0; i < nodeCount; i++) p.NodeUids[i] = r.U64();
        r.SkipItems(r.Count(), 8);             // slave items (company, fuel pump, ...)
        p.FerryLinkUid = r.U64();
        p.OriginIndex = r.U16();
        r.SkipItems(nodeCount, 8 + 4);         // terrain profile + coefficient per node
        p.Semaphores = r.U64();
        return p;
    }

    private static void QuadInfo(ref Cursor r)
    {
        r.SkipItems(r.U16(), 0x0A);            // materials
        r.SkipItems(r.U16(), 4);               // colors
        r.Skip(4);                             // size x, y
        r.SkipItems(r.Count(), 4);             // storage
        r.SkipItems(r.Count(), 0x10);          // offsets
        r.SkipItems(r.Count(), 0x10);          // normals
    }

    private static void SkipTrigger(ref Cursor r)
    {
        r.SkipItems(r.Count(), 8);             // tags
        int nodeCount = r.Count();
        r.SkipItems(nodeCount, 8);
        int actionCount = r.Count();
        for (int i = 0; i < actionCount; i++)
        {
            r.Skip(8);                         // action token
            int overrideCount = r.S32();
            if (overrideCount < 0) continue;
            r.SkipItems(overrideCount, 4);
            int paramCount = r.Count();
            for (int j = 0; j < paramCount; j++) r.Skip(checked((int)r.U64()));   // u64-prefixed string
            r.SkipItems(r.Count(), 8);         // target tags
            r.Skip(8);                         // range + type
        }
        if (nodeCount == 1) r.Skip(4);         // radius
    }

    private static void SkipSign(ref Cursor r)
    {
        r.Skip(0x20);                          // model, node uid, look, variant
        r.Skip(r.U8() * 0x18);                 // boards
        int templateLength = checked((int)r.U64());
        if (templateLength == 0) return;
        r.Skip(templateLength);
        int boardOverrides = r.Count();
        for (int i = 0; i < boardOverrides; i++)
        {
            r.Skip(8);                         // area name
            byte f = r.U8();
            if ((f & 1) != 0) r.Skip(2);
            if ((f & 2) != 0) r.Skip(8);
        }
        int signOverrides = r.Count();
        for (int i = 0; i < signOverrides; i++)
        {
            r.Skip(0x0C);
            int attributes = r.Count();
            for (int a = 0; a < attributes; a++)
            {
                int attrType = r.U16();
                r.Skip(4);                     // index
                switch (attrType)
                {
                    case 5: r.Skip(checked((int)r.U64())); break;   // string
                    case 6: r.Skip(8); break;
                    case 1: r.Skip(1); break;
                    default: r.Skip(4); break;
                }
            }
        }
    }

    private static void SkipCurve(ref Cursor r)
    {
        r.Skip(4 * 8 + 4);                     // node uids, length
        int subCurves = BitOperations.PopCount(r.U32());
        for (int i = 0; i < subCurves; i++)
        {
            r.Skip(0x4C);
            r.SkipItems(r.Count(), 4);         // height offsets
            r.Skip(0x14);
        }
    }

    private static void SkipCutscene(ref Cursor r)
    {
        r.SkipItems(r.Count(), 8);             // tags
        r.Skip(8);                             // node uid
        int actions = r.Count();
        for (int i = 0; i < actions; i++)
        {
            r.SkipItems(r.Count(), 4);         // numeric params
            int strings = r.Count();
            for (int s = 0; s < strings; s++) r.Skip(checked((int)r.U64()));
            r.SkipItems(r.Count(), 8);         // target tags
            r.Skip(8);                         // range + flags
        }
    }

    private ref struct Cursor(byte[] data)
    {
        private readonly ReadOnlySpan<byte> _d = data;
        public int Pos = 0;

        public byte U8() => _d[Pos++];
        public ushort U16() { var v = BinaryPrimitives.ReadUInt16LittleEndian(_d[Pos..]); Pos += 2; return v; }
        public uint U32() { var v = BinaryPrimitives.ReadUInt32LittleEndian(_d[Pos..]); Pos += 4; return v; }
        public int S32() { var v = BinaryPrimitives.ReadInt32LittleEndian(_d[Pos..]); Pos += 4; return v; }
        public ulong U64() { var v = BinaryPrimitives.ReadUInt64LittleEndian(_d[Pos..]); Pos += 8; return v; }
        public float F32() { var v = BinaryPrimitives.ReadSingleLittleEndian(_d[Pos..]); Pos += 4; return v; }

        /// <summary>A u32 element count, sanity-checked so a wrong layout fails fast instead of running off.</summary>
        public int Count()
        {
            uint v = U32();
            if (v > (uint)_d.Length) throw new InvalidDataException($"implausible count {v} at 0x{Pos - 4:X}");
            return (int)v;
        }

        public void Skip(int bytes)
        {
            if (bytes < 0 || (long)Pos + bytes > _d.Length) throw new InvalidDataException($"skip of {bytes} bytes at 0x{Pos:X} runs past the end");
            Pos += bytes;
        }

        public void SkipItems(int count, int itemSize)
        {
            long bytes = (long)count * itemSize;
            if (count < 0 || itemSize < 0 || Pos + bytes > _d.Length) throw new InvalidDataException($"skip of {count}x{itemSize} bytes at 0x{Pos:X} runs past the end");
            Pos += (int)bytes;
        }
    }
}
