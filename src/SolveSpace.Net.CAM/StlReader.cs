using System.Globalization;
using SolveSpace.Geometry;
using SolveSpace.Surfaces;

namespace SolveSpace.CAM;

/// <summary>Reads ASCII and binary STL files into a SolveSpace <see cref="SMesh"/>
/// (SolveSpace.Net only writes STL).</summary>
public static class StlReader
{
    /// <summary>Reads an STL file.</summary>
    public static SMesh ReadMesh(string filename)
    {
        using FileStream fs = File.OpenRead(filename);
        return ReadMesh(fs);
    }

    /// <summary>Reads STL data from a seekable stream.</summary>
    public static SMesh ReadMesh(Stream stream)
    {
        using var ms = new MemoryStream();
        stream.CopyTo(ms);
        byte[] data = ms.ToArray();
        return IsBinary(data) ? ReadBinary(data) : ReadAscii(data);
    }

    /// <summary>opencamlib-compatible reader: fills <paramref name="surf"/> (or a new
    /// surface) from a file.</summary>
    public static STLSurf Read(string filename, STLSurf? surf = null)
    {
        surf ??= new STLSurf();
        surf.AddTriangles(ReadMesh(filename).L);
        return surf;
    }

    private static bool IsBinary(byte[] data)
    {
        if (data.Length < 84) return false;
        uint n = BitConverter.ToUInt32(data, 80);
        if (84L + 50L * n == data.Length) return true;
        // "solid" at the start means ASCII, unless the size matches the binary layout.
        string head = System.Text.Encoding.ASCII.GetString(data, 0, Math.Min(5, data.Length));
        return !head.Equals("solid", StringComparison.OrdinalIgnoreCase);
    }

    private static SMesh ReadBinary(byte[] data)
    {
        var m = new SMesh();
        uint n = BitConverter.ToUInt32(data, 80);
        int off = 84;
        for (uint i = 0; i < n && off + 50 <= data.Length; i++, off += 50)
        {
            Vector V(int o) => new(BitConverter.ToSingle(data, o), BitConverter.ToSingle(data, o + 4),
                                   BitConverter.ToSingle(data, o + 8));
            m.AddTriangle(new STriangle(V(off + 12), V(off + 24), V(off + 36)));
        }
        return m;
    }

    private static SMesh ReadAscii(byte[] data)
    {
        var m = new SMesh();
        using var r = new StreamReader(new MemoryStream(data));
        var verts = new List<Vector>(3);
        string? line;
        while ((line = r.ReadLine()) != null)
        {
            string[] tok = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            if (tok.Length == 4 && tok[0].Equals("vertex", StringComparison.OrdinalIgnoreCase))
            {
                verts.Add(new Vector(Parse(tok[1]), Parse(tok[2]), Parse(tok[3])));
            }
            else if (tok.Length >= 1 && tok[0].Equals("endloop", StringComparison.OrdinalIgnoreCase))
            {
                if (verts.Count == 3) m.AddTriangle(new STriangle(verts[0], verts[1], verts[2]));
                verts.Clear();
            }
        }
        return m;
    }

    private static double Parse(string s) => double.Parse(s, NumberStyles.Float, CultureInfo.InvariantCulture);
}
