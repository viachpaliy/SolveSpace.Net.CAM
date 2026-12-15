using System.Collections;
using SolveSpace.Geometry;
using SolveSpace.Shells;
using SolveSpace.Surfaces;

namespace SolveSpace.CAM;

/// <summary>
/// A triangulated model: a collection of <see cref="Triangle"/>s with a bounding box (port
/// of opencamlib <c>STLSurf</c>). Built from a SolveSpace <see cref="SMesh"/>, an exact
/// <see cref="SShell"/> (triangulated), a <see cref="Solid"/> or an STL file.
/// </summary>
public sealed class STLSurf : IReadOnlyList<Triangle>
{
    private readonly List<Triangle> _tris = new();
    private BBox _bb = BBox.Empty;

    /// <summary>The triangles.</summary>
    public IReadOnlyList<Triangle> Tris => _tris;

    /// <summary>The bounding box of all triangles.</summary>
    public BBox Bb => _bb;

    // ---- building --------------------------------------------------------------------

    /// <summary>Adds a triangle; degenerate (zero-area) triangles are skipped.</summary>
    /// <returns><see langword="true"/> if the triangle was added.</returns>
    public bool AddTriangle(Triangle t)
    {
        if (t.IsDegenerate()) return false;
        _tris.Add(t);
        _bb.Include(t.Bb.MinP);
        _bb.Include(t.Bb.MaxP);
        return true;
    }

    /// <summary>Adds a triangle given by its vertices.</summary>
    public bool AddTriangle(Vector a, Vector b, Vector c) => AddTriangle(new Triangle(a, b, c));

    /// <summary>Adds a SolveSpace mesh triangle.</summary>
    public bool AddTriangle(STriangle t) => AddTriangle(new Triangle(t));

    public void AddTriangles(IEnumerable<Triangle> triangles)
    {
        foreach (Triangle t in triangles) AddTriangle(t);
    }

    public void AddTriangles(IEnumerable<STriangle> triangles)
    {
        foreach (STriangle t in triangles) AddTriangle(t);
    }

    public int Size() => _tris.Count;

    public int Count => _tris.Count;

    public Triangle this[int index] => _tris[index];

    public IEnumerator<Triangle> GetEnumerator() => _tris.GetEnumerator();

    IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();

    /// <summary>The bounding box.</summary>
    public BBox GetBounds() => _bb;

    // ---- factories -------------------------------------------------------------------

    /// <summary>From a SolveSpace mesh.</summary>
    public static STLSurf FromMesh(SMesh mesh)
    {
        var s = new STLSurf();
        s.AddTriangles(mesh.L);
        return s;
    }

    /// <summary>
    /// From an exact SolveSpace shell, triangulated with <see cref="SShell.ToMesh"/>. The
    /// accuracy follows <see cref="Tolerances.ChordTolMm"/>, which should be set before the
    /// shell is built (trim curves are made piecewise linear at that time).
    /// </summary>
    public static STLSurf FromShell(SShell shell) => FromMesh(shell.ToMesh());

    /// <summary>From a solid of extrusion or revolution built by <see cref="SolidBuilder"/>.</summary>
    public static STLSurf FromSolid(Solid solid) => FromMesh(solid.Mesh);

    /// <summary>From triangles.</summary>
    public static STLSurf FromTriangles(IEnumerable<Triangle> triangles)
    {
        var s = new STLSurf();
        s.AddTriangles(triangles);
        return s;
    }

    /// <summary>From vertex triples.</summary>
    public static STLSurf FromTriangles(IEnumerable<(Vector A, Vector B, Vector C)> triangles)
    {
        var s = new STLSurf();
        foreach (var (a, b, c) in triangles) s.AddTriangle(a, b, c);
        return s;
    }

    /// <summary>Reads an ASCII or binary STL file.</summary>
    public static STLSurf FromFile(string filename) => FromMesh(StlReader.ReadMesh(filename));

    /// <summary>
    /// Builds a surface from almost anything: an <see cref="STLSurf"/> (returned as is), an
    /// <see cref="SMesh"/>, <see cref="SShell"/>, <see cref="Solid"/>, an STL file name,
    /// triangles, or a sequence of those (merged).
    /// </summary>
    /// <exception cref="ArgumentException">The object cannot be converted.</exception>
    public static STLSurf FromObject(object obj)
    {
        switch (obj)
        {
            case STLSurf s: return s;
            case SMesh m: return FromMesh(m);
            case SShell sh: return FromShell(sh);
            case Solid so: return FromSolid(so);
            case string file: return FromFile(file);
            case Triangle t: return FromTriangles([t]);
            case STriangle st: return FromMesh(new SMesh { L = { st } });
            case IEnumerable<Triangle> ts: return FromTriangles(ts);
            case IEnumerable<STriangle> sts:
                {
                    var s = new STLSurf();
                    s.AddTriangles(sts);
                    return s;
                }
            case IEnumerable items:
                {
                    var s = new STLSurf();
                    foreach (object o in items) s.AddTriangles(FromObject(o)._tris);
                    return s;
                }
            default:
                throw new ArgumentException($"cannot build a surface from {obj}", nameof(obj));
        }
    }

    // ---- output ----------------------------------------------------------------------

    /// <summary>As a SolveSpace mesh (e.g. to write STL or display it).</summary>
    public SMesh ToMesh()
    {
        var m = new SMesh();
        foreach (Triangle t in _tris) m.AddTriangle(t.ToSTriangle());
        return m;
    }

    /// <summary>Writes an ASCII STL file.</summary>
    public void WriteStl(string filename, string name = "solvespace_cam")
    {
        using var w = File.CreateText(filename);
        ToMesh().WriteStl(w, name);
    }

    public override string ToString() => $"STLSurf(N={_tris.Count}, bb={_bb})";
}
