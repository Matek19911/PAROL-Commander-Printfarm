namespace ParolFarm.Core.Kinematics;

using System.Globalization;
using System.Text;

/// <summary>Dreiecksnetz aus einer STL-Datei (binär oder ASCII). Koordinaten wie in der Datei.</summary>
public sealed class StlMesh
{
    /// <summary>Eckpunkte, je drei aufeinanderfolgende bilden ein Dreieck (x,y,z hintereinander).</summary>
    public float[] Vertices { get; }
    /// <summary>Flächennormale je Dreieck (x,y,z).</summary>
    public float[] Normals { get; }
    public int TriangleCount => Vertices.Length / 9;

    StlMesh(float[] v, float[] n) { Vertices = v; Normals = n; }

    public static StlMesh Read(Stream stream)
    {
        using var ms = new MemoryStream();
        stream.CopyTo(ms);
        var data = ms.ToArray();
        if (data.Length >= 84)
        {
            uint n = BitConverter.ToUInt32(data, 80);
            if (84L + n * 50L == data.Length) return ReadBinary(data, (int)n);
        }
        return ReadAscii(Encoding.ASCII.GetString(data));
    }

    static StlMesh ReadBinary(byte[] d, int n)
    {
        var v = new float[n * 9];
        var nr = new float[n * 3];
        for (int t = 0; t < n; t++)
        {
            int o = 84 + t * 50;
            for (int k = 0; k < 9; k++) v[t * 9 + k] = BitConverter.ToSingle(d, o + 12 + k * 4);
            FaceNormal(v, t, nr);
        }
        return new StlMesh(v, nr);
    }

    static StlMesh ReadAscii(string text)
    {
        var v = new List<float>();
        foreach (var line in text.Split('\n'))
        {
            var p = line.Trim().Split(' ', StringSplitOptions.RemoveEmptyEntries);
            if (p.Length == 4 && p[0] == "vertex")
                for (int k = 1; k < 4; k++) v.Add(float.Parse(p[k], CultureInfo.InvariantCulture));
        }
        if (v.Count == 0 || v.Count % 9 != 0) throw new InvalidDataException("Keine gültige STL-Datei");
        var arr = v.ToArray();
        var nr = new float[arr.Length / 3];
        for (int t = 0; t < arr.Length / 9; t++) FaceNormal(arr, t, nr);
        return new StlMesh(arr, nr);
    }

    // Normale aus den Eckpunkten, da die gespeicherte Normale oft fehlt oder falsch ist.
    static void FaceNormal(float[] v, int t, float[] nr)
    {
        int o = t * 9;
        float ax = v[o + 3] - v[o], ay = v[o + 4] - v[o + 1], az = v[o + 5] - v[o + 2];
        float bx = v[o + 6] - v[o], by = v[o + 7] - v[o + 1], bz = v[o + 8] - v[o + 2];
        float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
        float l = MathF.Sqrt(nx * nx + ny * ny + nz * nz);
        if (l > 0) { nx /= l; ny /= l; nz /= l; }
        nr[t * 3] = nx; nr[t * 3 + 1] = ny; nr[t * 3 + 2] = nz;
    }
}
