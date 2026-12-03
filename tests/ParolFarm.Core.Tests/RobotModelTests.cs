using ParolFarm.Core.Kinematics;
using Xunit;

namespace ParolFarm.Core.Tests;

public class RobotModelTests
{
    static string AssetDir => Path.GetFullPath(Path.Combine(AppContext.BaseDirectory,
        "../../../../../src/ParolFarm.App/Assets/parol6"));

    static UrdfModel LoadUrdf() => UrdfModel.Parse(File.ReadAllText(Path.Combine(AssetDir, "parol6_pneumatic.urdf")));

    [Fact]
    public void UrdfTcp_MatchesDhEndFrame()
    {
        var m = LoadUrdf();
        var rnd = new Random(11);
        for (int i = 0; i < 50; i++)
        {
            var q = Enumerable.Range(0, 6)
                .Select(j => Parol6Model.MinRad(j) + rnd.NextDouble() * (Parol6Model.MaxRad(j) - Parol6Model.MinRad(j))).ToArray();
            var tcp = m.LinkPoses(Parol6Model.ToUrdfJointValues(q, 0))["tcp"];
            var rel = tcp.Inverse() * Parol6Kinematics.ForwardFlange(q);
            Assert.True(rel.P.Length < 0.001, $"Abstand {rel.P.Length * 1000:F2} mm");
            Assert.True(rel.R.ToRotationVector().Length < 0.01, "Orientierung weicht ab");
        }
    }

    [Fact]
    public void Urdf_AllVisualMeshesExist_AndLoad()
    {
        var m = LoadUrdf();
        var files = m.Links.Values.SelectMany(l => l.Visuals).Select(v => v.MeshFile).Distinct().ToList();
        Assert.True(files.Count >= 10);
        foreach (var f in files)
        {
            using var s = File.OpenRead(Path.Combine(AssetDir, f));
            var mesh = StlMesh.Read(s);
            Assert.True(mesh.TriangleCount > 10, f);
            Assert.All(mesh.Vertices, v => Assert.True(MathF.Abs(v) < 1f)); // Meter
        }
    }

    [Fact]
    public void Gripper_FingersCloseTowardsEachOther()
    {
        var m = LoadUrdf();
        var q = Parol6Model.StandbyRad;
        StlMesh Mesh(string f) { using var st = File.OpenRead(Path.Combine(AssetDir, f)); return StlMesh.Read(st); }
        var left = Mesh("meshes/pneumatic/left_finger_link.STL");
        var right = Mesh("meshes/pneumatic/right_finger_link.STL");
        // Innenkanten der Finger im Greifer-Koordinatensystem (y-Richtung)
        double Gap(double c)
        {
            var p = m.LinkPoses(Parol6Model.ToUrdfJointValues(q, c));
            var g = p["pneumatic_gripper_link"].Inverse();
            double MinY(StlMesh mesh, string link) => Enumerable.Range(0, mesh.Vertices.Length / 3)
                .Min(i => (g * p[link]).Transform(new Math.Vec3(mesh.Vertices[i * 3], mesh.Vertices[i * 3 + 1], mesh.Vertices[i * 3 + 2])).Y);
            double MaxY(StlMesh mesh, string link) => Enumerable.Range(0, mesh.Vertices.Length / 3)
                .Max(i => (g * p[link]).Transform(new Math.Vec3(mesh.Vertices[i * 3], mesh.Vertices[i * 3 + 1], mesh.Vertices[i * 3 + 2])).Y);
            return MinY(left, "left_finger_link") - MaxY(right, "right_finger_link");
        }
        Assert.True(Gap(0) > 0.006);                       // offen: ca. 7 mm
        Assert.InRange(Gap(1), 0, 0.001);                  // zu: Finger berühren sich fast
    }

    [Fact]
    public void Stl_AsciiFormat()
    {
        var txt = "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid t\n";
        var mesh = StlMesh.Read(new MemoryStream(System.Text.Encoding.ASCII.GetBytes(txt)));
        Assert.Equal(1, mesh.TriangleCount);
        Assert.Equal(1f, mesh.Normals[2], 5);
    }
}
