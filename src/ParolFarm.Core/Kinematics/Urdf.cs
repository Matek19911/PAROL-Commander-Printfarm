namespace ParolFarm.Core.Kinematics;

using System.Globalization;
using System.Xml.Linq;
using ParolFarm.Core.Math;

/// <summary>Sichtbares Mesh eines Glieds.</summary>
public sealed record UrdfVisual(string MeshFile, Pose Origin, double R, double G, double B, double A);

public sealed record UrdfLink(string Name, IReadOnlyList<UrdfVisual> Visuals);

public sealed record UrdfJoint(string Name, string Type, string Parent, string Child, Pose Origin, Vec3 Axis,
                               string? MimicJoint, double MimicMultiplier, double MimicOffset);

/// <summary>Minimaler URDF-Leser (nur was für die Darstellung gebraucht wird).</summary>
public sealed class UrdfModel
{
    public IReadOnlyDictionary<string, UrdfLink> Links { get; }
    public IReadOnlyList<UrdfJoint> Joints { get; }
    public string RootLink { get; }

    UrdfModel(Dictionary<string, UrdfLink> links, List<UrdfJoint> joints)
    {
        Links = links;
        Joints = joints;
        var children = joints.Select(j => j.Child).ToHashSet();
        RootLink = links.Keys.First(l => !children.Contains(l));
    }

    static double[] Nums(string? s, int n)
    {
        var r = new double[n];
        if (string.IsNullOrWhiteSpace(s)) return r;
        var parts = s.Split(' ', StringSplitOptions.RemoveEmptyEntries);
        for (int i = 0; i < n && i < parts.Length; i++) r[i] = double.Parse(parts[i], CultureInfo.InvariantCulture);
        return r;
    }

    static Pose ParseOrigin(XElement? o)
    {
        if (o == null) return Pose.Identity;
        var xyz = Nums(o.Attribute("xyz")?.Value, 3);
        var rpy = Nums(o.Attribute("rpy")?.Value, 3);
        return new Pose(Rot3.FromRpy(rpy[0], rpy[1], rpy[2]), new Vec3(xyz[0], xyz[1], xyz[2]));
    }

    public static UrdfModel Parse(string xml)
    {
        var doc = XDocument.Parse(xml);
        var robot = doc.Root!;
        // Materialien, die global definiert sind
        var materials = robot.Elements("material")
            .Where(m => m.Element("color") != null)
            .ToDictionary(m => m.Attribute("name")!.Value, m => Nums(m.Element("color")!.Attribute("rgba")?.Value, 4));

        var links = new Dictionary<string, UrdfLink>();
        foreach (var l in robot.Elements("link"))
        {
            var visuals = new List<UrdfVisual>();
            foreach (var v in l.Elements("visual"))
            {
                var mesh = v.Element("geometry")?.Element("mesh")?.Attribute("filename")?.Value;
                if (mesh == null) continue;
                var mat = v.Element("material");
                double[] rgba = { 0.8, 0.8, 0.85, 1 };
                if (mat?.Element("color") is XElement c) rgba = Nums(c.Attribute("rgba")?.Value, 4);
                else if (mat?.Attribute("name")?.Value is string mn && materials.TryGetValue(mn, out var mc)) rgba = mc;
                visuals.Add(new UrdfVisual(mesh, ParseOrigin(v.Element("origin")), rgba[0], rgba[1], rgba[2], rgba[3]));
            }
            links[l.Attribute("name")!.Value] = new UrdfLink(l.Attribute("name")!.Value, visuals);
        }

        var joints = new List<UrdfJoint>();
        foreach (var j in robot.Elements("joint"))
        {
            var axis = j.Element("axis") is XElement a ? Nums(a.Attribute("xyz")?.Value, 3) : new double[] { 1, 0, 0 };
            var mimic = j.Element("mimic");
            joints.Add(new UrdfJoint(
                j.Attribute("name")!.Value,
                j.Attribute("type")!.Value,
                j.Element("parent")!.Attribute("link")!.Value,
                j.Element("child")!.Attribute("link")!.Value,
                ParseOrigin(j.Element("origin")),
                new Vec3(axis[0], axis[1], axis[2]),
                mimic?.Attribute("joint")?.Value,
                mimic?.Attribute("multiplier") is XAttribute mm ? double.Parse(mm.Value, CultureInfo.InvariantCulture) : 1,
                mimic?.Attribute("offset") is XAttribute mo ? double.Parse(mo.Value, CultureInfo.InvariantCulture) : 0));
        }
        return new UrdfModel(links, joints);
    }

    /// <summary>Berechnet die Lage aller Glieder im Basissystem.</summary>
    public Dictionary<string, Pose> LinkPoses(IReadOnlyDictionary<string, double> jointValues)
    {
        var poses = new Dictionary<string, Pose> { [RootLink] = Pose.Identity };
        var byParent = Joints.ToLookup(j => j.Parent);
        var stack = new Stack<string>();
        stack.Push(RootLink);
        while (stack.Count > 0)
        {
            var parent = stack.Pop();
            foreach (var j in byParent[parent])
            {
                double v = 0;
                if (j.MimicJoint != null)
                    v = (jointValues.TryGetValue(j.MimicJoint, out var mv) ? mv : 0) * j.MimicMultiplier + j.MimicOffset;
                else jointValues.TryGetValue(j.Name, out v);
                Pose motion = j.Type switch
                {
                    "revolute" or "continuous" => new Pose(Rot3.FromRotationVector(j.Axis.Normalized() * v), Vec3.Zero),
                    "prismatic" => new Pose(Rot3.Identity, j.Axis.Normalized() * v),
                    _ => Pose.Identity,
                };
                poses[j.Child] = poses[parent] * j.Origin * motion;
                stack.Push(j.Child);
            }
        }
        return poses;
    }
}
