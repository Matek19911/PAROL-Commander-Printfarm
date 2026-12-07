using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using ParolFarm.Core.Kinematics;
using ParolFarm.Core.Math;
using ParolFarm.Core.Teach;

namespace ParolFarm.App.Views;

/// <summary>
/// 3D-Ansicht des PAROL6 auf Basis des offiziellen URDF-Modells von Source Robotics (CC BY 4.0).
/// Linke Maustaste: drehen, rechte Maustaste: verschieben, Mausrad: zoomen, Doppelklick: Ansicht zurücksetzen.
/// </summary>
public sealed class RobotView3D : Border
{
    const string AssetBase = "pack://application:,,,/Assets/parol6/";

    readonly Viewport3D _viewport = new() { ClipToBounds = true, IsHitTestVisible = false };
    readonly PerspectiveCamera _camera = new() { FieldOfView = 40, UpDirection = new Vector3D(0, 0, 1), NearPlaneDistance = 0.01, FarPlaneDistance = 20 };
    readonly TextBlock _error = new() { Foreground = Brushes.DarkRed, Margin = new Thickness(8), TextWrapping = TextWrapping.Wrap };
    readonly CheckBox _ghostBox = new() { Content = "Gewählten Punkt anzeigen", IsChecked = true, Margin = new Thickness(8, 6, 8, 2) };
    readonly ModelVisual3D _ghostRoot = new();
    readonly MatrixTransform3D _tcpTransform = new();

    UrdfModel? _model;
    readonly Dictionary<string, MatrixTransform3D> _linkTransforms = new();
    readonly Dictionary<string, MatrixTransform3D> _ghostTransforms = new();
    double _finger;           // 0 = offen, 1 = zu (geglättet)

    // Kamera in Kugelkoordinaten um einen Zielpunkt
    double _azimuth, _elevation, _distance;
    Point3D _target;
    Point _lastMouse;
    bool _orbiting, _panning;

    public RobotView3D()
    {
        Background = new LinearGradientBrush(Color.FromRgb(0xF7, 0xF9, 0xFC), Color.FromRgb(0xD9, 0xDF, 0xE8), 90);
        BorderBrush = new SolidColorBrush(Color.FromRgb(0xDD, 0xDD, 0xDD));
        BorderThickness = new Thickness(1);
        ClipToBounds = true;

        var grid = new Grid();
        grid.Children.Add(_viewport);
        var top = new StackPanel { VerticalAlignment = VerticalAlignment.Top };
        top.Children.Add(_ghostBox);
        top.Children.Add(_error);
        grid.Children.Add(top);
        grid.Children.Add(new TextBlock
        {
            Text = "Linke Maus: drehen · Rechte Maus: verschieben · Rad: zoomen · Doppelklick: zurücksetzen",
            Foreground = Brushes.Gray, FontSize = 11, Margin = new Thickness(8, 4, 8, 6),
            VerticalAlignment = VerticalAlignment.Bottom, TextWrapping = TextWrapping.Wrap,
        });
        grid.Children.Add(new TextBlock
        {
            Text = "Modell: Source Robotics, CC BY 4.0",
            Foreground = Brushes.Gray, FontSize = 10, Margin = new Thickness(8, 4, 8, 6),
            VerticalAlignment = VerticalAlignment.Top, HorizontalAlignment = HorizontalAlignment.Right,
        });
        Child = grid;

        _viewport.Camera = _camera;
        ResetCamera();
        BuildScene();

        MouseDown += OnMouseDown;
        MouseUp += (_, _) => { _orbiting = _panning = false; ReleaseMouseCapture(); };
        MouseMove += OnMouseMove;
        MouseWheel += (_, e) => { _distance = Math.Clamp(_distance * Math.Pow(0.999, e.Delta), 0.15, 6); UpdateCamera(); };
        _ghostBox.Checked += (_, _) => _ghostRoot.Children.Clear();
        _ghostBox.Unchecked += (_, _) => _ghostRoot.Children.Clear();
    }

    // ------------------------------------------------------------------ Szene

    void BuildScene()
    {
        var lights = new Model3DGroup();
        lights.Children.Add(new AmbientLight(Color.FromRgb(0x60, 0x60, 0x60)));
        lights.Children.Add(new DirectionalLight(Color.FromRgb(0xB0, 0xB0, 0xB0), new Vector3D(-1, -0.6, -1.2)));
        lights.Children.Add(new DirectionalLight(Color.FromRgb(0x50, 0x50, 0x58), new Vector3D(1, 0.8, -0.3)));
        _viewport.Children.Add(new ModelVisual3D { Content = lights });

        _viewport.Children.Add(new ModelVisual3D { Content = BuildFloor() });
        _viewport.Children.Add(new ModelVisual3D { Content = Axes(0.12, 0.003) });

        try
        {
            _model = UrdfModel.Parse(ReadText("parol6_pneumatic.urdf"));
            var cache = new Dictionary<string, MeshGeometry3D>();
            foreach (var link in _model.Links.Values)
            {
                if (link.Visuals.Count == 0) continue;
                var solid = new Model3DGroup();
                var ghost = new Model3DGroup();
                foreach (var v in link.Visuals)
                {
                    if (!cache.TryGetValue(v.MeshFile, out var geo))
                        cache[v.MeshFile] = geo = LoadMesh(v.MeshFile);
                    var color = Color.FromScRgb(1, (float)v.R, (float)v.G, (float)v.B);
                    var t = new MatrixTransform3D(ToMatrix(v.Origin));
                    t.Freeze();
                    solid.Children.Add(Solid(geo, color, t));
                    ghost.Children.Add(Ghost(geo, t));
                }
                var lt = new MatrixTransform3D();
                _linkTransforms[link.Name] = lt;
                _viewport.Children.Add(new ModelVisual3D { Content = solid, Transform = lt });
                var gt = new MatrixTransform3D();
                _ghostTransforms[link.Name] = gt;
                ghost.Transform = gt;
                _ghostModels.Add(ghost);
            }
            var tcp = Axes(0.05, 0.002);
            tcp.Transform = _tcpTransform;
            _viewport.Children.Add(new ModelVisual3D { Content = tcp });
        }
        catch (Exception ex)
        {
            _model = null;
            _error.Text = "Robotermodell konnte nicht geladen werden: " + ex.Message;
        }
        // Transparente Teile zuletzt zeichnen
        _viewport.Children.Add(_framesRoot);
        _viewport.Children.Add(_ghostRoot);
        Update(Parol6Model.StandbyRad, false, null, null);
    }

    readonly ModelVisual3D _framesRoot = new();

    /// <summary>Zeichnet Druckplatten, Kisten und weitere Koordinatensysteme der Zelle.</summary>
    public void SetFrames(IEnumerable<UserFrame> frames)
    {
        var group = new Model3DGroup();
        foreach (var f in frames)
        {
            var g = new Model3DGroup();
            double sx = f.SizeX / 1000, sy = f.SizeY / 1000, sz = f.SizeZ / 1000;
            switch (f.Kind)
            {
                case FrameKind.Druckplatte when sx > 0 && sy > 0:
                {
                    var m = new MeshGeometry3D();
                    AddBox(m, new Point3D(0, 0, -0.004), new Point3D(sx, sy, -0.0003));
                    var mat = new DiffuseMaterial(new SolidColorBrush(Color.FromRgb(0x3A, 0x3A, 0x3E)));
                    g.Children.Add(new GeometryModel3D(m, mat) { BackMaterial = mat });
                    break;
                }
                case FrameKind.Kiste when sx > 0 && sy > 0:
                {
                    double h = sz > 0 ? sz : 0.1, w = 0.003;
                    var m = new MeshGeometry3D();
                    AddBox(m, new Point3D(0, 0, -h), new Point3D(sx, sy, -h + w));        // Boden
                    AddBox(m, new Point3D(0, 0, -h), new Point3D(sx, w, 0));               // vorne
                    AddBox(m, new Point3D(0, sy - w, -h), new Point3D(sx, sy, 0));         // hinten
                    AddBox(m, new Point3D(0, 0, -h), new Point3D(w, sy, 0));               // links
                    AddBox(m, new Point3D(sx - w, 0, -h), new Point3D(sx, sy, 0));         // rechts
                    var mat = new DiffuseMaterial(new SolidColorBrush(Color.FromArgb(0x90, 0xB8, 0x86, 0x4B)));
                    g.Children.Add(new GeometryModel3D(m, mat) { BackMaterial = mat });
                    break;
                }
            }
            g.Children.Add(Axes(0.06, 0.0025));
            g.Transform = new MatrixTransform3D(ToMatrix(Pose.FromMmDeg(f.Pose)));
            group.Children.Add(g);
        }
        group.Freeze();
        _framesRoot.Content = group;
    }

    static void AddBox(MeshGeometry3D m, Point3D a, Point3D b)
    {
        Point3D P(double x, double y, double z) => new(x, y, z);
        AddQuad(m, P(a.X, a.Y, a.Z), P(a.X, b.Y, a.Z), P(b.X, b.Y, a.Z), P(b.X, a.Y, a.Z));
        AddQuad(m, P(a.X, a.Y, b.Z), P(b.X, a.Y, b.Z), P(b.X, b.Y, b.Z), P(a.X, b.Y, b.Z));
        AddQuad(m, P(a.X, a.Y, a.Z), P(b.X, a.Y, a.Z), P(b.X, a.Y, b.Z), P(a.X, a.Y, b.Z));
        AddQuad(m, P(a.X, b.Y, a.Z), P(a.X, b.Y, b.Z), P(b.X, b.Y, b.Z), P(b.X, b.Y, a.Z));
        AddQuad(m, P(a.X, a.Y, a.Z), P(a.X, a.Y, b.Z), P(a.X, b.Y, b.Z), P(a.X, b.Y, a.Z));
        AddQuad(m, P(b.X, a.Y, a.Z), P(b.X, b.Y, a.Z), P(b.X, b.Y, b.Z), P(b.X, a.Y, b.Z));
    }

    readonly List<Model3DGroup> _ghostModels = new();

    static string ReadText(string file)
    {
        using var s = Application.GetResourceStream(new Uri(AssetBase + file)).Stream;
        using var r = new StreamReader(s);
        return r.ReadToEnd();
    }

    static MeshGeometry3D LoadMesh(string file)
    {
        using var s = Application.GetResourceStream(new Uri(AssetBase + file)).Stream;
        var stl = StlMesh.Read(s);
        int n = stl.TriangleCount;
        var pos = new Point3DCollection(n * 3);
        var nor = new Vector3DCollection(n * 3);
        var idx = new Int32Collection(n * 3);
        var v = stl.Vertices;
        for (int t = 0; t < n; t++)
        {
            var nv = new Vector3D(stl.Normals[t * 3], stl.Normals[t * 3 + 1], stl.Normals[t * 3 + 2]);
            for (int k = 0; k < 3; k++)
            {
                int o = t * 9 + k * 3;
                pos.Add(new Point3D(v[o], v[o + 1], v[o + 2]));
                nor.Add(nv);
                idx.Add(t * 3 + k);
            }
        }
        var g = new MeshGeometry3D { Positions = pos, Normals = nor, TriangleIndices = idx };
        g.Freeze();
        return g;
    }

    static GeometryModel3D Solid(MeshGeometry3D geo, Color c, Transform3D t)
    {
        var mat = new MaterialGroup();
        mat.Children.Add(new DiffuseMaterial(new SolidColorBrush(c)));
        mat.Children.Add(new SpecularMaterial(new SolidColorBrush(Color.FromRgb(0x40, 0x40, 0x40)), 30));
        mat.Freeze();
        var m = new GeometryModel3D(geo, mat) { BackMaterial = mat, Transform = t };
        m.Freeze();
        return m;
    }

    static GeometryModel3D Ghost(MeshGeometry3D geo, Transform3D t)
    {
        var mat = new DiffuseMaterial(new SolidColorBrush(Color.FromArgb(0x55, 0x30, 0x90, 0xFF)));
        mat.Freeze();
        var m = new GeometryModel3D(geo, mat) { Transform = t };
        m.Freeze();
        return m;
    }

    static Model3DGroup BuildFloor()
    {
        var g = new Model3DGroup();
        var plate = new MeshGeometry3D();
        const double s = 0.6;
        AddQuad(plate, new Point3D(-s, -s, -0.0005), new Point3D(s, -s, -0.0005), new Point3D(s, s, -0.0005), new Point3D(-s, s, -0.0005));
        g.Children.Add(new GeometryModel3D(plate, new DiffuseMaterial(new SolidColorBrush(Color.FromArgb(0x60, 0xFF, 0xFF, 0xFF)))));
        var lines = new MeshGeometry3D();
        const double w = 0.0008;
        for (double x = -s; x <= s + 1e-9; x += 0.1)
        {
            AddQuad(lines, new Point3D(x - w, -s, 0), new Point3D(x + w, -s, 0), new Point3D(x + w, s, 0), new Point3D(x - w, s, 0));
            AddQuad(lines, new Point3D(-s, x - w, 0), new Point3D(s, x - w, 0), new Point3D(s, x + w, 0), new Point3D(-s, x + w, 0));
        }
        var lm = new DiffuseMaterial(new SolidColorBrush(Color.FromRgb(0xA8, 0xB0, 0xBC)));
        g.Children.Add(new GeometryModel3D(lines, lm) { BackMaterial = lm });
        g.Freeze();
        return g;
    }

    static void AddQuad(MeshGeometry3D m, Point3D a, Point3D b, Point3D c, Point3D d)
    {
        int i = m.Positions.Count;
        m.Positions.Add(a); m.Positions.Add(b); m.Positions.Add(c); m.Positions.Add(d);
        m.TriangleIndices.Add(i); m.TriangleIndices.Add(i + 1); m.TriangleIndices.Add(i + 2);
        m.TriangleIndices.Add(i); m.TriangleIndices.Add(i + 2); m.TriangleIndices.Add(i + 3);
    }

    /// <summary>Koordinatenachsen (X rot, Y grün, Z blau) als dünne Quader.</summary>
    static Model3DGroup Axes(double len, double r)
    {
        var g = new Model3DGroup();
        g.Children.Add(Box(new Point3D(0, -r, -r), new Point3D(len, r, r), Colors.Red));
        g.Children.Add(Box(new Point3D(-r, 0, -r), new Point3D(r, len, r), Colors.LimeGreen));
        g.Children.Add(Box(new Point3D(-r, -r, 0), new Point3D(r, r, len), Colors.RoyalBlue));
        return g;
    }

    static GeometryModel3D Box(Point3D a, Point3D b, Color c)
    {
        var m = new MeshGeometry3D();
        AddBox(m, a, b);
        var mat = new EmissiveMaterial(new SolidColorBrush(c));
        var grp = new MaterialGroup();
        grp.Children.Add(new DiffuseMaterial(Brushes.Black));
        grp.Children.Add(mat);
        return new GeometryModel3D(m, grp) { BackMaterial = grp };
    }

    static Matrix3D ToMatrix(Pose p) => new(
        p.R.M00, p.R.M10, p.R.M20, 0,
        p.R.M01, p.R.M11, p.R.M21, 0,
        p.R.M02, p.R.M12, p.R.M22, 0,
        p.P.X, p.P.Y, p.P.Z, 1);

    // ------------------------------------------------------------------ Aktualisierung

    /// <summary>
    /// Stellt den Roboter dar. <paramref name="tcp"/> ist der eingestellte Werkzeug-TCP (für das Achsenkreuz),
    /// <paramref name="ghostRad"/> optional ein Zielpunkt, der transparent gezeichnet wird.
    /// </summary>
    public void Update(IReadOnlyList<double> jointsRad, bool gripperClosed, Pose? tcp, IReadOnlyList<double>? ghostRad)
    {
        if (_model == null) return;
        _finger += Math.Clamp((gripperClosed ? 1 : 0) - _finger, -0.34, 0.34);
        var poses = _model.LinkPoses(Parol6Model.ToUrdfJointValues(jointsRad, _finger));
        foreach (var (name, t) in _linkTransforms)
            if (poses.TryGetValue(name, out var p)) t.Matrix = ToMatrix(p);

        _tcpTransform.Matrix = ToMatrix(tcp ?? poses.GetValueOrDefault("tcp", Pose.Identity));

        bool showGhost = ghostRad != null && _ghostBox.IsChecked == true;
        if (showGhost)
        {
            var gp = _model.LinkPoses(Parol6Model.ToUrdfJointValues(ghostRad!, _finger));
            foreach (var (name, t) in _ghostTransforms)
                if (gp.TryGetValue(name, out var p)) t.Matrix = ToMatrix(p);
            if (_ghostRoot.Children.Count == 0)
                foreach (var g in _ghostModels) _ghostRoot.Children.Add(new ModelVisual3D { Content = g });
        }
        else if (_ghostRoot.Children.Count > 0) _ghostRoot.Children.Clear();
    }

    // ------------------------------------------------------------------ Kamera

    void ResetCamera()
    {
        _azimuth = 35 * Math.PI / 180;     // von vorne rechts
        _elevation = 25 * Math.PI / 180;
        _distance = 1.25;
        _target = new Point3D(0.15, 0, 0.18);
        UpdateCamera();
    }

    void UpdateCamera()
    {
        var dir = new Vector3D(Math.Cos(_elevation) * Math.Cos(_azimuth), Math.Cos(_elevation) * Math.Sin(_azimuth), Math.Sin(_elevation));
        _camera.Position = _target + dir * _distance;
        _camera.LookDirection = -dir * _distance;
    }

    void OnMouseDown(object sender, MouseButtonEventArgs e)
    {
        if (e.ClickCount == 2 && e.ChangedButton == MouseButton.Left) { ResetCamera(); return; }
        if (_ghostBox.IsMouseOver) return;
        _lastMouse = e.GetPosition(this);
        _orbiting = e.ChangedButton == MouseButton.Left;
        _panning = e.ChangedButton is MouseButton.Right or MouseButton.Middle;
        if (_orbiting || _panning) CaptureMouse();
    }

    void OnMouseMove(object sender, MouseEventArgs e)
    {
        if (!_orbiting && !_panning) return;
        var p = e.GetPosition(this);
        var dx = p.X - _lastMouse.X;
        var dy = p.Y - _lastMouse.Y;
        _lastMouse = p;
        if (_orbiting)
        {
            _azimuth -= dx * 0.008;
            _elevation = Math.Clamp(_elevation + dy * 0.008, -1.45, 1.45);
        }
        else
        {
            var look = _camera.LookDirection; look.Normalize();
            var right = Vector3D.CrossProduct(look, new Vector3D(0, 0, 1)); right.Normalize();
            var up = Vector3D.CrossProduct(right, look);
            double k = _distance * 0.0015;
            _target += -right * dx * k + up * dy * k;
        }
        UpdateCamera();
    }
}
