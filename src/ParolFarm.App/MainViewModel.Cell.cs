using System.Collections.ObjectModel;
using System.Windows;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using ParolFarm.Core.Math;
using ParolFarm.Core.Teach;

namespace ParolFarm.App;

/// <summary>Reiter "Zelle": Koordinatensysteme für Druckplatten und Kiste (wie Features am UR).</summary>
public sealed partial class MainViewModel
{
    const string BaseFrameLabel = "Basis";

    public ObservableCollection<UserFrame> Frames { get; } = new();
    /// <summary>Alle Koordinatensysteme der Art Druckplatte (für Drucker und aktive Platte).</summary>
    public ObservableCollection<string> PlateFrameNames { get; } = new();
    /// <summary>Auswahl, relativ wozu neue Punkte gespeichert werden.</summary>
    public ObservableCollection<string> TeachFrameChoices { get; } = new();
    public FrameKind[] FrameKinds { get; } = Enum.GetValues<FrameKind>();

    /// <summary>Wird ausgelöst, wenn sich Koordinatensysteme ändern (3D-Ansicht neu aufbauen).</summary>
    public event Action? FramesChanged;
    int _frameVersion;

    [ObservableProperty] string _teachFrame = BaseFrameLabel;
    [ObservableProperty] string? _activePlate;

    [ObservableProperty] UserFrame? _selectedFrame;
    [ObservableProperty] string _frName = "";
    [ObservableProperty] FrameKind _frKind;
    [ObservableProperty] double _frX;
    [ObservableProperty] double _frY;
    [ObservableProperty] double _frZ;
    [ObservableProperty] double _frRx;
    [ObservableProperty] double _frRy;
    [ObservableProperty] double _frRz;
    [ObservableProperty] double _frSizeX = 256;
    [ObservableProperty] double _frSizeY = 256;
    [ObservableProperty] double _frSizeZ;
    [ObservableProperty] string _frP1 = "–";
    [ObservableProperty] string _frP2 = "–";
    [ObservableProperty] string _frP3 = "–";
    Vec3? _p1, _p2, _p3;

    string TeachFrameKey => TeachFrame is null or BaseFrameLabel ? "" : TeachFrame;

    void InitCell()
    {
        RebuildFrames();
        TeachFrame = string.IsNullOrEmpty(Settings.TeachFrame) || !TeachFrameChoices.Contains(Settings.TeachFrame)
            ? BaseFrameLabel : Settings.TeachFrame;
        ActivePlate = Settings.ActivePlateFrame != null && PlateFrameNames.Contains(Settings.ActivePlateFrame)
            ? Settings.ActivePlateFrame : PlateFrameNames.FirstOrDefault();
    }

    void RebuildFrames()
    {
        var sel = SelectedFrame;
        var teach = TeachFrame;
        var plate = ActivePlate;
        var edPlate = EdPlateFrame;
        Frames.Clear();
        foreach (var f in _project.Frames) Frames.Add(f);
        PlateFrameNames.Clear();
        foreach (var f in _project.Frames.Where(f => f.Kind == FrameKind.Druckplatte)) PlateFrameNames.Add(f.Name);
        TeachFrameChoices.Clear();
        TeachFrameChoices.Add(BaseFrameLabel);
        TeachFrameChoices.Add(Waypoint.PlateFrame);
        foreach (var f in _project.Frames) TeachFrameChoices.Add(f.Name);
        SelectedFrame = Frames.Contains(sel!) ? sel : Frames.FirstOrDefault();
        TeachFrame = TeachFrameChoices.Contains(teach) ? teach : BaseFrameLabel;
        ActivePlate = plate != null && PlateFrameNames.Contains(plate) ? plate : PlateFrameNames.FirstOrDefault();
        EdPlateFrame = edPlate != null && PlateFrameNames.Contains(edPlate) ? edPlate : null;
        _frameVersion++;
        FramesChanged?.Invoke();
    }

    partial void OnTeachFrameChanged(string value)
    {
        if (value == null) return; // kurzzeitig beim Neuaufbau der Liste
        Settings.TeachFrame = value == BaseFrameLabel ? "" : value;
        TrySaveSettings();
    }

    partial void OnActivePlateChanged(string? value)
    {
        if (value == null && PlateFrameNames.Count > 0) return; // kurzzeitig beim Neuaufbau der Liste
        Settings.ActivePlateFrame = value;
        TrySaveSettings();
    }

    void TrySaveSettings()
    {
        try { Settings.Save(); } catch { }
    }

    partial void OnSelectedFrameChanged(UserFrame? value)
    {
        if (value == null) return;
        FrName = value.Name; FrKind = value.Kind;
        FrX = value.Pose.X; FrY = value.Pose.Y; FrZ = value.Pose.Z;
        FrRx = value.Pose.Rx; FrRy = value.Pose.Ry; FrRz = value.Pose.Rz;
        FrSizeX = value.SizeX; FrSizeY = value.SizeY; FrSizeZ = value.SizeZ;
        ClearTeachPoints();
    }

    void ClearTeachPoints()
    {
        _p1 = _p2 = _p3 = null;
        FrP1 = FrP2 = FrP3 = "–";
    }

    [RelayCommand]
    void NewFrame()
    {
        int n = _project.Frames.Count + 1;
        string name;
        do name = $"Koordinatensystem {n++}"; while (_project.FindFrame(name) != null);
        // Vorschlag: Platte grob vor dem Roboter
        var f = new UserFrame { Name = name, Kind = FrameKind.Druckplatte, Pose = new PoseMmDeg(150, -128, 0, 0, 0, 0) };
        _project.Frames.Add(f);
        SaveProject();
        RebuildFrames();
        SelectedFrame = f;
        AddLog($"Koordinatensystem '{name}' angelegt – jetzt teachen oder Werte eintragen");
    }

    [RelayCommand]
    void SaveFrame()
    {
        var f = SelectedFrame;
        if (f == null) return;
        var name = FrName.Trim();
        if (name.Length == 0 || name == BaseFrameLabel || name == Waypoint.PlateFrame)
        {
            AddLog($"Ungültiger Name ('{BaseFrameLabel}' und '{Waypoint.PlateFrame}' sind reserviert)");
            return;
        }
        if (name != f.Name && _project.FindFrame(name) != null) { AddLog($"Name '{name}' ist schon vergeben"); return; }

        int moved = _project.Waypoints.Count(w => w.Frame == f.Name
                                                  || w.Frame == Waypoint.PlateFrame && ActivePlate == f.Name);
        var newPose = new PoseMmDeg(FrX, FrY, FrZ, FrRx, FrRy, FrRz);
        if (moved > 0 && newPose != f.Pose && MessageBox.Show(
                $"{moved} Punkt(e) hängen an diesem Koordinatensystem und wandern mit. Übernehmen?",
                "Koordinatensystem speichern", MessageBoxButton.YesNo, MessageBoxImage.Question) != MessageBoxResult.Yes) return;

        if (name != f.Name)
        {
            string old = f.Name;
            foreach (var w in _project.Waypoints.Where(w => w.Frame == old)) w.Frame = name;
            foreach (var p in _farmData.Printers.Where(p => p.PlateFrame == old)) p.PlateFrame = name;
            if (ActivePlate == old) Settings.ActivePlateFrame = name;
            SaveFarm();
            if (EdPlateFrame == old) EdPlateFrame = name;
        }
        f.Name = name; f.Kind = FrKind; f.Pose = newPose;
        f.SizeX = Math.Max(0, FrSizeX); f.SizeY = Math.Max(0, FrSizeY); f.SizeZ = Math.Max(0, FrSizeZ);
        SaveProject();
        var activeName = Settings.ActivePlateFrame;
        RebuildFrames();
        if (activeName != null && PlateFrameNames.Contains(activeName)) ActivePlate = activeName;
        SelectedFrame = f;
        RebuildWaypoints();
        AddLog($"Koordinatensystem '{name}' gespeichert");
    }

    [RelayCommand]
    void DeleteFrame()
    {
        var f = SelectedFrame;
        if (f == null) return;
        int used = _project.Waypoints.Count(w => w.Frame == f.Name);
        var printers = _farmData.Printers.Where(p => p.PlateFrame == f.Name).Select(p => p.Name).ToList();
        if (used > 0)
        {
            MessageBox.Show($"{used} Punkt(e) sind relativ zu '{f.Name}' gespeichert. Erst diese Punkte löschen oder neu teachen.",
                "Koordinatensystem löschen", MessageBoxButton.OK, MessageBoxImage.Warning);
            return;
        }
        var msg = printers.Count > 0
            ? $"'{f.Name}' ist bei {string.Join(", ", printers)} als Druckplatte eingetragen. Trotzdem löschen?"
            : $"Koordinatensystem '{f.Name}' löschen?";
        if (MessageBox.Show(msg, "Koordinatensystem löschen", MessageBoxButton.YesNo, MessageBoxImage.Warning) != MessageBoxResult.Yes) return;
        foreach (var p in _farmData.Printers.Where(p => p.PlateFrame == f.Name)) p.PlateFrame = null;
        if (printers.Count > 0) SaveFarm();
        _project.Frames.Remove(f);
        SaveProject();
        RebuildFrames();
    }

    Vec3? CurrentTcpPosition()
    {
        if (!CanTeach()) return null;
        return _robot.Kinematics.Forward(_robot.CurrentJoints()).P;
    }

    static string Fmt(Vec3 p) => $"X {p.X * 1000:F1}  Y {p.Y * 1000:F1}  Z {p.Z * 1000:F1}";

    [RelayCommand] void TeachP1() { if (CurrentTcpPosition() is Vec3 p) { _p1 = p; FrP1 = Fmt(p); } }
    [RelayCommand] void TeachP2() { if (CurrentTcpPosition() is Vec3 p) { _p2 = p; FrP2 = Fmt(p); } }
    [RelayCommand] void TeachP3() { if (CurrentTcpPosition() is Vec3 p) { _p3 = p; FrP3 = Fmt(p); } }

    [RelayCommand]
    void ComputeFrame()
    {
        if (_p1 is not Vec3 a || _p2 is not Vec3 b || _p3 is not Vec3 c)
        {
            AddLog("Erst alle drei Punkte teachen (Ursprung, X-Richtung, Y-Seite)");
            return;
        }
        try
        {
            var pose = FrameMath.FromThreePoints(a, b, c).ToMmDeg();
            FrX = Math.Round(pose.X, 2); FrY = Math.Round(pose.Y, 2); FrZ = Math.Round(pose.Z, 2);
            FrRx = Math.Round(pose.Rx, 3); FrRy = Math.Round(pose.Ry, 3); FrRz = Math.Round(pose.Rz, 3);
            AddLog("Koordinatensystem berechnet – mit 'Speichern' übernehmen");
        }
        catch (ArgumentException ex)
        {
            AddLog($"Koordinatensystem nicht berechenbar: {ex.Message}");
        }
    }
}
