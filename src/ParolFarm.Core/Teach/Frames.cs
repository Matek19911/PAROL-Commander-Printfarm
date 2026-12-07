namespace ParolFarm.Core.Teach;

using ParolFarm.Core.Kinematics;
using ParolFarm.Core.Math;

public enum FrameKind { Druckplatte, Kiste, Sonstiges }

/// <summary>
/// Benutzer-Koordinatensystem (wie ein Feature am UR), z. B. eine Druckplatte oder die Ablagekiste.
/// Punkte können relativ dazu gespeichert werden. Wird der Drucker verschoben, muss nur das
/// Koordinatensystem neu geteacht werden.
/// </summary>
public sealed class UserFrame
{
    public string Name { get; set; } = "";
    public FrameKind Kind { get; set; } = FrameKind.Druckplatte;
    /// <summary>Lage im Roboter-Basissystem (mm, Rotationsvektor in Grad).</summary>
    public PoseMmDeg Pose { get; set; }
    /// <summary>Größe für die 3D-Ansicht in mm (Platte: X × Y, Kiste: X × Y × Höhe Z).</summary>
    public double SizeX { get; set; } = 256;
    public double SizeY { get; set; } = 256;
    public double SizeZ { get; set; }
}

public static class FrameMath
{
    /// <summary>Mindestabstand der Teach-Punkte in Metern.</summary>
    public const double MinDistance = 0.02;

    /// <summary>
    /// Koordinatensystem aus drei Punkten wie am UR: Ursprung, ein Punkt auf der positiven X-Achse,
    /// ein Punkt in der XY-Ebene auf der positiven Y-Seite. Z ergibt sich nach der Rechte-Hand-Regel.
    /// </summary>
    public static Pose FromThreePoints(Vec3 origin, Vec3 onX, Vec3 inXyPlane)
    {
        var dx = onX - origin;
        var dy = inXyPlane - origin;
        if (dx.Length < MinDistance) throw new ArgumentException("Punkt X liegt zu nah am Ursprung (mindestens 20 mm Abstand)");
        if (dy.Length < MinDistance) throw new ArgumentException("Punkt Y liegt zu nah am Ursprung (mindestens 20 mm Abstand)");
        var x = dx.Normalized();
        var zRaw = x.Cross(dy);
        if (zRaw.Length < 0.2 * dy.Length) throw new ArgumentException("Die drei Punkte liegen fast auf einer Linie");
        var z = zRaw.Normalized();
        var y = z.Cross(x);
        var r = new Rot3(x.X, y.X, z.X,
                         x.Y, y.Y, z.Y,
                         x.Z, y.Z, z.Z);
        return new Pose(r, origin);
    }
}

/// <summary>Ergebnis der Auflösung eines Punkts in Gelenkwinkel bzw. TCP-Lage im Basissystem.</summary>
public sealed record ResolvedWaypoint(double[] JointsRad, Pose Tcp);

public static class WaypointResolver
{
    /// <summary>Liefert das Koordinatensystem im Basissystem oder null mit Fehlertext.</summary>
    public static Pose? ResolveFrame(RobotProject project, string? frame, string? activePlate, out string? error)
    {
        error = null;
        if (string.IsNullOrEmpty(frame)) return Pose.Identity;
        string name = frame;
        if (frame == Waypoint.PlateFrame)
        {
            if (string.IsNullOrEmpty(activePlate))
            {
                error = "keine Druckplatte gewählt (beim Drucker bzw. im Reiter 'Bewegen & Teachen' einstellen)";
                return null;
            }
            name = activePlate;
        }
        var f = project.FindFrame(name);
        if (f == null) { error = $"Koordinatensystem '{name}' existiert nicht"; return null; }
        return Pose.FromMmDeg(f.Pose);
    }

    /// <summary>
    /// Berechnet Gelenkwinkel und TCP für einen Punkt. Punkte im Basissystem werden exakt über ihre
    /// Gelenkwinkel angefahren, Punkte in einem Koordinatensystem über die inverse Kinematik
    /// (Startwert: die beim Teachen gespeicherten Gelenkwinkel, damit die Konfiguration erhalten bleibt).
    /// </summary>
    public static ResolvedWaypoint? Resolve(RobotProject project, Waypoint wp, Parol6Kinematics kin, string? activePlate, out string? error)
    {
        if (!wp.InFrame)
        {
            error = null;
            return new ResolvedWaypoint(wp.JointsRad, kin.Forward(wp.JointsRad));
        }
        var f = ResolveFrame(project, wp.Frame, activePlate, out error);
        if (f == null) return null;
        var target = f.Value * Pose.FromMmDeg(wp.Local);
        var ik = kin.Inverse(target, wp.JointsRad);
        if (!ik.Success || !Parol6Model.WithinLimits(ik.Q))
        {
            error = $"Punkt '{wp.Name}' ist nicht erreichbar" + (ik.Error != null ? $" ({ik.Error})" : "");
            return null;
        }
        return new ResolvedWaypoint(ik.Q, target);
    }

    /// <summary>Speichert die aktuelle Roboterstellung in den Punkt (im angegebenen Koordinatensystem).</summary>
    public static bool Teach(RobotProject project, Waypoint wp, string? frame, double[] jointsRad, Parol6Kinematics kin,
                             string? activePlate, out string? error)
    {
        var f = ResolveFrame(project, frame, activePlate, out error);
        if (f == null) return false;
        wp.JointsDeg = jointsRad.Select(r => r * 180 / System.Math.PI).ToArray();
        wp.Frame = string.IsNullOrEmpty(frame) ? "" : frame;
        wp.Local = (f.Value.Inverse() * kin.Forward(jointsRad)).ToMmDeg();
        return true;
    }
}
