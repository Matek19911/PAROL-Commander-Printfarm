using ParolFarm.Core.Kinematics;
using ParolFarm.Core.Math;
using ParolFarm.Core.Robot;
using ParolFarm.Core.Teach;
using Xunit;
using static System.Math;

namespace ParolFarm.Core.Tests;

public class FrameTests
{
    [Fact]
    public void ThreePoints_GiveExpectedFrame()
    {
        // Platte 30° um Z gedreht, Ursprung bei (0.25, -0.1, 0.05)
        var truth = new Pose(Rot3.RotZ(PI / 6), new Vec3(0.25, -0.1, 0.05));
        var p1 = truth.Transform(new Vec3(0, 0, 0));
        var p2 = truth.Transform(new Vec3(0.2, 0, 0));
        var p3 = truth.Transform(new Vec3(0.05, 0.15, 0));   // irgendwo in der XY-Ebene, Y positiv
        var f = FrameMath.FromThreePoints(p1, p2, p3);
        var d = f.Inverse() * truth;
        Assert.True(d.P.Length < 1e-9);
        Assert.True(d.R.ToRotationVector().Length < 1e-9);
    }

    [Fact]
    public void ThreePoints_RejectsBadInput()
    {
        var o = new Vec3(0.2, 0, 0);
        Assert.Throws<ArgumentException>(() => FrameMath.FromThreePoints(o, o + new Vec3(0.005, 0, 0), o + new Vec3(0, 0.1, 0)));
        Assert.Throws<ArgumentException>(() => FrameMath.FromThreePoints(o, o + new Vec3(0.1, 0, 0), o + new Vec3(0.2, 0.001, 0)));
    }

    static RobotProject ProjectWithPlate(Pose plate)
    {
        var p = new RobotProject();
        p.Frames.Add(new UserFrame { Name = "Platte X2D", Kind = FrameKind.Druckplatte, Pose = plate.ToMmDeg() });
        return p;
    }

    static double[] WorkPose()
    {
        var q = Parol6Model.StandbyRad;
        q[1] += 0.3; q[2] -= 0.3; q[4] = 0.7;
        return q;
    }

    [Fact]
    public void FramePoint_FollowsMovedFrame()
    {
        var kin = new Parol6Kinematics();
        var plate = new Pose(Rot3.RotZ(0.1), new Vec3(0.2, 0.0, 0.05));
        var project = ProjectWithPlate(plate);
        var q = WorkPose();
        var wp = new Waypoint { Name = "Greifen" };
        Assert.True(WaypointResolver.Teach(project, wp, Waypoint.PlateFrame, q, kin, "Platte X2D", out _));
        project.Waypoints.Add(wp);

        // unverändert: gleiche Gelenkwinkel
        var r0 = WaypointResolver.Resolve(project, wp, kin, "Platte X2D", out var e0);
        Assert.NotNull(r0);
        for (int j = 0; j < 6; j++) Assert.Equal(q[j], r0!.JointsRad[j], 4);

        // Drucker 20 mm nach links und 3° gedreht: der Punkt wandert mit
        var moved = new Pose(Rot3.RotZ(0.1 + 3 * PI / 180), new Vec3(0.2, 0.02, 0.05));
        project.Frames[0].Pose = moved.ToMmDeg();
        var r1 = WaypointResolver.Resolve(project, wp, kin, "Platte X2D", out var e1);
        Assert.NotNull(r1);
        var expected = moved * (plate.Inverse() * kin.Forward(q));
        var diff = expected.Inverse() * kin.Forward(r1!.JointsRad);
        Assert.True(diff.P.Length < 1e-4, $"{diff.P.Length * 1000:F3} mm");
        Assert.True(diff.R.ToRotationVector().Length < 1e-3);
    }

    [Fact]
    public void PlatePlaceholder_NeedsActivePlate()
    {
        var kin = new Parol6Kinematics();
        var project = ProjectWithPlate(new Pose(Rot3.Identity, new Vec3(0.2, 0, 0.05)));
        var wp = new Waypoint { Name = "A" };
        Assert.True(WaypointResolver.Teach(project, wp, Waypoint.PlateFrame, WorkPose(), kin, "Platte X2D", out _));
        Assert.Null(WaypointResolver.Resolve(project, wp, kin, null, out var err));
        Assert.Contains("Druckplatte", err);
        Assert.Null(WaypointResolver.Resolve(project, wp, kin, "gibt es nicht", out err));
        Assert.Contains("existiert nicht", err);
    }

    [Fact]
    public void UnreachablePoint_IsRejected()
    {
        var kin = new Parol6Kinematics();
        var project = ProjectWithPlate(new Pose(Rot3.Identity, new Vec3(0.2, 0, 0.05)));
        var wp = new Waypoint { Name = "A" };
        Assert.True(WaypointResolver.Teach(project, wp, Waypoint.PlateFrame, WorkPose(), kin, "Platte X2D", out _));
        project.Frames[0].Pose = new Pose(Rot3.Identity, new Vec3(2.0, 0, 0.05)).ToMmDeg(); // 2 m entfernt
        Assert.Null(WaypointResolver.Resolve(project, wp, kin, "Platte X2D", out var err));
        Assert.Contains("nicht erreichbar", err);
    }

    [Fact]
    public async Task Runner_UsesActivePlate_AndValidatesBeforeMoving()
    {
        var rc = new RobotController { SpeedOverride = 1.0 };
        using var _rc = rc;
        rc.Connect(new SimulatedRobotLink());
        await Until(() => rc.Status.FeedbackOk);
        rc.Home();
        await Until(() => rc.Status.AllHomed);
        rc.Enable();
        await Task.Delay(100);
        var q = WorkPose();
        Assert.True(await rc.MoveJAsync(q, 1.0));

        var plateA = new Pose(Rot3.Identity, new Vec3(0.2, 0, 0.05));
        var project = ProjectWithPlate(plateA);
        project.Frames.Add(new UserFrame { Name = "Platte B", Pose = new Pose(Rot3.Identity, new Vec3(0.2, 0.03, 0.05)).ToMmDeg() });
        var wp = new Waypoint { Name = "Teil" };
        Assert.True(WaypointResolver.Teach(project, wp, Waypoint.PlateFrame, q, rc.Kinematics, "Platte X2D", out _));
        project.Waypoints.Add(wp);
        var prog = new RobotProgram { Name = "Entnahme", Steps = { new MoveLStep { Waypoint = "Teil", SpeedMmS = 80 } } };
        var runner = new ProgramRunner(rc);

        Assert.False(await runner.RunAsync(prog, project, CancellationToken.None, activePlate: null));
        Assert.True(await runner.RunAsync(prog, project, CancellationToken.None, "Platte B"));
        await Task.Delay(50);
        var tcp = rc.Kinematics.Forward(rc.CurrentJoints());
        var expected = rc.Kinematics.Forward(q).P + new Vec3(0, 0.03, 0);
        Assert.True((tcp.P - expected).Length < 0.0005, $"{(tcp.P - expected).Length * 1000:F2} mm");
    }

    static async Task Until(Func<bool> c)
    {
        var until = DateTime.UtcNow.AddSeconds(5);
        while (!c()) { if (DateTime.UtcNow > until) throw new TimeoutException(); await Task.Delay(10); }
    }

    [Fact]
    public void OldProjectFiles_StillLoad()
    {
        var path = Path.Combine(Path.GetTempPath(), $"parol-{Guid.NewGuid()}.json");
        File.WriteAllText(path, """{"Waypoints":[{"Name":"A","JointsDeg":[0,-90,180,0,30,180]}],"Programs":[]}""");
        var p = RobotProject.Load(path);
        File.Delete(path);
        Assert.False(p.Waypoints[0].InFrame);
        Assert.Empty(p.Frames);
    }
}
