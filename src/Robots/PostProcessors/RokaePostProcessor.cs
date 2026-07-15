using Rhino.Geometry;
using static System.Math;
using static Robots.Util;

namespace Robots;

class RokaePostProcessor : IPostProcessor
{
    public List<List<List<string>>> GetCode(RobotSystem system, Program program)
    {
        var allGroups = new List<List<List<string>>>();

        if (system is not IndustrialSystem industrialSystem)
            return allGroups;

        for (int group = 0; group < industrialSystem.MechanicalGroups.Count; group++)
        {
            var groupCode = new List<List<string>>();
            var indices = program.MultiFileIndices;
            bool isMulti = indices.Count > 1;

            if (!isMulti)
            {
                var lines = new List<string>();
                AddDeclarations(lines, program);
                lines.Add("");
                lines.Add("GLOBAL PROC main()");
                ProcessTargets(system, program, group, 0, program.Targets.Count, lines);
                lines.Add("ENDPROC");
                groupCode.Add(lines);
            }
            else
            {
                for (int i = 0; i < indices.Count; i++)
                {
                    int start = indices[i];
                    int end = (i == indices.Count - 1) ? program.Targets.Count : indices[i + 1];
                    var lines = new List<string>();
                    AddDeclarations(lines, program);
                    lines.Add("");
                    lines.Add("GLOBAL PROC main()");
                    ProcessTargets(system, program, group, start, end, lines);
                    lines.Add("ENDPROC");
                    groupCode.Add(lines);
                }
            }

            allGroups.Add(groupCode);
        }

        return allGroups;
    }

    void AddDeclarations(List<string> code, Program program)
    {
        var attributes = program.Attributes;

        foreach (var speed in attributes.OfType<Speed>())
        {
            double jointSpeedPercent = 100;
            double tcpLinear = speed.TranslationSpeed;
            double tcpRotation = speed.RotationSpeed.ToDegrees();
            double extRotation = speed.RotationExternal.ToDegrees();
            double extLinear = speed.TranslationExternal;

            code.Add($"speed {speed.Name} = v:{{{jointSpeedPercent:0.##},{tcpLinear:0.###},{tcpRotation:0.###},{extRotation:0.###},{extLinear:0.###}}};");
        }

        foreach (var zone in attributes.OfType<Zone>())
        {
            double distance = zone.Distance;
            double percent = zone.Distance > 0 ? 100 : 0;
            code.Add($"zone {zone.Name} = s:{{{distance:0.###},{percent:0.##}}};");
        }

        foreach (var tool in attributes.OfType<Tool>().Where(t => !t.UseController))
        {
            Plane tcp = tool.Tcp;
            Quaternion q = PlaneToQuaternion(tcp);
            Point3d cog = tool.Centroid;
            double mass = tool.Weight;

            string pos = $"{{{tcp.OriginX:0.###},{tcp.OriginY:0.###},{tcp.OriginZ:0.###}}}";
            string orient = $"{{{q.A:0.#####},{q.B:0.#####},{q.C:0.#####},{q.D:0.#####}}}";
            string cogStr = $"{{{cog.X:0.###},{cog.Y:0.###},{cog.Z:0.###}}}";

            code.Add($"tool {tool.Name} = {{true,{{{pos},{orient}}},{{{mass:0.###},{cogStr},{{1,0,0,0}},0,0,0}}}};");
        }

        foreach (var frame in attributes.OfType<Frame>().Where(f => !f.UseController))
        {
            Plane plane = frame.Plane;
            Quaternion q = PlaneToQuaternion(plane);

            string robhold = "false";
            string ufprog = "true";
            string ufmec = "\"robot\"";
            string pos = $"{{{plane.OriginX:0.###},{plane.OriginY:0.###},{plane.OriginZ:0.###}}}";
            string orient = $"{{{q.A:0.#####},{q.B:0.#####},{q.C:0.#####},{q.D:0.#####}}}";

            code.Add($"wobj {frame.Name} = {{{robhold},{ufprog},{ufmec},{pos},{orient},0,{{0,{{0,0,0}},{{1,0,0,0}},0,0,0}}}};");
        }

        foreach (var command in attributes.OfType<Command>())
        {
            string declaration = command.Declaration(program);
            if (!string.IsNullOrWhiteSpace(declaration))
                code.Add(declaration);
        }
    }

    void ProcessTargets(RobotSystem system, Program program, int group, int start, int end, List<string> code)
    {
        if (system is not IndustrialSystem industrialSystem)
            return;

        var mechGroup = industrialSystem.MechanicalGroups[group];

        for (int j = start; j < end; j++)
        {
            var programTarget = program.Targets[j].ProgramTargets[group];
            var target = programTarget.Target;

            string speed = target.Speed.Name;
            string zone = target.Zone.Name;
            string tool = target.Tool.Name;
            string wobj = target.Frame.Name;

            if (target is JointTarget jointTarget)
            {
                double[] joints = jointTarget.Joints;
                var jointStrings = new List<string>();

                for (int i = 0; i < joints.Length && i < 6; i++)
                {
                    double degree = mechGroup.RadianToDegree(joints[i], i);
                    jointStrings.Add($"{degree:0.######}");
                }

                while (jointStrings.Count < 7)
                    jointStrings.Add("0");

                string jointStr = "J:{" + string.Join(", ", jointStrings) + "}";
                string ej = FormatExternalJoints();
                string moveCommand = $"\tMoveAbsJ({jointStr}{ej},{speed},{zone},{tool},{wobj});";
                code.Add(moveCommand);
            }
            else if (target is CartesianTarget cartesian)
            {
                var plane = cartesian.Plane;
                string cfg = "{cfg 0,0,0,0,0,0,0,0}";
                string ej = FormatExternalJoints();

                if (cartesian.Motion == Motions.Linear || cartesian.Motion == Motions.Joint)
                {
                    Quaternion quaternion = PlaneToQuaternion(plane);
                    string x = $"{plane.OriginX:0.###}";
                    string y = $"{plane.OriginY:0.###}";
                    string z = $"{plane.OriginZ:0.###}";
                    string qx = $"{quaternion.A:0.#####}";
                    string qy = $"{quaternion.B:0.#####}";
                    string qz = $"{quaternion.C:0.#####}";
                    string qw = $"{quaternion.D:0.#####}";
                    string pos = "p:{{" + x + "," + y + "," + z + "},{" + qx + "," + qy + "," + qz + "," + qw + "},0}";

                    string commandType = cartesian.Motion == Motions.Linear ? "MoveL" : "MoveJ";
                    string moveCommand = $"\t{commandType}({pos}{cfg}{ej},{speed},{zone},{tool},{wobj});";
                    code.Add(moveCommand);
                }
            }
        }
    }

    static string FormatExternalJoints() => "{EJ 0,0,0,0,0,0}";

    static Transform PlaneToTransform(Plane plane)
    {
        Transform t = default;
        var vx = plane.XAxis;
        var vy = plane.YAxis;
        var vz = plane.ZAxis;
        t.M00 = vx.X;
        t.M01 = vy.X;
        t.M02 = vz.X;
        t.M03 = plane.OriginX;
        t.M10 = vx.Y;
        t.M11 = vy.Y;
        t.M12 = vz.Y;
        t.M13 = plane.OriginY;
        t.M20 = vx.Z;
        t.M21 = vy.Z;
        t.M22 = vz.Z;
        t.M23 = plane.OriginZ;
        t.M33 = 1;
        return t;
    }

    static Quaternion PlaneToQuaternion(Plane plane)
    {
        var matrix = PlaneToTransform(plane);
        double trace = matrix.M00 + matrix.M11 + matrix.M22;
        Quaternion q = default;

        if (trace > 0.0)
        {
            double s = Sqrt(trace + 1.0);
            q.A = s * 0.5;
            s = 0.5 / s;
            q.B = (matrix.M21 - matrix.M12) * s;
            q.C = (matrix.M02 - matrix.M20) * s;
            q.D = (matrix.M10 - matrix.M01) * s;
        }
        else
        {
            if (matrix.M00 >= matrix.M11 && matrix.M00 >= matrix.M22)
            {
                double s = Sqrt(1.0 + matrix.M00 - matrix.M11 - matrix.M22);
                double invS = 0.5 / s;
                q.B = 0.5 * s;
                q.C = (matrix.M10 + matrix.M01) * invS;
                q.D = (matrix.M20 + matrix.M02) * invS;
                q.A = (matrix.M21 - matrix.M12) * invS;
            }
            else if (matrix.M11 > matrix.M22)
            {
                double s = Sqrt(1.0 + matrix.M11 - matrix.M00 - matrix.M22);
                double invS = 0.5 / s;
                q.B = (matrix.M01 + matrix.M10) * invS;
                q.C = 0.5 * s;
                q.D = (matrix.M12 + matrix.M21) * invS;
                q.A = (matrix.M02 - matrix.M20) * invS;
            }
            else
            {
                double s = Sqrt(1.0 + matrix.M22 - matrix.M00 - matrix.M11);
                double invS = 0.5 / s;
                q.B = (matrix.M02 + matrix.M20) * invS;
                q.C = (matrix.M12 + matrix.M21) * invS;
                q.D = 0.5 * s;
                q.A = (matrix.M10 - matrix.M01) * invS;
            }
        }

        return q;
    }
}
