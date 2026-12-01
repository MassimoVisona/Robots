using Rhino.Geometry;

namespace Robots;

class RokaePostProcessor : IPostProcessor
{
    public void Save(IProgram program, string folder) => RokaeProgramFile.Save(program, folder);

    public List<List<List<string>>> GetCode(RobotSystem system, Program program)
    {
        if (system is not SystemRokae rokae)
            throw new ArgumentException("The Rokae post processor requires a Rokae robot system.", nameof(system));

        PostInstance instance = new(rokae, program);
        return instance.Code;
    }

    class PostInstance
    {
        readonly SystemRokae _system;
        readonly Program _program;

        public List<List<List<string>>> Code { get; }

        public PostInstance(SystemRokae system, Program program)
        {
            _system = system;
            _program = program;

            // Keep scope explicit until the post supports sync and external-axis formatting.
            PostProcessorUtil.RejectMultiRobot(program, _system, "Rokae");
            PostProcessorUtil.RejectExternalAxes(program, _system, "Rokae");

            List<List<string>> groupCode = [];

            for (int file = 0; file < _program.MultiFileIndices.Count; file++)
            {
                var (start, end) = _program.GetTargetRange(file);
                groupCode.Add(MainModule(start, end));
            }

            Code = [groupCode];
        }

        List<string> MainModule(int start, int end)
        {
            List<string> code = [];

            AddDeclarations(code);
            code.Add("");
            code.Add("GLOBAL PROC main()");

            if (start == 0)
                PostProcessorUtil.AddInitCommands(code, _program, "\t");

            code.AddRange(TargetsCode(start, end));
            code.Add("ENDPROC");

            return code;
        }

        List<string> TargetsCode(int start, int end)
        {
            List<string> code = [];
            var mechGroup = _system.MechanicalGroups[0];

            for (int i = start; i < end; i++)
            {
                var programTarget = _program.Targets[i].ProgramTargets[0];
                var target = programTarget.Target;

                PostProcessorUtil.AddTargetCommands(code, _program, programTarget, true, command => $"\t{command}");

                string zone = target.Zone.Name;
                string speed = target.Speed.Name;
                string tool = target.Tool.Name;
                string wobj = target.Frame.Name;

                if (programTarget.IsJointTarget)
                {
                    var jointTarget = (JointTarget)target;
                    string joints = FormatJointTarget(mechGroup, jointTarget);
                    code.Add($"\tMoveAbsJ({joints}{FormatExternalJoints()},{speed},{zone},{tool},{wobj});");
                }
                else
                {
                    var cartesian = (CartesianTarget)target;
                    string position = FormatCartesianTarget(cartesian);
                    string configuration = FormatConfiguration(programTarget.Kinematics.Configuration);

                    string moveText = cartesian.Motion switch
                    {
                        Motions.Linear => $"\tMoveL({position}{configuration}{FormatExternalJoints()},{speed},{zone},{tool},{wobj});",
                        Motions.Joint => $"\tMoveJ({position}{configuration}{FormatExternalJoints()},{speed},{zone},{tool},{wobj});",
                        Motions.Process => throw PostProcessorUtil.InvalidMotion(cartesian.Motion),
                        _ => throw PostProcessorUtil.InvalidMotion(cartesian.Motion)
                    };

                    code.Add(moveText);
                }

                PostProcessorUtil.AddTargetCommands(code, _program, programTarget, false, command => $"\t{command}");
            }

            return code;
        }

        void AddDeclarations(List<string> code)
        {
            var attributes = _program.Attributes;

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
                var tcp = tool.Tcp;
                var cog = tool.Centroid;
                double mass = tool.Weight;

                string pos = $"{{{tcp.OriginX:0.###},{tcp.OriginY:0.###},{tcp.OriginZ:0.###}}}";
                string orient = FormatQuaternion(tcp);
                string cogStr = $"{{{cog.X:0.###},{cog.Y:0.###},{cog.Z:0.###}}}";

                code.Add($"tool {tool.Name} = {{true,{{{pos},{orient}}},{{{mass:0.###},{cogStr},{{1,0,0,0}},0,0,0}}}};");
            }

            foreach (var frame in attributes.OfType<Frame>().Where(f => !f.UseController))
            {
                var plane = frame.Plane;

                string robhold = "false";
                string ufprog = "true";
                string ufmec = "\"robot\"";
                string pos = $"{{{plane.OriginX:0.###},{plane.OriginY:0.###},{plane.OriginZ:0.###}}}";
                string orient = FormatQuaternion(plane);

                code.Add($"wobj {frame.Name} = {{{robhold},{ufprog},{ufmec},{pos},{orient},0,{{0,{{0,0,0}},{{1,0,0,0}},0,0,0}}}};");
            }

            PostProcessorUtil.AddDeclarations(code, _program);
        }

        static string FormatJointTarget(MechanicalGroup group, JointTarget target)
        {
            var values = new List<string>(7);

            for (int i = 0; i < target.Joints.Length && i < 6; i++)
            {
                double degree = group.RadianToDegree(target.Joints[i], i);
                values.Add($"{degree:0.######}");
            }

            while (values.Count < 7)
                values.Add("0");

            return "J:{" + string.Join(",", values) + "}";
        }

        static string FormatCartesianTarget(CartesianTarget target)
        {
            var plane = target.Plane;
            string x = $"{plane.OriginX:0.###}";
            string y = $"{plane.OriginY:0.###}";
            string z = $"{plane.OriginZ:0.###}";

            return $"p:{{{{{x},{y},{z}}},{FormatQuaternion(plane)},0}}";
        }

        /// <summary>
        /// Rokae pose quaternion is {q1,q2,q3,q4} = {w,x,y,z}, taken from the plane axes.
        /// A plane parallel to the work object is {1,0,0,0}. Any tilt changes these four numbers.
        /// </summary>
        static string FormatQuaternion(Plane plane)
        {
            double m00 = plane.XAxis.X;
            double m01 = plane.YAxis.X;
            double m02 = plane.ZAxis.X;
            double m10 = plane.XAxis.Y;
            double m11 = plane.YAxis.Y;
            double m12 = plane.ZAxis.Y;
            double m20 = plane.XAxis.Z;
            double m21 = plane.YAxis.Z;
            double m22 = plane.ZAxis.Z;

            double trace = m00 + m11 + m22;
            double w, x, y, z;

            if (trace > 0.0)
            {
                double s = Math.Sqrt(trace + 1.0) * 2.0;
                w = 0.25 * s;
                x = (m21 - m12) / s;
                y = (m02 - m20) / s;
                z = (m10 - m01) / s;
            }
            else if (m00 > m11 && m00 > m22)
            {
                double s = Math.Sqrt(1.0 + m00 - m11 - m22) * 2.0;
                w = (m21 - m12) / s;
                x = 0.25 * s;
                y = (m01 + m10) / s;
                z = (m02 + m20) / s;
            }
            else if (m11 > m22)
            {
                double s = Math.Sqrt(1.0 + m11 - m00 - m22) * 2.0;
                w = (m02 - m20) / s;
                x = (m01 + m10) / s;
                y = 0.25 * s;
                z = (m12 + m21) / s;
            }
            else
            {
                double s = Math.Sqrt(1.0 + m22 - m00 - m11) * 2.0;
                w = (m10 - m01) / s;
                x = (m02 + m20) / s;
                y = (m12 + m21) / s;
                z = 0.25 * s;
            }

            double length = Math.Sqrt(w * w + x * x + y * y + z * z);
            if (length > 1e-12)
            {
                w /= length;
                x /= length;
                y /= length;
                z /= length;
            }
            else
            {
                w = 1;
                x = y = z = 0;
            }

            if (w < 0)
            {
                w = -w;
                x = -x;
                y = -y;
                z = -z;
            }

            return $"{{{w:0.#####},{x:0.#####},{y:0.#####},{z:0.#####}}}";
        }

        static string FormatConfiguration(RobotConfigurations configuration)
        {
            int shoulder = configuration.HasFlag(RobotConfigurations.Shoulder) ? 1 : 0;
            int elbow = configuration.HasFlag(RobotConfigurations.Elbow) ? 1 : 0;
            int wrist = configuration.HasFlag(RobotConfigurations.Wrist) ? 1 : 0;
            int undefined = configuration.HasFlag(RobotConfigurations.Undefined) ? 1 : 0;
            return $"{{cfg {shoulder},{elbow},{wrist},{undefined},0,0,0,0}}";
        }

        static string FormatExternalJoints() => "{EJ 0,0,0,0,0,0}";
    }
}

public static class RokaeProgramFile
{
    public static void Save(IProgram program, string folder)
    {
        ProgramFile.ValidateFolder(folder);
        var programCode = ProgramFile.RequireCode(program);
        string programDir = ProgramFile.CreateDirectory(folder, program.Name);

        for (int i = 0; i < programCode.Count; i++)
        {
            for (int j = 0; j < programCode[i].Count; j++)
            {
                string name = j == 0 ? $"{program.Name}.pg" : $"{program.Name}_{j - 1:000}.pg";
                ProgramFile.WriteCode(
                    Path.Combine(programDir, name),
                    programCode[i][j],
                    trailingNewline: true);
            }
        }
    }
}
