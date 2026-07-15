using Rhino.Geometry;

namespace Robots;

public class SystemRokae : IndustrialSystem
{
    internal SystemRokae(SystemAttributes attributes, List<MechanicalGroup> mechanicalGroups)
        : base(attributes, mechanicalGroups) { }

    public override Manufacturers Manufacturer => Manufacturers.Rokae;
    protected override IPostProcessor GetDefaultPostprocessor() => new RokaePostProcessor();

    public override double[] PlaneToNumbers(Plane plane)
    {
        var q = plane.ToQuaternion();
        return [plane.OriginX, plane.OriginY, plane.OriginZ, q.A, q.B, q.C, q.D];
    }

    public override Plane NumbersToPlane(double[] numbers)
    {
        var origin = new Point3d(numbers[0], numbers[1], numbers[2]);
        var q = new Quaternion(numbers[3], numbers[4], numbers[5], numbers[6]);
        return q.ToPlane(origin);
    }

    internal override void SaveCode(IProgram program, string folder)
    {
        var programCode = RequireCode(program);
        var programDir = CreateProgramDirectory(folder, program.Name);

        for (int i = 0; i < programCode.Count; i++)
        {
            string programName = $"{program.Name}";

            for (int j = 0; j < programCode[i].Count; j++)
            {
                string name = j switch
                {
                    0 => $"{programName}.pg",
                    _ => $"{programName}_{j - 1:000}.pg",
                };

                string file = Path.Combine(programDir, name);
                WriteCodeFile(file, programCode[i][j], trailingNewline: true);
            }
        }
    }
}
