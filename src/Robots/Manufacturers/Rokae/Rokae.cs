using Rhino.Geometry;
using static Robots.Util;

namespace Robots;

sealed class RokaeDefinition : ManufacturerDefinition
{
    public static RokaeDefinition Instance { get; } = new();
    public override Manufacturers Id => Manufacturers.Rokae;

    public override RobotArm CreateRobot(string model, double payload, MechanismBase mechanismBase, Joint[] joints) =>
        new RobotRokae(model, payload, mechanismBase, joints);

    public override RobotSystem CreateSystem(SystemAttributes attributes, List<MechanicalGroup> mechanicalGroups) =>
        new SystemRokae(attributes, mechanicalGroups);
}

public class RobotRokae : RobotArm
{
    internal RobotRokae(string model, double payload, MechanismBase mechanismBase, Joint[] joints)
        : base(model, Manufacturers.Rokae, payload, mechanismBase, joints) { }

    // Numerical solver is more tolerant to non-standard wrist geometry.
    private protected override MechanismKinematics CreateSolver() => new NumericalKinematics(this);

    public override double DegreeToRadian(double degree, int i)
    {
        double radian = degree.ToRadians();

        if (i == 1)
        {
            radian -= HalfPI;
            radian = -radian;
        }
        else if (i == 2)
        {
            radian += HalfPI;
        }

        return radian;
    }

    public override double RadianToDegree(double radian, int i)
    {
        if (i == 1)
        {
            radian = -radian;
            radian += HalfPI;
        }
        else if (i == 2)
        {
            radian -= HalfPI;
        }

        return radian.ToDegrees();
    }

    protected override double[] DefaultAlpha => [HalfPI, 0, HalfPI, -HalfPI, HalfPI, 0];
    protected override double[] DefaultTheta => [0, HalfPI, HalfPI, 0, 0, 0];
    protected override int[] DefaultSign => [1, -1, 1, 1, 1, 1];
}

public class SystemRokae : IndustrialSystem
{
    internal SystemRokae(SystemAttributes attributes, List<MechanicalGroup> mechanicalGroups)
        : base(attributes, mechanicalGroups) { }

    public override Manufacturers Manufacturer => Manufacturers.Rokae;
    protected override IPostProcessor GetDefaultPostprocessor() => new RokaePostProcessor();

    public override double[] PlaneToNumbers(Plane plane) => GeometryUtil.PlaneToQuaternion(plane);
    public override Plane NumbersToPlane(double[] numbers) => GeometryUtil.QuaternionToPlane(numbers);
}
