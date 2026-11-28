using System.Globalization;
using System.Xml.Linq;
using Brutal.Numerics;
using KSA;

/// <summary>
/// Brings a saved vehicle (a Vehicles\...\vehicle.xml, or a save's universe.xml) up to the current
/// part definitions, and can set a save's vehicle to an entry attitude.
///
/// fit: every part stays linked as it is (same parts, same connector indices), and each is re-seated
/// on the connector it hangs from as the editor's stack mating seats it (EditorSnapMath.SeatStack
/// with no user twist): the child's connector takes the parent connector's frame turned half a turn
/// about that connector's own Z (VehicleEditor.ComputeMatedConnectorRotation), and the child part
/// follows its connector. Part poses are in the vehicle's assembly frame, as saved.
///
/// entry: the save's vehicle turned belly first into the air, as AFC's orbital entry flies it:
/// the air arrives from cos(aoa) x + sin(aoa) z in body axes (belly +Z), wings level. Built in the
/// physics frame (KinematicState, Earth-fixed) from VelocityPhys (the velocity through the air) and
/// the local vertical; written to Body2Phys and, through the rotation the saved pair of attitudes
/// already implies between the two frames, to the analytic Body2Cce. Body rates are zeroed.
/// </summary>
internal static class VehicleFit
{
    public static int Fit(string vehicleXml, string assetsXml) => Fit(vehicleXml, [assetsXml]);

    /// <summary>Fit against the parts of several assets files (the ship's and the Starbase's, say).</summary>
    public static int Fit(string vehicleXml, IReadOnlyList<string> assetsXmls)
    {
        var connectors = ConnectorsByPart(assetsXmls);
        XDocument doc = XDocument.Load(vehicleXml, LoadOptions.PreserveWhitespace);
        int moved = 0;
        foreach (XElement root in doc.Descendants("RootPartRef").ToList())   // every vehicle in a save
            Seat(root, connectors, ref moved);
        SaveNoBom(doc, vehicleXml);
        Console.WriteLine($"fit: {Path.GetFileName(Path.GetDirectoryName(vehicleXml))}/{Path.GetFileName(vehicleXml)}: {moved} parts re-seated");
        return 0;
    }

    /// <summary>
    /// craftcheck: reads a vehicle.xml without writing it. It parses with the game's own VehicleSaveData serializer
    /// and reports every element or attribute it would drop; every part is a part of these assets files; every
    /// PartConnectorRef index is a connector of its part, and the two ends of each link name each other; each
    /// part's SubPartRefs are its template's subparts in order; every module save data entry names its module
    /// (InstanceOf); and every part stacked on its parent stands where
    /// fit would seat it (to 1 mm and 1e-9 in the rotation). Returns 0 when all of that holds.
    /// </summary>
    public static int CheckCraft(string vehicleXml, IReadOnlyList<string> assetsXmls)
    {
        int problems = 0;
        void Problem(string text) { problems++; Console.WriteLine("  PROBLEM " + text); }
        try
        {
            var serializer = new System.Xml.Serialization.XmlSerializer(typeof(VehicleSaveData), XmlHelper.AttributeOverrides);
            serializer.UnknownElement += (_, e) => Problem($"the game drops <{e.Element.Name}> at line {e.LineNumber}");
            serializer.UnknownAttribute += (_, e) => Problem($"the game drops {e.Attr.Name}='{e.Attr.Value}' at line {e.LineNumber}");
            using var stream = File.OpenRead(vehicleXml);
            var data = (VehicleSaveData)serializer.Deserialize(stream)!;
            Console.WriteLine($"craftcheck: the game's serializer reads '{data.Id}'");
        }
        catch (Exception ex)
        {
            Problem($"the game's serializer cannot read it: {ex.GetBaseException().Message}");
        }
        var parts = assetsXmls.SelectMany(a => XDocument.Load(a).Root!.Elements("Part"))
            .ToDictionary(p => (string)p.Attribute("Id")!, StringComparer.Ordinal);
        var connectors = ConnectorsByPart(assetsXmls);
        XDocument doc = XDocument.Load(vehicleXml);
        var byId = doc.Descendants().Where(e => e.Name == "RootPartRef" || e.Name == "PartRef")
            .ToDictionary(e => (string)e.Attribute("LocalInstanceId")!, StringComparer.Ordinal);
        foreach (XElement p in byId.Values)
        {
            string id = (string)p.Attribute("InstanceOf")!;
            string me = $"{id} #{p.Attribute("LocalInstanceId")?.Value}";
            if (!parts.TryGetValue(id, out XElement? template))
            {
                Problem($"{me}: no such part in the assets given");
                continue;
            }
            foreach (XElement link in p.Elements("PartConnectorRef"))
            {
                int index = (int)link.Attribute("Index")!;
                string other = (string)link.Attribute("ConnectedLocalInstanceId")!;
                if (index < 0 || index >= connectors[id].Count)
                    Problem($"{me}: connector index {index}, but the part has {connectors[id].Count}");
                if (!byId.TryGetValue(other, out XElement? o))
                    Problem($"{me}: linked to #{other}, which is no part of this craft");
                else if (!o.Elements("PartConnectorRef").Any(c => (string?)c.Attribute("ConnectedLocalInstanceId") == (string?)p.Attribute("LocalInstanceId")))
                    Problem($"{me}: linked to #{other}, which does not link back");
            }
            var want = template.Element("SubParts")?.Elements("SubPart").Select(x => (string)x.Attribute("Ref")!).ToList() ?? [];
            var have = p.Elements("SubPartRef").Select(x => (string)x.Attribute("InstanceOf")!).ToList();
            if (!want.SequenceEqual(have))
                Problem($"{me}: SubPartRefs ({have.Count}) are not the template's subparts in order ({want.Count})");
            // The editor writes every module's save data with InstanceOf = the module's template id (for example
            // Decoupler.GetSaveData). Without it the entry only loads while the part has one module of that type
            // (ModuleList.FindSoleModule), and it is dropped once a second one comes.
            foreach (XElement entry in p.Elements().Where(e => e.Name.LocalName.EndsWith("Data", StringComparison.Ordinal)))
                if (entry.Attribute("InstanceOf") == null)
                    Problem($"{me}: <{entry.Name.LocalName}> has no InstanceOf (the editor always writes it)");
        }
        foreach (XElement root in doc.Descendants("RootPartRef"))
        {
            int moved = 0;
            Seat(new XElement(root), connectors, ref moved);
            if (moved > 0)
                Problem($"{moved} part(s) do not stand where the editor would seat them (run fit)");
        }
        Console.WriteLine(problems == 0
            ? $"craftcheck: {Path.GetFileName(vehicleXml)}: {byId.Count} parts; every part, link, subpart list and pose is as the editor makes them"
            : $"craftcheck: {problems} problem(s)");
        return problems == 0 ? 0 : 1;
    }

    private static void Seat(XElement parent, Dictionary<string, List<(double3 Pos, doubleQuat Rot)>> connectors, ref int moved)
    {
        string parentId = (string)parent.Attribute("LocalInstanceId")!;
        (double3 pPos, doubleQuat pRot) = PoseOf(parent);
        var pConns = connectors[(string)parent.Attribute("InstanceOf")!];
        foreach (XElement child in parent.Elements("PartRef"))
        {
            string childId = (string)child.Attribute("LocalInstanceId")!;
            XElement? link = parent.Elements("PartConnectorRef").FirstOrDefault(c => (string?)c.Attribute("ConnectedLocalInstanceId") == childId);
            XElement? back = child.Elements("PartConnectorRef").FirstOrDefault(c => (string?)c.Attribute("ConnectedLocalInstanceId") == parentId);
            if (link == null || back == null)
            {
                Console.WriteLine($"fit: {child.Attribute("InstanceOf")} #{childId} is not stacked on its parent; left where it is");
                Seat(child, connectors, ref moved);
                continue;
            }
            var cConns = connectors[(string)child.Attribute("InstanceOf")!];
            (double3 aPos, doubleQuat aRot) = pConns[(int)link.Attribute("Index")!];
            (double3 bPos, doubleQuat bRot) = cConns[(int)back.Attribute("Index")!];
            // The parent's connector in the vehicle frame, and the child's mated to it.
            doubleQuat aWorld = doubleQuat.Concatenate(aRot, pRot);
            doubleQuat mated = doubleQuat.Concatenate(aWorld, doubleQuat.CreateFromAxisAngle(double3.UnitZ.Transform(aWorld), Math.PI));
            doubleQuat cRot = doubleQuat.Concatenate(doubleQuat.Inverse(bRot), mated);
            double3 cPos = pPos + aPos.Transform(pRot) - bPos.Transform(cRot);
            (double3 oldPos, doubleQuat oldRot) = PoseOf(child);
            if ((oldPos - cPos).LengthSquared() > 1e-6 || Math.Abs(doubleQuat.Dot(oldRot, cRot)) < 1 - 1e-9)
                moved++;
            SetPose(child, cPos, cRot);
            Seat(child, connectors, ref moved);
        }
    }

    public static int Entry(string universeXml, double aoaDeg)
    {
        XDocument doc = XDocument.Load(universeXml, LoadOptions.PreserveWhitespace);
        XElement vehicle = doc.Descendants("Vehicle").Single();
        XElement analytic = vehicle.Element("AnalyticState")!, kinematic = vehicle.Element("KinematicState")!;
        double3 rCci = Vec(analytic.Element("PositionCci")), vCci = Vec(analytic.Element("VelocityCci"));
        double3 vPhys = Vec(kinematic.Element("VelocityPhys"));
        doubleQuat body2Cce = QuaternionEx.CreateFromXyzRadians(Vec(analytic.Element("Body2Cce")));
        doubleQuat body2Phys = QuaternionEx.CreateFromXyzRadians(Vec(kinematic.Element("Body2Phys")));

        // The Earth-fixed frame turns about Z against the inertial one: the velocity through the air
        // in inertial axes (less the ground's own motion) is VelocityPhys turned about Z. That turn
        // takes the inertial position to the Earth-fixed one, whose direction is the local vertical.
        const double omega = 7.2921159e-5;
        double3 vRelCci = vCci - new double3(-omega * rCci.Y, omega * rCci.X, 0.0);
        double turn = Math.Atan2(vPhys.Y, vPhys.X) - Math.Atan2(vRelCci.Y, vRelCci.X);
        double speedErr = Math.Abs(Math.Sqrt(vRelCci.X * vRelCci.X + vRelCci.Y * vRelCci.Y) - Math.Sqrt(vPhys.X * vPhys.X + vPhys.Y * vPhys.Y));
        Console.WriteLine(FormattableString.Invariant($"entry: Earth-fixed frame turned {turn * 180 / Math.PI:F3} deg from inertial; horizontal air speed agrees to {speedErr:F2} m/s, vertical {vRelCci.Z:F4} vs {vPhys.Z:F4}"));
        double3 up = double3.Normalize(rCci.Transform(doubleQuat.CreateFromAxisAngle(double3.UnitZ, turn)));
        double3 v = double3.Normalize(vPhys);
        double3 lift = double3.Normalize(up - v * double3.Dot(up, v));
        double a = aoaDeg * Math.PI / 180.0;
        double3 x = v * Math.Cos(a) + lift * Math.Sin(a);     // nose
        double3 z = v * Math.Sin(a) - lift * Math.Cos(a);     // belly, into the air and down
        double3 y = double3.Cross(z, x);                      // right wing, level
        doubleQuat newBody2Phys = FromAxes(x, y, z);
        // The same rotation between the two frames the save already has.
        doubleQuat phys2Cce = doubleQuat.Concatenate(doubleQuat.Inverse(body2Phys), body2Cce);
        doubleQuat newBody2Cce = doubleQuat.Concatenate(newBody2Phys, phys2Cce);

        double fpa = Math.Asin(double3.Dot(v, up)) * 180 / Math.PI;
        double3 airFromBody = v.Transform(doubleQuat.Inverse(newBody2Phys));      // where the air comes from (ahead), body axes
        double3 bellyWorld = double3.UnitZ.Transform(newBody2Phys);
        Console.WriteLine(FormattableString.Invariant(
            $"entry: altitude {rCci.Length() / 1000 - 6371:F1} km, air speed {vPhys.Length():F0} m/s, flight path {fpa:F2} deg"));
        Console.WriteLine(FormattableString.Invariant(
            $"entry: air from body ({airFromBody.X:F3}, {airFromBody.Y:F3}, {airFromBody.Z:F3}) = AoA {Math.Atan2(airFromBody.Z, airFromBody.X) * 180 / Math.PI:F1} deg; belly down {-double3.Dot(bellyWorld, up):F3}, wing level {double3.Dot(y, up):F4}"));

        SetVec(kinematic.Element("Body2Phys")!, newBody2Phys.ToXyzRadians());
        SetVec(analytic.Element("Body2Cce")!, newBody2Cce.ToXyzRadians());
        SetVec(kinematic.Element("BodyRates")!, double3.Zero);
        SetVec(analytic.Element("BodyRates")!, double3.Zero);
        SaveNoBom(doc, universeXml);
        Console.WriteLine($"entry: {universeXml} written");
        return 0;
    }

    /// <summary>Checks the mating and Euler conventions against a pose the editor itself saved: the old port aft flap.</summary>
    public static bool SelfCheck()
    {
        // The pre-+Z hard point: X out (+Y), Y towards the old belly (-Z), Z aft (-X).
        doubleQuat hard = FromAxes(double3.UnitY, -double3.UnitZ, -double3.UnitX);
        doubleQuat flap = doubleQuat.Concatenate(hard, doubleQuat.CreateFromAxisAngle(double3.UnitZ.Transform(hard), Math.PI));
        double3 e = flap.ToXyzRadians();
        bool ok = Math.Abs(e.X - 1.5708) < 1e-3 && Math.Abs(e.Y) < 1e-3 && Math.Abs(e.Z + 1.5708) < 1e-3;
        Console.WriteLine(FormattableString.Invariant($"selfcheck: old port aft flap mates to ({e.X:F4}, {e.Y:F4}, {e.Z:F4}), the editor saved (1.5708, 0, -1.5708): {(ok ? "agrees" : "DISAGREES")}"));
        return ok;
    }

    private static Dictionary<string, List<(double3, doubleQuat)>> ConnectorsByPart(IReadOnlyList<string> assetsXmls)
    {
        var map = new Dictionary<string, List<(double3, doubleQuat)>>(StringComparer.Ordinal);
        foreach (string file in assetsXmls)
            foreach (var pair in ConnectorsByPart(XDocument.Load(file).Root!))
                map[pair.Key] = pair.Value;
        return map;
    }

    private static Dictionary<string, List<(double3, doubleQuat)>> ConnectorsByPart(XElement assets)
    {
        var map = new Dictionary<string, List<(double3, doubleQuat)>>(StringComparer.Ordinal);
        foreach (XElement part in assets.Elements("Part"))
            map[(string)part.Attribute("Id")!] = (part.Element("Connectors")?.Elements("Connector") ?? [])
                .Select(c => (Vec(c.Element("Transform")?.Element("Position")),
                              QuaternionEx.CreateFromXyzRadians(Vec(c.Element("Transform")?.Element("Rotation")))))
                .ToList();
        return map;
    }

    private static (double3, doubleQuat) PoseOf(XElement part)
    {
        XElement t = part.Element("Transform")!;
        return (Vec(t.Element("Position")), QuaternionEx.CreateFromXyzRadians(Vec(t.Element("Rotation"))));
    }

    private static void SetPose(XElement part, double3 pos, doubleQuat rot)
    {
        XElement t = part.Element("Transform")!;
        SetVec(t.Element("Position")!, pos);
        SetVec(t.Element("Rotation")!, rot.ToXyzRadians());
    }

    private static doubleQuat FromAxes(double3 x, double3 y, double3 z)
    {
        // Rotation taking body X, Y, Z to x, y, z (columns), as a quaternion (Shepperd's method).
        double m00 = x.X, m10 = x.Y, m20 = x.Z, m01 = y.X, m11 = y.Y, m21 = y.Z, m02 = z.X, m12 = z.Y, m22 = z.Z;
        double tr = m00 + m11 + m22;
        double qw, qx, qy, qz;
        if (tr > 0) { double s = Math.Sqrt(tr + 1) * 2; qw = s / 4; qx = (m21 - m12) / s; qy = (m02 - m20) / s; qz = (m10 - m01) / s; }
        else if (m00 > m11 && m00 > m22) { double s = Math.Sqrt(1 + m00 - m11 - m22) * 2; qw = (m21 - m12) / s; qx = s / 4; qy = (m01 + m10) / s; qz = (m02 + m20) / s; }
        else if (m11 > m22) { double s = Math.Sqrt(1 + m11 - m00 - m22) * 2; qw = (m02 - m20) / s; qx = (m01 + m10) / s; qy = s / 4; qz = (m12 + m21) / s; }
        else { double s = Math.Sqrt(1 + m22 - m00 - m11) * 2; qw = (m10 - m01) / s; qx = (m02 + m20) / s; qy = (m12 + m21) / s; qz = s / 4; }
        doubleQuat q = new(qx, qy, qz, qw);
        // Confirm against KSA's own Transform, whatever its multiplication order.
        if ((double3.UnitX.Transform(q) - x).Length() > 1e-6 || (double3.UnitZ.Transform(q) - z).Length() > 1e-6)
            throw new InvalidOperationException("FromAxes: quaternion does not reproduce the axes under KSA's Transform");
        return q;
    }

    /// <summary>Saves as the game writes its files: UTF-8 with no byte-order mark, formatting as loaded.</summary>
    private static void SaveNoBom(XDocument doc, string path)
    {
        var settings = new System.Xml.XmlWriterSettings { Encoding = new System.Text.UTF8Encoding(false), Indent = false };
        using var writer = System.Xml.XmlWriter.Create(path, settings);
        doc.Save(writer);
    }

    private static double3 Vec(XElement? e) => new(Num(e, "X"), Num(e, "Y"), Num(e, "Z"));

    private static double Num(XElement? e, string name) =>
        e?.Attribute(name) is { } a ? double.Parse(a.Value, CultureInfo.InvariantCulture) : 0.0;

    private static void SetVec(XElement e, double3 v)
    {
        e.SetAttributeValue("X", R(v.X));
        e.SetAttributeValue("Y", R(v.Y));
        e.SetAttributeValue("Z", R(v.Z));
    }

    private static string R(double v)
    {
        double r = Math.Round(v, 4);
        return (r == 0 ? 0.0 : r).ToString("0.####", CultureInfo.InvariantCulture);
    }
}
