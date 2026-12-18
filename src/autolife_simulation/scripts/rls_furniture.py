"""Physics proxies for the Blender RLS furniture. Dimensions in local metres."""
from math import atan2, degrees
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade


# Stable USD name, Blender assembly, contact profile, estimated kg (None for fixed).
FURNITURE = [
    *((f"ArchChair{i:02}", f"Arch{i}", "arch", 5.0) for i in range(1, 4)),
    *((f"ShellChair{i:02}", f"Shell{i}", "shell", 6.5 if i == 5 else 4.6)
      for i in range(1, 6)),
    ("DeskChair", "Ivory chair • 04", "arch", 5.0),
    ("OfficeChair01", "Occasional chair • 1", "arch", 5.0),
    ("OfficeChair02", "Occasional chair • 2", "arch", 5.0),
    ("HighChair", "High", "sled", 5.2),
    ("SledChair", "Sled • north", "sled", 5.2),
    ("SideChair", "Spare side chair", "side", 4.3),
    ("SwivelChair01", "Mesh1", "swivel", 13.0),
    ("SwivelChair02", "Mesh2", "swivel", 13.0),
    ("Stool", "Stool", "stool", 2.5),
    ("CoffeeTable", "Coffee table | scan centre", "coffee", None),
    ("SideTable", "Bent side table", "bent", 4.4),
    ("FoldingTable", "Folding frame", "folding", 8.0),
]

# The controls and tilt linkage immediately beneath the seat rotate with it.
BASE_PARTS = {
    "Lift sleeve", "Gas piston", "Dust seal", "Star • collar", "Die-cast spoke",
    "Caster socket", "Kingpin", "Nylon fork", "Dual caster", "Wheel cover", "Wheel hub",
}


def contact_material(asset, rolling):
    material = UsdShade.Material.Define(asset, "/Model/Contact")
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr(.085 if rolling else .37)
    physics.CreateDynamicFrictionAttr(.065 if rolling else .28)
    physics.CreateRestitutionAttr(0)
    # Blender bundles OpenUSD without Isaac's PhysxSchema Python bindings.
    # Author the schema by name for Isaac to consume.
    prim = material.GetPrim()
    prim.AddAppliedSchema("PhysxMaterialAPI")
    prim.CreateAttribute("physxMaterial:frictionCombineMode", Sdf.ValueTypeNames.Token,
                         custom=False).Set("min")
    return material


class Body:
    """Compound contact shapes with open space between the legs."""

    def __init__(self, asset, name, mass, surface):
        self.asset = asset
        self.path = "/Model/" + name
        self.surface = surface
        prim = UsdGeom.Xform.Define(asset, self.path).GetPrim()
        if mass is None:
            # Static colliders support objects but never respond to a grab.
            return
        UsdPhysics.RigidBodyAPI.Apply(prim).CreateRigidBodyEnabledAttr(True)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(mass)
        prim.AddAppliedSchema("PhysxRigidBodyAPI")
        for attr, value in [("linearDamping", .36), ("angularDamping", .65)]:
            prim.CreateAttribute("physxRigidBody:" + attr, Sdf.ValueTypeNames.Float,
                                 custom=False).Set(value)

    def solid(self, shape, center):
        shape.AddTranslateOp().Set(Gf.Vec3d(*center))
        shape.CreatePurposeAttr("guide")
        shape.CreateVisibilityAttr("invisible")
        prim = shape.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
        prim.AddAppliedSchema("PhysxCollisionAPI")
        prim.CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float,
                             custom=False).Set(.004)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            self.surface, materialPurpose="physics")

    def box(self, label, center, size, tilt=0):
        shape = UsdGeom.Cube.Define(self.asset, self.path + "/" + label)
        shape.CreateSizeAttr(1)
        self.solid(shape, center)
        if tilt:
            shape.AddRotateXOp().Set(tilt)
        shape.AddScaleOp().Set(Gf.Vec3f(*size))

    def ball(self, label, center, radius):
        shape = UsdGeom.Sphere.Define(self.asset, self.path + "/" + label)
        shape.CreateRadiusAttr(radius)
        self.solid(shape, center)

    def rail(self, label, start, end, radius):
        a, b = Gf.Vec3d(*start), Gf.Vec3d(*end)
        shape = UsdGeom.Capsule.Define(self.asset, self.path + "/" + label)
        shape.CreateRadiusAttr(radius)
        shape.CreateHeightAttr((b - a).GetLength())
        shape.CreateAxisAttr("Z")
        self.solid(shape, (a + b) / 2)
        q = Gf.Rotation(Gf.Vec3d.ZAxis(), (b - a).GetNormalized()).GetQuat()
        shape.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Quatf(q))


def make_contacts(b, kind, item):
    # These dimensions follow the actual seat heights, post angles and pads.
    box, rail = b.box, b.rail
    for x, suffix in ((-1, "L"), (1, "R")):
        if kind == "arch":
            rail("Front" + suffix, (.210*x, -.252, .014), (.167*x, -.24, .44), .014)
            rail("Back" + suffix, (.229*x, .218, .014), (.196*x, .096, .663), .014)
            rail("Stile" + suffix, (.19*x, .09, .64), (.19*x, .134, .739), .016)
        if kind in ("shell", "side", "stool", "folding"):
            for y, tag in ((1, "B"), (-1, "F")):
                foot, leg = {
                    "shell": ((.202 if y == 1 else .207, .207), (.074, .055, .4)),
                    "side": ((.199, .181), (.09, .108, .43)),
                    "stool": ((.128, .128), (.10, .10, .414)),
                    "folding": ((.375, .173), (.375, .173, .73)),
                }[kind]
                r = .011 if kind == "stool" else .014
                rail("Leg" + suffix + tag, (x*foot[0], y*foot[1], r),
                     (x*leg[0], y*leg[1], leg[2]), r)
        if kind == "sled":
            rail("Runner" + suffix, (.195*x, -.207, .011), (.195*x, .205, .011), .011)
            for y, tag in ((1, "B"), (-1, "F")):
                rail("Upright" + suffix + tag, (.195*x, .205*y, .016),
                     (.147*x, .19*y, .605), .011)
        if kind == "bent":
            rail("Skid" + suffix, (-.232, .226*x, .011), (.207, .226*x, .011), .011)
            rail("Stand" + suffix, (-.232, .226*x, .012), (-.232, .226*x, .593), .011)
            rail("Span" + suffix, (-.232, .226*x, .593), (.213, .226*x, .593), .011)

    if kind == "arch":
        box("SeatPad", (0, -.080, .459), (.407, .415, .050))
        box("BackRest", (0, .176, .717), (.423, .058, .236), -18)
    elif kind in ("shell", "side"):
        box("SeatPad", (0, -.028, .446), (.427 if kind == "shell" else .401, .390, .054))
        box("BackRest", (0, .189, .628), (.398, .046, .385), -14)
        if item == "ShellChair05":
            box("Bag", (0, -.019, .611), (.335, .236, .301))
    elif kind == "sled":
        box("SeatPad", (0, -.032, .614), (.385, .415, .046))
        box("BackRest", (0, .204, .752), (.374, .049, .269), -18)
        rail("FootBar", (-.181, -.187, .232), (.181, -.187, .232), .009)
    elif kind == "stool":
        box("SeatPad", (0, 0, .433), (.285, .285, .040))
    elif kind == "bent":
        box("Top", (.017, 0, .607), (.423, .465, .019))
        box("Panel", (-.222, 0, .505), (.011, .421, .14))
        rail("Link", (.206, -.226, .012), (.206, .226, .012), .009)
    elif kind == "coffee":
        box("Top", (0, 0, .565), (.70, 1.165, .046))
        box("Column", (0, 0, .302), (.302, .672, .541))
        box("Foot", (0, 0, .018), (.49, .91, .036))
    elif kind == "folding":
        box("Top", (0, 0, .740), (.848, .516, .021))
        for side, tag in ((1, "A"), (-1, "B")):
            rail("Brace" + tag, (.375*side, -.163, .513), (.375*side, .163, .513), .009)


def swivel(asset, parts, base, seat, centers):
    # The five rolling contact points follow the caster pairs in each mesh.
    wheels = centers(parts, "Dual caster")
    sockets = centers(parts, "Caster socket")
    assert len(wheels) == 10 and len(sockets) == 5
    base.rail("Column", (0, .015, .089), (0, .015, .37), .024)
    for i, (x, y, z) in enumerate(sockets):
        w = sorted(wheels, key=lambda v: (v[0]-x)**2 + (v[1]-y)**2)[:2]
        wx, wy = [(w[0][j]+w[1][j])/2 for j in (0, 1)]
        base.ball("Caster%d" % i, (wx, wy, .026), .026)
        base.rail("Fork%d" % i, (wx, wy, .035), (x, y, .086), .016)
        base.rail("Spoke%d" % i, (0, .015, .137), (x, y, .086), .022)
    seat.box("SeatPad", (0, -.015, .461), (.465, .438, .053))
    seat.box("BackRest", (0, .249, .697), (.435, .045, .479), -12)
    seat.box("Mechanism", (0, .017, .409), (.15, .178, .066))
    for x, tag in ((-1, "L"), (1, "R")):
        seat.box("Arm" + tag, (.245*x, .057, .688), (.06, .278, .038))
        seat.rail("Bracket" + tag, (.245*x, .10, .488), (.256*x, .152, .68), .017)

    joint = UsdPhysics.RevoluteJoint.Define(asset, "/Model/Swivel")
    joint.CreateAxisAttr("Z")
    joint.CreateBody0Rel().SetTargets([base.path])
    joint.CreateBody1Rel().SetTargets([seat.path])
    joint.CreateCollisionEnabledAttr(False)
    pivot = Gf.Vec3f(0, .013, .38)
    joint.CreateLocalPos0Attr(pivot)
    joint.CreateLocalPos1Attr(pivot)
    # No angular stops, motor or spring. Damping models bearing drag.
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
    drive.CreateStiffnessAttr(0)
    drive.CreateDampingAttr(.006)
    drive.CreateTargetVelocityAttr(0)
    drive.CreateMaxForceAttr(1.1)


def export_furniture(stage, folder, objects, batches, draw):
    folder.mkdir(exist_ok=True)
    UsdGeom.Xform.Define(stage, "/World/Furniture")
    for name, source, kind, kg in FURNITURE:
        root = objects[source]
        transform = root.matrix_world
        inverse = transform.inverted()
        asset = Usd.Stage.CreateNew(str(folder / (name + ".usdc")))
        UsdGeom.SetStageUpAxis(asset, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(asset, 1)
        model = UsdGeom.Xform.Define(asset, "/Model")
        asset.SetDefaultPrim(model.GetPrim())
        model.GetPrim().SetCustomDataByKey("blenderSource", source)
        surface = contact_material(asset, kind == "swivel")
        parts = batches[name]
        assert parts, "Missing Blender assembly: " + source
        cache = {}

        def centers(items, label):
            from mathutils import Vector
            return [tuple((inverse @ o.matrix_world) @
                          (sum((Vector(v) for v in o.bound_box), Vector()) / 8))
                    for o in items if o.name.split(".")[0] == label]

        if kind == "swivel":
            base = Body(asset, "Base", 5.5, surface)
            seat = Body(asset, "Seat", kg-5.5, surface)
            swivel(asset, parts, base, seat, centers)
            fixed = [o for o in parts if o.name.split(".")[0] in BASE_PARTS]
            draw(asset, base.path, fixed, inverse, cache)
            draw(asset, seat.path, [o for o in parts if o not in fixed], inverse, cache)
        else:
            body = Body(asset, "Body", kg, surface)
            make_contacts(body, kind, name)
            draw(asset, body.path, parts, inverse, cache)
        asset.GetRootLayer().Save()

        # Keep the room frame and yaw. Provide clearance at the bottom of
        # the projection screen and at the wall behind the high chair.
        placement = UsdGeom.Xform.Define(stage, "/World/Furniture/" + name)
        placement.GetPrim().GetReferences().AddReference("./furniture/" + name + ".usdc")
        x, y, _ = transform.translation
        dx, dy = {"SledChair": (.125, 0), "HighChair": (0, -.025)}.get(name, (0, 0))
        placement.AddTranslateOp().Set(Gf.Vec3d(x + dx, y + dy, 0 if kg is None else .001))
        placement.AddRotateZOp().Set(degrees(atan2(transform[1][0], transform[0][0])))
        print("Furniture", name, len(parts), "parts", flush=True)
