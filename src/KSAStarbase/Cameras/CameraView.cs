using Brutal.Numerics;
using KSA;

namespace KSAStarbase.Cameras;

/// <summary>
/// One open GoPro camera: a mount on one part of one vehicle, shown in one of the game's secondary viewports (the
/// picture-in-picture windows that View > Add Camera and the docking camera use). It owns the viewport the way a
/// DockingPort owns its docking camera (ViewportRegistry.TryClaimSecondaryViewport), puts it in the fixed camera
/// mode, and writes the pose from <see cref="CameraFeature"/>'s prefix on FixedController.OnFrame: after the vehicles
/// and the tower's subparts have moved, before Camera.OnFrame builds the view, so the picture does not lag the craft.
///
/// A main-view camera (<see cref="IsMainView"/>, at most one) poses the main viewport instead, with the full render:
/// shadows, plumes, particles. It keeps the main camera's mode, follow target, pose and field of view, and puts them
/// back when it closes. It follows the mount's vehicle without taking control, so the keys still fly the craft.
/// </summary>
internal sealed class CameraView : IViewportOwner
{
    internal CameraMountSpec Mount { get; }
    internal Part FullPart { get; }
    internal Vehicle Vehicle { get; private set; }
    internal IGameViewport? Viewport { get; private set; }
    internal bool IsMainView { get; }

    /// <summary>Set when the mount can no longer be posed (its part or subpart is gone); the next GUI pass closes it.</summary>
    internal bool Lost { get; private set; }

    private Part? _posePart;
    private Part? _aimPart;
    private TowerVec3 _lastUp;

    // The main view as it was before a main-view camera took it.
    private CameraMode _savedMode;
    private double3 _savedOffset, _savedRotation;
    private Part.Connector? _savedConnector;
    private IFollowable? _savedFollowing;
    private bool _savedTidalLocking;
    private double3 _savedLocalPosition;
    private doubleQuat _savedLocalRotation;
    private float _savedFovDeg;

    private CameraView(CameraMountSpec mount, Vehicle vehicle, Part fullPart, bool isMainView)
    {
        Mount = mount;
        Vehicle = vehicle;
        FullPart = fullPart;
        IsMainView = isMainView;
        _lastUp = mount.Up;
    }

    /// <summary>
    /// Takes the main view for the mount. Null with a reason when the mount's subparts are missing or the main view is
    /// in another mode that cannot be left here (the map).
    /// </summary>
    internal static CameraView? TryOpenMain(CameraMountSpec mount, Vehicle vehicle, Part fullPart, out string? why)
    {
        var view = new CameraView(mount, vehicle, fullPart, isMainView: true);
        if (!view.ResolveParts(out why))
            return null;
        IGameViewport main = Program.MainViewport;
        if (main.Mode == CameraMode.Map)
        {
            why = "leave the map view first";
            return null;
        }
        Camera camera = main.BaseCamera;
        FixedController controller = main.FixedController;
        view._savedMode = main.Mode;
        view._savedOffset = controller.CameraOffset;
        view._savedRotation = controller.CameraRotation;
        view._savedConnector = controller.DockingConnector;
        view._savedFollowing = camera.Following;
        view._savedTidalLocking = camera.TidalLocking;
        view._savedLocalPosition = camera.LocalPosition;
        view._savedLocalRotation = camera.LocalRotation;
        view._savedFovDeg = (float)(camera.GetFieldOfView() * (180.0 / Math.PI));
        view.Viewport = main;
        try
        {
            CameraFeature.Register(controller, view);
            controller.DockingConnector = null;
            if (!ReferenceEquals(camera.Following, vehicle))
                camera.SetFollow(vehicle, tidalLocking: true, changeControl: false, alert: false);
            if (main.Mode != CameraMode.Fixed)
                main.SetCameraMode(CameraMode.Fixed);
            camera.SetFieldOfView((float)mount.FovDeg);
        }
        catch (Exception ex)
        {
            CameraFeature.Unregister(controller);
            view.RestoreMain(putModeBack: true);
            view.Viewport = null;
            why = "the game would not hand over the main view: " + ex.Message;
            return null;
        }
        return view;
    }

    /// <summary>
    /// Puts the main view back as it was. The follow target only if this camera's vehicle is still the one followed (a
    /// load sets its own), and the mode only if it is still the fixed mode this camera set. Orbit and IVA rebuild their
    /// pose when they switch on; the free camera does not, so its pose is written before the switch and after it.
    /// </summary>
    private void RestoreMain(bool putModeBack)
    {
        IGameViewport main = Program.MainViewport;
        Camera camera = main.BaseCamera;
        FixedController controller = main.FixedController;
        controller.CameraOffset = _savedOffset;
        controller.CameraRotation = _savedRotation;
        controller.DockingConnector = _savedConnector;
        bool ours = ReferenceEquals(camera.Following, Vehicle);
        if (ours)
        {
            IFollowable? back = _savedFollowing;
            if (back == null || !ReferenceEquals(Universe.CurrentSystem?.Get(back.Id), back) || back is Vehicle { IsDisposed: true })
                back = Program.ControlledVehicle ?? (IFollowable)Vehicle;
            if (!ReferenceEquals(camera.Following, back))
                camera.SetFollow(back, _savedTidalLocking, changeControl: false, alert: false);
        }
        if (putModeBack && main.Mode == CameraMode.Fixed && _savedMode != CameraMode.Fixed)
        {
            bool free = _savedMode == CameraMode.Free;
            if (free && ours)
                WriteSavedPose(camera);
            main.SetCameraMode(_savedMode);
            if (free && ours)
                WriteSavedPose(camera);
        }
        camera.SetFieldOfView(_savedFovDeg);
    }

    private void WriteSavedPose(Camera camera)
    {
        camera.LocalPosition = _savedLocalPosition;
        camera.LocalRotation = _savedLocalRotation;
    }

    /// <summary>What a save should say for the main camera while this main-view camera has it: the view as it was.</summary>
    internal void PatchSave(CameraData data)
    {
        data.CameraMode = _savedMode == CameraMode.Fixed ? CameraMode.Orbit : _savedMode;
        if (_savedFollowing != null && ReferenceEquals(Universe.CurrentSystem?.Get(_savedFollowing.Id), _savedFollowing))
        {
            data.Following = new AstronomicalData(_savedFollowing.Id);
            data.TidalLocking = new BoolReference(_savedTidalLocking);
            data.PositionValue = _savedLocalPosition;
            data.RotationValue = _savedLocalRotation;
        }
    }

    /// <summary>The window title: the mount's name, with a hidden id so two cameras of one name stay two windows.</summary>
    internal string Title => Mount.Name + "###KsaStarshipCam" + (Viewport?.Id.Value ?? 0);

    /// <summary>Claims a free secondary viewport and points it at the mount. Null when none is free or the mount's subparts are missing.</summary>
    internal static CameraView? TryOpen(CameraMountSpec mount, Vehicle vehicle, Part fullPart, out string? why)
    {
        why = null;
        var view = new CameraView(mount, vehicle, fullPart, isMainView: false);
        if (!view.ResolveParts(out why))
            return null;
        if (!ViewportRegistry.TryClaimSecondaryViewport(view, out IGameViewport? viewport) || viewport == null)
        {
            why = "every camera window is in use (the docking cameras and View > Add Camera share the game's four)";
            return null;
        }
        view.Viewport = viewport;
        FixedController controller = viewport.FixedController;
        try
        {
            // Registered before the mode switch, so the switch-on prefix already knows this controller (no "Fixed camera" alert).
            CameraFeature.Register(controller, view);
            controller.DockingConnector = null;
            viewport.SetCameraMode(CameraMode.Fixed);
            viewport.BaseCamera.SetFollow(vehicle, tidalLocking: true, changeControl: false, alert: false);
            viewport.BaseCamera.SetFieldOfView((float)mount.FovDeg);
            viewport.SetName(view.Title);
            viewport.SetResizeAllowed(true);
            viewport.RequestResize(new int2(mount.Width, mount.Height));
            viewport.SetVisible(true);
        }
        catch (Exception ex)
        {
            CameraFeature.Unregister(controller);
            view.Close();
            why = "the game would not set up the camera window: " + ex.Message;
            return null;
        }
        return view;
    }

    /// <summary>
    /// Gives the viewport back: a window to the game (hidden and reset to its defaults); the main view as it was,
    /// unless <paramref name="leaveMain"/> (the editor or a load has set the main view up itself).
    /// </summary>
    internal void Close(bool leaveMain = false)
    {
        if (IsMainView)
        {
            if (Viewport != null && !leaveMain)
            {
                try
                {
                    RestoreMain(putModeBack: true);
                }
                catch (Exception ex)
                {
                    Log.Warning($"Cameras: putting the main view back after '{Mount.Name}' failed: {ex.Message}");
                }
            }
        }
        else if (Viewport != null && ViewportRegistry.TryGetOwned(this, out _))
        {
            ViewportRegistry.ReleaseSecondaryViewport(this);
        }
        Viewport = null;
    }

    /// <summary>
    /// Whether this view still has its viewport. A window: false once the player closed it. The main view: false once
    /// the player picked another camera mode (the map view is a pause: the fixed mode comes back after it).
    /// </summary>
    internal bool StillOwned => IsMainView
        ? Viewport != null && Viewport.Mode is CameraMode.Fixed or CameraMode.Map
        : Viewport != null && ViewportRegistry.TryGetOwned(this, out IGameViewport? owned) && ReferenceEquals(owned, Viewport);

    /// <summary>For a main view the player left by picking another mode: the follow target and FOV go back, the mode stays theirs.</summary>
    internal void ReleaseMainKeepMode()
    {
        if (!IsMainView || Viewport == null)
            return;
        try
        {
            RestoreMain(putModeBack: false);
        }
        catch (Exception ex)
        {
            Log.Warning($"Cameras: putting the main view back after '{Mount.Name}' failed: {ex.Message}");
        }
        Viewport = null;
    }

    internal float FovDeg
    {
        get => Viewport == null ? (float)Mount.FovDeg : (float)(Viewport.BaseCamera.GetFieldOfView() * (180.0 / Math.PI));
        set => Viewport?.BaseCamera.SetFieldOfView(Math.Clamp(value, (float)CameraDeclarationFile.MinFovDeg, (float)CameraDeclarationFile.MaxFovDeg));
    }

    /// <summary>
    /// Keeps the view on the vehicle that holds its part: a staging or an undocking can move the part to a new
    /// vehicle, and a load or a crash can take it away. False when the part is gone.
    /// </summary>
    internal bool Refresh()
    {
        if (Lost)
            return false;
        if (!ReferenceEquals(FullPart.Tree, Vehicle.Parts) || !ReferenceEquals(Universe.CurrentSystem?.Get(Vehicle.Id), Vehicle))
        {
            Vehicle? holder = FindHolder(FullPart);
            if (holder == null)
                return false;
            Vehicle old = Vehicle;
            Vehicle = holder;
            // The main view follows the new holder only if it still follows this camera's vehicle.
            if (Viewport != null && (!IsMainView || ReferenceEquals(Viewport.BaseCamera.Following, old)))
                Viewport.BaseCamera.SetFollow(holder, tidalLocking: true, changeControl: false, alert: false);
        }
        return ResolveParts(out _);
    }

    /// <summary>
    /// The live vehicle in the current system whose part tree holds <paramref name="part"/>, or null. A split moves
    /// the Part object into the new vehicle's tree, and the tree knows its vehicle (PartTree.OwningVehicle).
    /// </summary>
    internal static Vehicle? FindHolder(Part part)
    {
        Vehicle? owner = part.Tree?.OwningVehicle;
        if (owner == null || owner.IsDisposed || !ReferenceEquals(owner.Parts, part.Tree))
            return null;
        return ReferenceEquals(Universe.CurrentSystem?.Get(owner.Id), owner) ? owner : null;
    }

    private bool ResolveParts(out string? why)
    {
        why = null;
        _posePart = FindSubpart(FullPart, Mount.Subpart);
        if (_posePart == null)
        {
            why = $"the part has no subpart '{Mount.Subpart}'";
            return false;
        }
        _aimPart = null;
        if (Mount.Aim != null)
        {
            _aimPart = FindSubpart(FullPart, Mount.AimSubpart);
            if (_aimPart == null)
            {
                why = $"the part has no subpart '{Mount.AimSubpart}' to aim at";
                return false;
            }
        }
        return true;
    }

    /// <summary>The full part itself for an empty id, else its subpart of that template id.</summary>
    internal static Part? FindSubpart(Part full, string subpartId)
    {
        if (subpartId.Length == 0)
            return full;
        foreach (Part sub in full.SubParts)
            if (string.Equals(sub.Template?.Id, subpartId, StringComparison.Ordinal))
                return sub;
        return null;
    }

    /// <summary>Writes the camera's pose for this frame. Never throws; on a failure the camera keeps its last pose and the view is marked lost.</summary>
    internal void WritePose(Camera camera)
    {
        try
        {
            Part? pose = _posePart;
            if (pose == null || !ReferenceEquals(FullPart.Tree, Vehicle.Parts))
            {
                // Moved to another vehicle this frame (a staging): the GUI pass re-follows; hold the pose until then.
                return;
            }
            double3 positionVehicle = pose.PositionVehicleAsmbOffset(ToD(Mount.Position));
            doubleQuat poseToVehicle = pose.Asmb2VehicleAsmb;
            double3 forwardVehicle = Mount.Aim is { } aim && _aimPart != null
                ? _aimPart.PositionVehicleAsmbOffset(ToD(aim)) - positionVehicle
                : ToD(Mount.Forward).Transform(poseToVehicle);
            double3 upVehicle = ToD(Mount.Up).Transform(poseToVehicle);

            if (!CameraDeclarationFile.TryLookBasis(ToT(forwardVehicle), ToT(upVehicle), out TowerVec3 f, out TowerVec3 u)
                && !CameraDeclarationFile.TryLookBasis(ToT(forwardVehicle), _lastUp, out f, out u))
                return;
            _lastUp = u;

            doubleQuat body2Cce = Vehicle.Body2Cce;
            double3 forwardEcl = ToD(f).Transform(body2Cce);
            double3 upEcl = ToD(u).Transform(body2Cce);
            camera.LocalRotation = Camera.LookAtRotation(forwardEcl, upEcl);
            camera.PositionEcl = Vehicle.GetPositionEcl() + Vehicle.PosAsmbToBody(positionVehicle).Transform(body2Cce);
        }
        catch (Exception ex)
        {
            Lost = true;
            Log.WarnOnce("camera-pose-" + Mount.Key, $"Cameras: '{Mount.Name}' could not be posed, so it closes: {ex.Message}");
        }
    }

    private static double3 ToD(TowerVec3 v) => new(v.X, v.Y, v.Z);

    private static TowerVec3 ToT(double3 v) => new(v.X, v.Y, v.Z);
}
