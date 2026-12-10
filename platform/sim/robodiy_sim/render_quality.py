"""Isaac Sim 5.1 render helpers for the workcells (textured PBR materials, HDRI dome, asset warm-up, capture).

Import this module only AFTER creating SimulationApp. No downloads, scene
proxies or motion are created here. Imported robot/environment USD materials
should remain intact. The capture helper holds physics fixed for subframes.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
import hashlib
import math
import time


@dataclass(frozen=True)
class RenderPreset:
    name: str
    width: int
    height: int
    mode: str = "PathTracing"
    spp: int = 8
    total_spp: int = 64
    subframes: int = 8
    max_bounces: int = 8
    denoise: bool = True


# Start with STILL to judge assets, scale, framing and materials. MOTION is an
# offline-rendering preset, not a real-time framerate promise.
STILL = RenderPreset("still_1080p_512spp", 1920, 1080, spp=16, total_spp=512, subframes=32)
MOTION = RenderPreset("motion_720p_64spp", 1280, 720)
PREVIEW = RenderPreset("preview_720p_16spp", 1280, 720, spp=4, total_spp=16, subframes=4)


def configure_renderer(preset: RenderPreset = STILL):
    """Set documented RTX controls and return actual settings readback.

    spp*subframes is the requested sample budget. totalSpp caps accumulation.
    Native asset MDL compilation and first texture loads need a separate warmup.
    """
    import carb.settings

    if preset.spp < 1 or preset.spp > 32:
        raise ValueError("RTX spp per render launch must be within 1..32")
    if preset.total_spp > preset.spp * preset.subframes:
        raise ValueError("subframes are insufficient to reach requested totalSpp")
    settings = carb.settings.get_settings()
    values = {
        "/rtx/rendermode": preset.mode,
        "/rtx/pathtracing/spp": preset.spp,
        "/rtx/pathtracing/totalSpp": preset.total_spp,
        "/rtx/pathtracing/maxBounces": preset.max_bounces,
        "/rtx/pathtracing/maxSpecularAndTransmissionBounces": 8,
        "/rtx/pathtracing/optixDenoiser/enabled": preset.denoise,
        "/rtx/pathtracing/optixDenoiser/blendFactor": 0.0,
        # No temporal effects hide the contact/clearance inspection.
        "/rtx/pathtracing/optixDenoiser/temporalMode/enabled": False,
        "/omni/replicator/captureOnPlay": False,
        "/omni/replicator/captureMotionBlur": False,
        "/app/asyncRendering": False,
        "/app/renderer/waitIdle": True,
    }
    for key, value in values.items():
        settings.set(key, value)
    return {"preset": asdict(preset), "actual_settings": {k: settings.get(k) for k in values}}


def _require_local(path):
    p = Path(path).expanduser().resolve()
    if not p.is_file():
        raise FileNotFoundError(f"Required real texture/HDRI is missing: {p}")
    return p


def asset_record(path):
    p = _require_local(path)
    return {"path": str(p), "bytes": p.stat().st_size,
            "sha256": hashlib.sha256(p.read_bytes()).hexdigest()}


def create_textured_pbr(stage, material_path, *, albedo, roughness=None,
                        metallic=None, normal=None, color=(1., 1., 1.),
                        roughness_value=.5, metallic_value=0., uv_scale=(1., 1.)):
    """Build standard USD PBR with real local texture files and correct colorspaces.

    Requires existing mesh UVs (primvars:st); never auto-wrap CAD with arbitrary
    image projections. Normal input expects an OpenGL tangent-space normal map.
    Scalar maps read R. Packed ORM maps must be split or wired separately.
    Use this only on new scene meshes, not over imported robot MDL materials.
    """
    from pxr import Gf, Sdf, UsdShade

    paths = {"albedo": _require_local(albedo)}
    for key, value in [("roughness", roughness), ("metallic", metallic), ("normal", normal)]:
        if value:
            paths[key] = _require_local(value)
    mat = UsdShade.Material.Define(stage, material_path)
    surf = UsdShade.Shader.Define(stage, material_path + "/Surface")
    surf.CreateIdAttr("UsdPreviewSurface")
    surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness_value)
    surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic_value)
    reader = UsdShade.Shader.Define(stage, material_path + "/ReadUV")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
    transform = UsdShade.Shader.Define(stage, material_path + "/UVScale")
    transform.CreateIdAttr("UsdTransform2d")
    transform.CreateInput("in", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
    transform.CreateInput("scale", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*uv_scale))
    transform.CreateOutput("result", Sdf.ValueTypeNames.Float2)
    for name, path in paths.items():
        tx = UsdShade.Shader.Define(stage, material_path + "/" + name.title() + "Texture")
        tx.CreateIdAttr("UsdUVTexture")
        tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(path)))
        tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(transform.ConnectableAPI(), "result")
        tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB" if name == "albedo" else "raw")
        tx.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        tx.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        if name == "normal":
            tx.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2., 2., 2., 1.))
            tx.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1., -1., -1., 0.))
        tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        tx.CreateOutput("r", Sdf.ValueTypeNames.Float)
        target = "diffuseColor" if name == "albedo" else name
        kind = Sdf.ValueTypeNames.Normal3f if name == "normal" else Sdf.ValueTypeNames.Color3f if name == "albedo" else Sdf.ValueTypeNames.Float
        surf.CreateInput(target, kind).ConnectToSource(tx.ConnectableAPI(), "rgb" if name in ("albedo", "normal") else "r")
    mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")
    return mat, {name: asset_record(path) for name, path in paths.items()}


def bind_textured_material(mesh_prim, material, *, override_native=False):
    from pxr import UsdGeom, UsdShade

    if not mesh_prim.IsA(UsdGeom.Mesh):
        raise TypeError("Bind to a UV-unwrapped mesh, not a primitive box")
    uv = UsdGeom.PrimvarsAPI(mesh_prim).GetPrimvar("st")
    if not uv or not uv.HasValue():
        raise ValueError(f"No UV coordinates on {mesh_prim.GetPath()}")
    existing, _ = UsdShade.MaterialBindingAPI(mesh_prim).ComputeBoundMaterial()
    if existing and not override_native:
        raise ValueError(f"Preserving native asset material at {mesh_prim.GetPath()}; set override_native explicitly")
    UsdShade.MaterialBindingAPI.Apply(mesh_prim).Bind(material)


def _look_at(prim, position, target):
    from pxr import Gf, UsdGeom

    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*position), Gf.Vec3d(*target), Gf.Vec3d(0., 0., 1.))
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(view.GetInverse())


def add_workcell_lighting(stage, *, hdri, target=(0., 0., .9),
                          dome_intensity=350., dome_rotation_deg=30.):
    """HDR reflections plus large overhead/window panels; no flat white dome fallback.

    Positions are meters and assume Z-up. Intensity is an initial renderer
    setting, not a calibrated lux claim: judge the still and tune exposure once.
    """
    from pxr import Gf, Sdf, UsdGeom, UsdLux

    p = _require_local(hdri)
    dome = UsdLux.DomeLight.Define(stage, "/World/Lighting/Environment")
    dome.CreateTextureFileAttr(Sdf.AssetPath(str(p)))
    dome.CreateTextureFormatAttr("latlong")
    dome.CreateIntensityAttr(dome_intensity)
    UsdGeom.XformCommonAPI(dome.GetPrim()).SetRotate(Gf.Vec3f(0., 0., dome_rotation_deg))
    # Large sources produce soft-edged shadows and meaningful metallic highlights.
    panels = [
        ("CeilingKey", (-.9, -.4, 2.8), (1.5, .6), 1800., 5000.),
        ("CameraSoftFill", (.2, -1.3, 1.9), (1.6, 1.0), 600., 5600.),
        ("WindowFill", (-.75, 1.45, 1.9), (1.3, .9), 750., 6500.),
        ("BenchStrip", (.18, .39, 1.52), (1.09, .04), 600., 5000.),
    ]
    records = []
    for name, pos, size, intensity, temperature in panels:
        rect = UsdLux.RectLight.Define(stage, "/World/Lighting/" + name)
        rect.CreateWidthAttr(size[0]); rect.CreateHeightAttr(size[1])
        rect.CreateIntensityAttr(intensity); rect.CreateNormalizeAttr(True)
        rect.CreateEnableColorTemperatureAttr(True); rect.CreateColorTemperatureAttr(temperature)
        _look_at(rect.GetPrim(), pos, target)
        records.append({"name": name, "position_m": pos, "size_m": size,
                        "intensity": intensity, "temperature_K": temperature})
    return {"hdri": asset_record(p), "dome_intensity": dome_intensity, "panels": records}


def create_camera(rep, name, position, target, *, preset=STILL,
                  focal_length_mm=40., sensor_width_mm=36., f_stop=0.):
    """Replicator camera optics are in mm; positions/focus are stage meters.

    f_stop=0 disables DOF for contact inspection. Use 5.6–8 only for optional
    hero stills; do not blur away task evidence. Do not use Camera sensor API
    meter-valued setters interchangeably with this Replicator function.
    """
    distance = math.sqrt(sum((a-b)**2 for a, b in zip(position, target)))
    cam = rep.create.camera(name=name, position=tuple(position), look_at=tuple(target),
                            focal_length=focal_length_mm, horizontal_aperture=sensor_width_mm,
                            focus_distance=distance, f_stop=f_stop,
                            clipping_range=(.01, 1000.))
    product = rep.create.render_product(cam, (preset.width, preset.height))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach([product])
    info = {"name": name, "position_m": position, "target_m": target,
            "focal_length_mm": focal_length_mm, "sensor_width_mm": sensor_width_mm,
            "horizontal_fov_deg": math.degrees(2*math.atan(sensor_width_mm/(2*focal_length_mm))),
            "focus_distance_m": distance, "f_stop": f_stop,
            "resolution": [preset.width, preset.height]}
    return cam, product, rgb, info


def wait_for_assets(app, *, timeout_s=240., consecutive_ready_frames=12):
    """Warm textures/MDL before recording; call before the controlled rollout."""
    from isaacsim.core.utils.stage import is_stage_loading

    start = time.monotonic(); ready = 0
    while ready < consecutive_ready_frames:
        if time.monotonic()-start > timeout_s:
            raise TimeoutError("Stage/texture warmup timed out; inspect Kit missing-asset logs")
        app.update()
        ready = 0 if is_stage_loading() else ready+1
    return {"warmup_seconds": time.monotonic()-start, "ready_frames": ready}


def capture_fixed_physics(rep, rgb_annotator, *, preset=STILL, retries=3):
    """Render subframes of ONE physics state. Never silently omit a cold frame."""
    import numpy as np
    import omni.timeline

    timeline = omni.timeline.get_timeline_interface()
    before = timeline.get_current_time()
    for _ in range(retries):
        rep.orchestrator.step(rt_subframes=preset.subframes, delta_time=0.0, pause_timeline=False)
        data = rgb_annotator.get_data()
        if isinstance(data, dict):
            data = data.get("data")
        if data is not None:
            frame = np.asarray(data)
            if frame.ndim == 3 and frame.shape[:2] == (preset.height, preset.width) and frame.shape[2] >= 3:
                after = timeline.get_current_time()
                if abs(after-before) > 1e-6:
                    raise RuntimeError("Capture advanced timeline; do not mix renderer subframes with physics actions")
                return frame[..., :3].copy(), {"timeline_time_s": before,
                    "physics_time_delta_s": after-before, "subframes": preset.subframes,
                    "spp_per_launch": preset.spp, "requested_total_spp": preset.total_spp}
    raise RuntimeError("No complete RGB frame after warmup; abort instead of encoding a shortened video")


def image_metrics(frame):
    """Diagnostics only; metrics cannot establish perceptual photorealism."""
    import numpy as np

    f = np.asarray(frame)[..., :3].astype(float)/255.
    return {"mean_rgb": f.mean(axis=(0, 1)).tolist(), "std_rgb": f.std(axis=(0, 1)).tolist(),
            "near_black_fraction": float((f.max(axis=2) < .01).mean()),
            "near_white_fraction": float((f.min(axis=2) > .99).mean()),
            "p01": float(np.percentile(f, 1)), "p99": float(np.percentile(f, 99))}
