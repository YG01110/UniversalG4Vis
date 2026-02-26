# ==============================================================================
# UniversalG4Vis.jl
# Cross-platform Makie visualizer for Geant4.jl
# Built to safely handle CxxPtr traversal and silent Geant4 null pointers.
# ==============================================================================
module UniversalG4Vis

using Geant4
using GeometryBasics
using Colors
using GLMakie
using LinearAlgebra
using CxxWrap

export draw

# 1mm Geant4 = 0.1 display units to prevent Makie's camera from clipping
const SCALE = 0.1f0  

# --- MATERIAL COLOR MAPPING ---
function material_color(mat_ptr)
    # BEWARE: Geant4.jl silently returns a null pointer if a NIST material name 
    # is invalid. Calling GetName() on that null pointer causes a hard segfault.
    if mat_ptr.cpp_object == Ptr{Geant4.G4Material}(0)
        return nothing
    end
    
    name = lowercase(String(GetName(mat_ptr)))
    
    # Make air invisible to avoid staring at the outside of the World box
    occursin("air",      name) && return nothing
    occursin("pb",       name) && return RGBf(0.5, 0.5, 0.9)
    occursin("lead",     name) && return RGBf(0.5, 0.5, 0.9)
    occursin("al",       name) && return RGBf(0.8, 0.8, 0.8)
    occursin("water",    name) && return RGBf(0.2, 0.5, 1.0)
    occursin("vinyl",    name) && return RGBf(0.2, 0.9, 0.2)
    occursin("plastic",  name) && return RGBf(0.2, 0.9, 0.2)
    occursin("scint",    name) && return RGBf(0.2, 0.9, 0.2)
    
    return RGBf(0.7, 0.7, 0.7)
end

# --- SHAPE EXTRACTOR ---
function extract_shape(solid_ptr)
    # RULE: Only read shape types on traversal-retrieved pointers (CxxPtr). 
    # Calling virtual methods directly on Julia-owned *Allocated objects is unsafe.
    etype_str = String(GetEntityType(solid_ptr))
    
    if etype_str == "G4Box"
        b  = CxxPtr{G4Box}(solid_ptr)
        hx, hy, hz = Float32(GetXHalfLength(b)), Float32(GetYHalfLength(b)), Float32(GetZHalfLength(b))
        if hx > 1f-3 && hy > 1f-3 && hz > 1f-3 && hx < 1f8  && hy < 1f8  && hz < 1f8
            return Rect3f(Vec3f(-hx, -hy, -hz), Vec3f(2hx, 2hy, 2hz))
        end
    elseif etype_str == "G4Tubs"
        t  = CxxPtr{G4Tubs}(solid_ptr)
        r  = Float32(GetOuterRadius(t))
        hz = Float32(GetZHalfLength(t))
        if r > 1f-3 && hz > 1f-3 && r < 1f8 && hz < 1f8
            return Cylinder(Point3f(0f0, 0f0, -hz), Point3f(0f0, 0f0, hz), r)
        end
    elseif etype_str == "G4Trd"
        t   = CxxPtr{G4Trd}(solid_ptr)
        dx = max(Float32(GetXHalfLength1(t)), Float32(GetXHalfLength2(t)))
        dy = max(Float32(GetYHalfLength1(t)), Float32(GetYHalfLength2(t)))
        dz = Float32(GetZHalfLength(t))
        if dx > 1f-3 && dy > 1f-3 && dz > 1f-3 && dx < 1f8  && dy < 1f8  && dz < 1f8
            return Rect3f(Vec3f(-dx, -dy, -dz), Vec3f(2dx, 2dy, 2dz))
        end
    elseif etype_str == "G4Sphere"
        s = CxxPtr{G4Sphere}(solid_ptr)
        r = Float32(GetOuterRadius(s))
        if r > 1f-3 && r < 1f8
            return Sphere(Point3f(0f0, 0f0, 0f0), r)
        end
    end
    return nothing 
end

# --- MATH TRANSFORMS ---
scale_shape(shape::Rect3f)   = Rect3f(shape.origin * SCALE, shape.widths * SCALE)
scale_shape(shape::Cylinder) = Cylinder(shape.origin * SCALE, shape.extremity * SCALE, shape.r * SCALE)
scale_shape(shape::Sphere)   = Sphere(shape.center * SCALE, shape.r * SCALE)
scale_shape(shape)           = shape

function apply_transform(shape::Rect3f, m::Mat4f)
    o, s = shape.origin, shape.widths
    corners = [
        Vec3f(o[1], o[2], o[3]), Vec3f(o[1]+s[1], o[2], o[3]), 
        Vec3f(o[1], o[2]+s[2], o[3]), Vec3f(o[1]+s[1], o[2]+s[2], o[3]),
        Vec3f(o[1], o[2], o[3]+s[3]), Vec3f(o[1]+s[1], o[2], o[3]+s[3]), 
        Vec3f(o[1], o[2]+s[2], o[3]+s[3]), Vec3f(o[1]+s[1], o[2]+s[2], o[3]+s[3])
    ]
    transformed = [Vec3f((m * Vec4f(v[1], v[2], v[3], 1f0))[1:3]...) for v in corners]
    min_v = Vec3f(minimum(v[1] for v in transformed), minimum(v[2] for v in transformed), minimum(v[3] for v in transformed))
    max_v = Vec3f(maximum(v[1] for v in transformed), maximum(v[2] for v in transformed), maximum(v[3] for v in transformed))
    return Rect3f(min_v, max_v - min_v)
end

function apply_transform(shape::Cylinder, m::Mat4f)
    o4 = m * Vec4f(shape.origin..., 1f0)
    e4 = m * Vec4f(shape.extremity..., 1f0)
    return Cylinder(Point3f(o4[1:3]...), Point3f(e4[1:3]...), shape.r)
end

function apply_transform(shape::Sphere, m::Mat4f)
    c4 = m * Vec4f(shape.center..., 1f0)
    return Sphere(Point3f(c4[1:3]...), shape.r)
end
apply_transform(shape, m::Mat4f) = shape

function build_transform(phys_vol)
    pos = GetTranslation(phys_vol)
    tx, ty, tz = Float32(x(pos)), Float32(y(pos)), Float32(z(pos))

    r11, r21, r31, r12, r22, r32, r13, r23, r33 = try
        rm = GetRotation(phys_vol)
        if UInt(rm.cpp_object) == 0
            (1f0,0f0,0f0, 0f0,1f0,0f0, 0f0,0f0,1f0)
        else
            (Float32(xx(rm)), Float32(yx(rm)), Float32(zx(rm)),
             Float32(xy(rm)), Float32(yy(rm)), Float32(zy(rm)),
             Float32(xz(rm)), Float32(yz(rm)), Float32(zz(rm)))
        end
    catch
        (1f0,0f0,0f0, 0f0,1f0,0f0, 0f0,0f0,1f0)
    end

    return Mat4f(r11, r21, r31, 0f0, r12, r22, r32, 0f0, r13, r23, r33, 0f0, tx, ty, tz, 1f0)
end

# --- DECOUPLED SCENE GRAPH TRAVERSAL ---
function collect_volumes!(scene_data, phys_vol, parent_matrix::Mat4f)
    local_matrix  = build_transform(phys_vol)
    global_matrix = parent_matrix * local_matrix

    l_vol = GetLogicalVolume(phys_vol)
    solid = GetSolid(l_vol)
    shape = extract_shape(solid)

    if shape !== nothing
        mat   = GetMaterial(l_vol)
        color = material_color(mat)
        if color !== nothing
            world_shape  = apply_transform(shape, global_matrix)
            scaled_shape = scale_shape(world_shape)
            push!(scene_data, (shape=scaled_shape, color=color))
        end
    end

    # ALWAYS check daughter count before traversing. 
    # Calling GetDaughter on an empty volume throws a hard signal 11.
    n = GetNoDaughters(l_vol)
    if n == 0; return; end

    for i in 0:(n-1)
        collect_volumes!(scene_data, GetDaughter(l_vol, i), global_matrix)
    end
end

# --- LEGEND BUILDER ---
function build_legend(scene_data)
    known = [
        ("Lead (Pb)",    RGBf(0.5, 0.5, 0.9)),
        ("Scintillator", RGBf(0.2, 0.9, 0.2)),
        ("Aluminium",    RGBf(0.8, 0.8, 0.8)),
        ("Water",        RGBf(0.2, 0.5, 1.0))
    ]
    present_colors = Set(obj.color for obj in scene_data)
    return [(label, col) for (label, col) in known if col in present_colors]
end

# --- MAIN DRAW FUNCTION ---
function draw(p_world)
    if Sys.isapple()
        println("[G4Vis] Apple Silicon detected. Building Decoupled Native Scene Graph...")

        scene_data = NamedTuple[]
        collect_volumes!(scene_data, p_world, Mat4f(I))

        println("[G4Vis] $(length(scene_data)) visible volumes ready. Launching Metal viewer...")

        fig = Figure(size=(1200, 900), backgroundcolor=:gray10)
        Label(fig[0, 1:2], "Universal Geant4 Viewer (macOS Native)", color=:white, fontsize=20)

        # Using LScene instead of Axis3. 
        # Axis3 stretches aspect ratios and causes a "tunnel" clipping effect 
        # on large Geant4 world volumes. LScene keeps the 3D camera free.
        ax = LScene(fig[1, 1], show_axis=true)

        for obj in scene_data
            # Render a faint mesh for volume, bold wireframe for edges
            mesh!(ax, obj.shape, color=RGBAf(obj.color.r, obj.color.g, obj.color.b, 0.15), transparency=true)
            wireframe!(ax, obj.shape, color=obj.color, linewidth=1.5)
        end

        entries = build_legend(scene_data)
        if !isempty(entries)
            elements = [LineElement(color=c, linewidth=3) for (_, c) in entries]
            labels   = [l for (l, _) in entries]
            Legend(fig[1, 2], elements, labels,
                   backgroundcolor=:gray15, labelcolor=:white, framecolor=:gray50,
                   title="Materials", titlecolor=:white)
        end

        cam3d!(ax.scene)
        display(fig)
        println("[G4Vis] Viewer active. Close window to exit.")
    else
        println("[UniversalG4Vis] Linux/Windows detected. Falling back to OpenGL...")
        ui = G4UImanager!GetUIpointer()
        ApplyCommand(ui, "/vis/open OGL")
        ApplyCommand(ui, "/vis/drawVolume")
        ApplyCommand(ui, "/vis/viewer/set/autoRefresh true")
    end
end

end # module