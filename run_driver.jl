# ==============================================================================
# run_driver.jl
# Testbed for UniversalG4Vis. 
# Constructs standard primitives and tests strict material null-bindings.
# ==============================================================================
include("UniversalG4Vis.jl")
using .UniversalG4Vis
using Geant4

println(">> [SYSTEM] Booting Geometry Engine...")

# We keep a global registry array to hold Julia references to our C++ objects.
# This is standard Geant4.jl practice to prevent premature cleanup during the build.
const REGISTRY = Any[]

nist     = G4NistManager!Instance()
air      = FindOrBuildMaterial(nist, "G4_AIR")
lead     = FindOrBuildMaterial(nist, "G4_Pb")

# "G4_PLASTIC_SCINT_PTP" isn't a valid NIST name and will 
# silently return a null pointer. Using VINYLTOLUENE instead to get a valid address.
scint    = FindOrBuildMaterial(nist, "G4_PLASTIC_SC_VINYLTOLUENE")
water    = FindOrBuildMaterial(nist, "G4_WATER")
aluminum = FindOrBuildMaterial(nist, "G4_Al")

# Sanity check: Ensure Geant4 didn't hand us dead pointers
for (name, mat) in [("air",air), ("lead",lead), ("scint",scint), ("water",water), ("aluminum",aluminum)]
    if mat.cpp_object == Ptr{Geant4.G4Material}(0)
        error("FATAL: Material '$name' is null. You probably misspelled the NIST name.")
    end
end
println(">> [SYSTEM] All materials loaded and verified safe.")
println(">> [SYSTEM] Building geometry...")

# World (Air)
s_world = G4Box("World", 3000.0, 3000.0, 3000.0)
l_world = G4LogicalVolume(s_world, air, "LogWorld")
p_world = G4PVPlacement(nothing, G4ThreeVector(0.0,0.0,0.0), l_world, "PhysWorld", nothing, false, 0)
push!(REGISTRY, s_world, l_world, p_world)

# 1. Lead Box
s_box = G4Box("LeadBox", 200.0, 200.0, 200.0)
l_box = G4LogicalVolume(s_box, lead, "LogBox")
p_box = G4PVPlacement(nothing, G4ThreeVector(-1200.0, 0.0, 0.0), l_box, "PhysBox", l_world, false, 0)
push!(REGISTRY, s_box, l_box, p_box)

# 2. Scintillator Cylinder
s_cyl = G4Tubs("ScintCyl", 0.0, 180.0, 250.0, 0.0, 2pi)
l_cyl = G4LogicalVolume(s_cyl, scint, "LogCyl")
p_cyl = G4PVPlacement(nothing, G4ThreeVector(-400.0, 0.0, 0.0), l_cyl, "PhysCyl", l_world, false, 0)
push!(REGISTRY, s_cyl, l_cyl, p_cyl)

# 3. Water Sphere
s_sph = G4Sphere("WaterSph", 0.0, 200.0, 0.0, 2pi, 0.0, pi)
l_sph = G4LogicalVolume(s_sph, water, "LogSph")
p_sph = G4PVPlacement(nothing, G4ThreeVector(400.0, 0.0, 0.0), l_sph, "PhysSph", l_world, false, 0)
push!(REGISTRY, s_sph, l_sph, p_sph)

# 4. Aluminum Trapezoid
s_trd = G4Trd("AlTrd", 100.0, 200.0, 100.0, 200.0, 200.0)
l_trd = G4LogicalVolume(s_trd, aluminum, "LogTrd")
p_trd = G4PVPlacement(nothing, G4ThreeVector(1200.0, 0.0, 0.0), l_trd, "PhysTrd", l_world, false, 0)
push!(REGISTRY, s_trd, l_trd, p_trd)

println(">> [SYSTEM] Geometry built. $(length(REGISTRY)) objects safely anchored in memory.")

# Launch our custom universal visualization
UniversalG4Vis.draw(p_world)