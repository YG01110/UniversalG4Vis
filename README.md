# UniversalG4Vis.jl

A cross-platform, native Makie visualization driver for `Geant4.jl` built to safely handle C++ pointer extraction and bypass OpenGL limitations on Apple Silicon.

## 1. The Context
Native Geant4 visualization often struggles on modern macOS due to OpenGL deprecations, leading to segfaults or blank screens (see [Geant4.jl Issue #40](https://github.com/JuliaHEP/Geant4.jl/issues/40)). `UniversalG4Vis.jl` intercepts the C++ spatial data before it hits the legacy rendering pipeline and extracts it for native Julia handling.

## 2. Core Architecture
* **Safe Pointer Extraction:** Unwraps `CxxPtr` geometries from the Geant4 wrapper without triggering memory leaks or segmentation faults.
* **Native Interception:** Bypasses legacy OpenGL crashes by extracting spatial detector data directly from the Geant4 wrapper for cross-platform stability.
* **M4 Optimization:** Built and profiled specifically to ensure stable execution on Apple Silicon/ARM architectures.

## 3. Quick Start
```julia
using Geant4
using UniversalG4Vis

# Load the standard C++ Geant4 Detector Construction
detector = MyDetectorConstruction()

# Extract the C++ pointers safely
spatial_data = extract_geometry(detector)
