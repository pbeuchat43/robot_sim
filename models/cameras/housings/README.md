# Camera housings

Reference the default prim of each USDC at the mounted stereo midpoint. All three use metres, +X forward through the lenses, +Y to the vehicle's left and +Z up. Each file includes its materials. The enclosing sensor rig supplies the optical and inertial frames.

| Housing file | Native source and origin | Visual stereo baseline |
|---|---|---:|
| [d455.usdc](d455.usdc) | RealSense’s ROS STL. Its front plate is 4.65 mm forward of the optical datum. The native mesh's +Z, +X and +Y correspond to housing forward, left and up. The 4.65 mm combines the vendor's 4.55 mm glass-to-zero and 0.10 mm glass recess. [Manufacturer mesh and mounting datums](https://github.com/realsenseai/realsense-ros/blob/960306819f45006ca3f903aa046bed32c509679a/realsense2_description/urdf/_d455.urdf.xacro) | 95 mm |
| [oak-d-pro.usdc](oak-d-pro.usdc) | Luxonis standard-FOV USB enclosure, shared by A00565 and FF-97. The two stereo apertures have native X coordinates 7 and 82 mm at Y = −6.986 mm. The depth datum uses Z = 6.1 mm inside the modules, an estimate about 3.8 mm behind the outer glass. Native +Z, +X and +Y correspond to forward, left and up. [Manufacturer STEP](https://github.com/luxonis/oak-hardware/tree/master/DM9098_OAK-D-Pro/Mechanical) | 75 mm |
| [zed-2i.usdc](zed-2i.usdc) | Stereolabs’ single-solid exterior. The front aperture centers sit at native X = −96.654 and +23.346 mm, Z = 6.390 mm. The depth datum uses Y = −24.294 mm, an estimate 8 mm inside the cover. Native −Y, +X and +Z correspond to forward, left and up. [Manufacturer 3D catalog](https://www.stereolabs.com/3dmodels) | 120 mm |

The calibrated baselines of the four cameras differ from those CAD spacings by at most 0.17 mm. Use the unit-specific calibration for the image origins. The housing protrudes at most 8.5 mm forward of the midpoint. A 20 mm camera near clip clears the housing in these configurations.

The front openings, separate lens finishes and inactive emitters represent their appearance through the protective glass. Small opaque surfaces model those visible details and keep the assets standalone. The D455 uses its silver enclosure, the OAK has a dark glass mask and finned case, and the ZED has a rough dark case, polarizer-tinted optics and a blank rear label. The label size and position were estimated against the rear M3 holes. These finishes do not encode filter transmission, a calibrated surface roughness, emitter output or optical polarization. [RealSense reference](https://store.realsenseai.com/buy-realsense-depth-camera-d455.html) · [Luxonis reference](https://shop.luxonis.com/products/oak-d-pro) · [Stereolabs reference](https://www.stereolabs.com/store/products/zed-2i)

## Rebuild

The generator verifies the SHA-256 of its inputs against the staged manufacturer files. It tessellates the original STEP solids with Open CASCADE, preserves the D455 STL, applies material assignments, and writes the self-contained USD crate files. Input download URLs and digests are in the [housing CAD inventory](../housing-cad.json).

Run the generator from `robot_sim` using the workstation's Python environment with OCP and OpenUSD.

```sh
.local/cad/venv/bin/python models/cameras/housings/build_housings.py
```

For another installation, pass `--cad-dir DIRECTORY` and `--output DIRECTORY`. The converted optical geometry is visual. Manufacturer B-rep files retain the original mechanical solids.
