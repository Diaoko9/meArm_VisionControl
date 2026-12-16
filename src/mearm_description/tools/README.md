# Regenerating meshes / URDF from the DXF

`MeArmV3.dxf` is the official MeArm V3.0 cut file (github.com/mearm/mearm, CC BY-SA 3.0).

```bash
pip install ezdxf shapely trimesh scipy mapbox_earcut manifold3d
cd tools
python3 extract.py MeArmV3.dxf 1.2   # -> parts.json   (closes 0.3-1 mm gaps in the drawing, finds parts & holes)
python3 clean.py                     # -> parts_clean.json (splits/merges, names the parts)
# build_meshes.py / gen_xacro.py write into ../meshes and ../urdf when run from the package root:
cd .. && python3 tools/build_meshes.py && python3 tools/gen_xacro.py
```
Run `build_meshes.py` and `gen_xacro.py` from the package root (they write to `meshes/` and `urdf/`).
`verify_fk.py` compares URDF FK with the controller's FK formula (needs `pip install yourdfpy`).
