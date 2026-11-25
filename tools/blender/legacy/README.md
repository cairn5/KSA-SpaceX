# Retired scripts

These built `model/KSAStarship.blend` in KSA's own layout (a mesh atlas collection, one collection per
prefab, a ship preview of collection instances). On 2026-11-25 the .blend moved to the ship assembled
in place (`make_in_place.py` did that once) and became the source of truth: edit it in Blender, and
`tools/blender/export_glb.py` compiles it into KSA's layout. They are kept for their history and
numbers (profiles, RCS placement), not to be run on the current .blend.

- `setup_blend.py`: model/source glbs -> a .blend in KSA's layout.
- `build_procedural.py`: remodelled that .blend non-destructively (profiles, geometry nodes).
- `make_in_place.py`: that .blend -> the in-place one.
