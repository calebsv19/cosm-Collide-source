# Demonstration geometry

The included geometry, generated collision representations, and reference
views are the project-owned procedural fixtures from Collide 0.2.1.

- The compound calibration meshes come from the six procedural recipes
  recorded in [the calibration manifest](../assets/collision3d/compound_calibration_stl/manifest.json).
  The geometry, generated representation data, and projected reference masks
  belong to those examples.
- The [low-poly asset manifest](../assets/collision3d/low_poly_stl/manifest.json)
  records the curated cube, floor, arch, and U-bracket sources. The additional
  low-poly collision parts and authoring records supply the deterministic
  concave STL demonstrations.
- The [wrench provenance record](../assets/collision3d/real_asset_stl/provenance/open_end_wrench_v1.json)
  records an original procedural source and its checksum. Its source mesh,
  overlay and compiled collision representation are included for the
  twin-wrench demonstration.

The release's internal provenance fields are preserved in these data records.
The included first-party examples are licensed under [Apache-2.0](../LICENSE)
for this distribution.
