# Third-party visual asset

`bbl-3dp-X1.stl` is the X1 build-plate visual from Bambu Lab's BambuStudio repository. It is **not a model of the complete printer**. Downloaded unchanged on 2026-11-12.

- Source: https://github.com/bambulab/BambuStudio/blob/master/resources/profiles/BBL/bbl-3dp-X1.stl
- Download: https://raw.githubusercontent.com/bambulab/BambuStudio/master/resources/profiles/BBL/bbl-3dp-X1.stl
- Upstream licence: GNU Affero General Public License v3; unchanged licence text is in `BambuStudio-LICENSE.txt`.
- SHA-256: `3d4568f775399d82d144460e60703bca5451a0d2b46b9b941c67eb68f76a6bbb`
- Original units: millimetres. Bounds: X 0..258, Y -10..266, Z -0.4..0. Gazebo visual uses a 0.001 scale and recentres it.
- Modifications: none to the STL. Scaling/translation are SDF visual transforms. Collision geometry is a separately authored conservative box.

The printer enclosure in this demo is authored proxy geometry (nominal outer size 389 x 389 x 457 mm; assumed opening/bed position). It is not downloaded CAD, manufacturer-validated geometry or an exact digital twin.

Robot meshes and calibrated nominal descriptions are supplied by the official installed `ur_description` and `ur_simulation_gz` packages, under their upstream licences; they are not copied into this repository.

Nominal UR5 DH parameters for the educational FK/IK module:
https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/
