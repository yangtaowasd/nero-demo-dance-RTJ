# AgileX Nero and Revo2 model assets

The `nero/` and `revo2/` directories were imported from:

- Repository: https://github.com/agilexrobotics/agx_arm_urdf
- Commit: `f6642ce0d7872c686f29c99e9e10cd23d1d49313`
- License: MIT; see `LICENSE` in this directory.

ROS package references were changed from `agx_arm_description` to
`neroarm_control` so the assets can be installed and loaded by this package.
The combined Nero/Revo2 Xacro uses this project's top-level Nero URDF to retain
the physical joint limits used by the driver and simulator.
