# robot licenses

Copyright © 2026 Patrick Spencer and contributors

The following licenses apply to the project's original work.

| Material | License |
| --- | --- |
| Software, firmware, tests, build scripts and CAD generators | [MIT](LICENSE-MIT.txt) |
| Mechanical designs, design specifications, technical drawings, CAD models and fabrication files | [CERN-OHL-P-2.0](LICENSE-CERN-OHL-P-2.0.txt) |
| Documentation, explanatory illustrations, charts and reports | [CC BY 4.0](LICENSE-CC-BY-4.0.txt) |

The mechanical designs are Covered Source under CERN-OHL-P-2.0. This
includes the arm and catalog TOML files in `src/robot/arm/` and the
designs expressed in code or documentation. For example, MIT covers the
Python code that generates a part, CERN-OHL-P-2.0 covers the part design
and its DXF, and CC BY 4.0 covers the prose explaining the design.

## Third-party material

Third-party material retains its own terms. This includes vendor documents
in `hardware/datasheets/`, externally sourced robot models and dependencies.
Keep the uPlot notice in `src/robot/dashboard/uPlot.min.css` with both
uPlot assets and the notices in `firmware/xdrive/servo7-source.zip`
with the corresponding firmware sources.
