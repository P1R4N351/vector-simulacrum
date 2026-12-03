# W8 early fork contact and settling

Across 15 camera pose estimates, the largest simulated cube acceleration magnitude during the lift rise was 0.986 g versus 3.065 g measured. The peak vector departure from the pre-rise median was 0.433 g versus 2.276 g. The strongest case moved the cube glyph pick two pixels to image right. The nominal early pose produced only 0.008 g departure.

During the raised-fork window, the direction change in that shifted pose was 0.021° versus 0.125° physical, with respective 90th-percentile packet scatter of 0.153° and 0.149°. Matching this quiet window alone can credit poses that barely disturb the cube. All poses used the same drive, lift model and seed. The baseline spans 0.8–1.25 s, the impact score 1.30–1.65 s, and the settling score 1.8–2.2 s after dispatch.

![Physical and simulated cube output](early-settling.png)

The build used the documented forks7.stl checksum, CoACD 1.0.14, threshold 0.025 and seed zero. One and four OpenMP threads both produced 52 parts with fixture SHA-256 7220305f56e7e692f5795966dd448f3e683b81c888146247ec8752ba7bae8882. The historical fixture had 58 parts and gave 0.434 g peak departure for the same shifted pose. Agreement on this metric does not establish identical contacts. The existing replay entry point still defaults to 58 parts.

Use the [fixture build instructions](README.md) and run python early_settling.py fixture.xml 52 for this artifact, with MuJoCo 4.0.1. [Per-pose scores](early-settling.csv) · [Camera registration](early-pose.md).
