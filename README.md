# Quaternions
Reproducible Python benchmarks comparing quaternions, Euler angles, and rotation matrices for spatial algebra studies.
# Research Question
How do quaternions, Euler angles, and rotation matrices compare in numerical stability and execution efficiency when performing continuous 3D rotations?
# Conventions Used
Representation: Scalar-first unit quaternions [w, x, y, z]
Multiplicaton: Hamilton product convention.
Euler Angles: Intrinsic ZYX yaw-pitch-roll rotation order
# Planned Experiments
Core Conversions & Sanity Checks: Round-trip conversions between ZYX Euler angles, 3x3 rotation matrices, and quaternions.
Gimbal Lock Demonstration: Pitch sweeping near +/- 90 degrees demonstrating loss of degrees of freedom in Euler angles versus smooth quaternion/matrix behavior.
Interpolation Comparison: Shortest-path SLERP vs. NLERP vs. Euler lerp angular velocity profiling.
Numerical Drift & Runtime Benchmarks: 10,000-step iterative composition orthogonality/norm drift analysis and FLOP/timing benchmarks.
# How to Run
Clone the repository and navigate into the project directory:
git clone <repository-url>
cd quaternions
Set up the Python virtual environment and install dependencies:
python3 -m venv .venv
source .venv/bin/activate
pip install numpy matplotlib
Run individual conversion and benchmark scripts:
python3 src/conversions.py
python3 src/gimbal_lock_demo.py
python3 src/slerp_vs_lerp.py
python3 benchmarks/drift_test.py
python3 benchmarks/runtime_bench.py
Project Details:
Project Focus: "How do quaternions, Euler angles, and rotation matrices compare in numerical stability and execution efficiency when performing continuous 3D rotations?"
Device & Platform: iPad (Safari on github.com + GitHub Codespaces)
Start Date: Sunday, December 27, 2026
Target Completion: Friday, January 1, 2027 (6 days, ~8–12 hours total)