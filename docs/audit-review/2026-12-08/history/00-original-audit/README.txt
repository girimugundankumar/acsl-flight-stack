Flight Stack yaw audit
Reviewed repository: andrealaffly/ACSL-flightstack-winged
Commit: 8fabec381e4d7c99f294abab89f065e5fe0cb8ee

Files:
- Flight_Stack_Yaw_Audit.md: findings, derivations, source links and remedies.
- verify_yaw_initialization.py: independent algebraic reproductions.
- yaw_audit_results.json: output from the successful checked-checkout run.

Requirements: Python 3, NumPy, SciPy.
Run:
  python3 verify_yaw_initialization.py
Optional source and gain fixture verification:
  python3 verify_yaw_initialization.py --repo /path/to/ACSL-flightstack-winged

The optional checkout must be at the reviewed commit.
Checks passed with NumPy 2.3.5 and SciPy 1.17.0.
This is not compiled-controller, closed-loop or flight validation.
No flight-stack code is changed by the script or included as a deployment patch.
