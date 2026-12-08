# External review tools

Both scripts come from an external review on 2026-12-08. Run these commands from the repository root so the relative source and data paths resolve.

- [review_diagnostics.py](review_diagnostics.py) checks wall and floor plane crossings, end-frame orientation, and joint steps in the archived v1 samples. Run `python tools/review/review_diagnostics.py`.
- [dh_vs_urdf.py](dh_vs_urdf.py) compares coursework DH and URDF flange positions and fits a joint-coordinate mapping. Run `python tools/review/dh_vs_urdf.py src`.
