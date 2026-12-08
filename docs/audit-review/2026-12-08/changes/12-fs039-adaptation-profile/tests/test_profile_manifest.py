"""Check the proposed run-manifest CLI against the profile in a candidate checkout."""

import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile


def main(repo):
    script = repo / "utils/summarize_mrac_pid_gains.py"
    profile = repo / "src/acsl_flight/params/control_algorithms/qrbp/MRAC_PID/gains_MRAC_PID.json"
    gains = json.loads(profile.read_bytes())
    key = "Gamma_x_translational"
    with tempfile.TemporaryDirectory() as tmp:
        for case in ("shipped", "single", "zero_matrix", "invalid_shape", "nonfinite"):
            fixture = copy.deepcopy(gains)
            block = fixture["TRANSLATIONAL"][key]
            if case == "single":
                block["scaling_coef"] = 0.125
            elif case == "zero_matrix":
                block["scaling_coef"] = 1.0
                block["matrix"] = [[0.] * 6 for _ in range(6)]
            elif case == "invalid_shape":
                block["matrix"].pop()
            elif case == "nonfinite":
                block["matrix"][0][0] = float("nan")
            path = Path(tmp) / "gains.json"
            path.write_bytes(profile.read_bytes() if case == "shipped" else json.dumps(fixture).encode())
            run = subprocess.run([sys.executable, script, path], capture_output=True, text=True)
            if case in ("invalid_shape", "nonfinite"):
                assert run.returncode != 0 and not run.stdout
            else:
                run.check_returncode()
                result = json.loads(run.stdout)
                assert result["profile_sha256"] == hashlib.sha256(path.read_bytes()).hexdigest()
                assert len(result["gamma_blocks"]) == result["total_gamma_blocks"] == 9
                assert result["nonzero_gamma_blocks"] == int(case == "single")
                target = result["gamma_blocks"][key]
                assert target["effective_max_abs"] == (0.125 if case == "single" else 0.)
                assert target["effective_nonzero_entries"] == (6 if case == "single" else 0)
            print(f"PASS {case}")


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve())
