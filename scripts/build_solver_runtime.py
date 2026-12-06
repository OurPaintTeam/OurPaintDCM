"""Build a CPU-only ONNX Runtime with the operators used by solver_selector_cache_qr.ort."""

import argparse
import os
import subprocess
import sys
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="ONNX Runtime v1.23.2 source directory")
    parser.add_argument("build", type=Path)
    parser.add_argument("install", type=Path)
    args = parser.parse_args()
    temporary = args.build.resolve() / "tmp"
    temporary.mkdir(parents=True, exist_ok=True)
    environment = dict(os.environ, TMPDIR=str(temporary), TEMP=str(temporary), TMP=str(temporary),
                       XDG_CACHE_HOME=str(args.build.resolve() / "cache"))
    operators = Path(__file__).resolve().parents[1] / "models/solver_selector_cache_qr.required_operators_and_types.config"
    subprocess.run([
        sys.executable, str(args.source.resolve() / "tools/ci_build/build.py"),
        "--build_dir", str(args.build.resolve()), "--config", "Release", "--parallel", "12",
        "--build_shared_lib", "--minimal_build", "--disable_ml_ops", "--disable_rtti", "--target", "onnxruntime",
        "--include_ops_by_config", str(operators), "--enable_reduced_operator_type_support",
        "--skip_tests", "--skip_submodule_sync", "--enable_lto",
        "--cmake_extra_defines", "CMAKE_INSTALL_PREFIX=" + str(args.install.resolve()),
        "onnxruntime_BUILD_UNIT_TESTS=OFF",
    ], check=True, env=environment)
    subprocess.run(["cmake", "--install", str(args.build.resolve() / "Release"), "--config", "Release", "--strip"],
                   check=True, env=environment)


if __name__ == "__main__":
    main()
