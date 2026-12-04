"""Alias for psmove_newton.launch.py."""

import importlib.util
from pathlib import Path


def generate_launch_description():
    target = Path(__file__).parent / "psmove_newton.launch.py"
    spec = importlib.util.spec_from_file_location("psmove_newton", target)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()
