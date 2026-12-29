"""Parametrized unit tests for PID controller.

Tests the PID controller with comprehensive input signals and verifies
outputs match expected values from CSV files.

Test cases are loaded from test_cases.yaml and I/O data from CSV files.
"""

import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

# Add parent directory to path for imports
sys.path.insert(0, str(Path(__file__).parent.parent))

from python_pid import PIDController

# Locate test files relative to this file, so tests run from any folder
TESTS_DIR = Path(__file__).parent
DATA_DIR = TESTS_DIR / "data"


def load_test_cases():
    """Load test cases from YAML file."""
    yaml_file = TESTS_DIR / "test_cases.yaml"
    with open(yaml_file, "r", encoding="utf-8") as f:
        config = yaml.safe_load(f)

    # Build test cases list
    test_cases = []
    for test_name, test_spec in config["test_cases"].items():
        test_case = {
            "name": test_name,
            "controller": config["controllers"][test_spec["controller"]],
            "io_data": test_spec["io_data"],
        }
        test_cases.append(test_case)

    return test_cases


def load_io_data(csv_file):
    """Load complete input-output data from CSV file.

    Expected CSV columns: r, y, uff, uman, utrack, Tx, auto, track, u

    Args:
        csv_file: Path to CSV file

    Returns:
        dict: Dictionary with keys for each column containing lists
    """
    import csv

    data = {
        "r": [],
        "y": [],
        "uff": [],
        "uman": [],
        "utrack": [],
        "Tx": [],
        "auto": [],
        "track": [],
        "u": [],
    }

    with open(csv_file, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            data["r"].append(float(row["r"]))
            data["y"].append(float(row["y"]))
            data["uff"].append(float(row["uff"]))
            data["uman"].append(float(row["uman"]))
            data["utrack"].append(float(row["utrack"]))
            data["Tx"].append(float(row["Tx"]))
            data["auto"].append(row["auto"].lower() == "true")
            data["track"].append(row["track"].lower() == "true")
            data["u"].append(float(row["u"]))

    return data


# Load test cases from YAML
TEST_CASES = load_test_cases()


@pytest.mark.parametrize("test_case", TEST_CASES, ids=lambda x: x["name"])
def test_pid_controller(test_case):
    """Test PID controller with comprehensive input-output data.

    Loads complete I/O data from CSV (r, y, uff, uman, utrack, Tx,
    auto, track, u) and verifies controller produces expected outputs.
    """
    # Create CSV file path
    csv_filepath = DATA_DIR / test_case["io_data"]

    # Load complete I/O data
    data = load_io_data(csv_filepath)

    # Get controller configuration
    ctrl = test_case["controller"]

    # Create controller with test parameters
    controller = PIDController(
        kp=ctrl["kp"],
        ki=ctrl["ki"],
        kd=ctrl["kd"],
        umin=ctrl["umin"],
        umax=ctrl["umax"],
    )

    # Run controller with inputs from CSV
    outputs = []
    n_steps = len(data["r"])
    for i in range(n_steps):
        u = controller(
            r=data["r"][i],
            y=data["y"][i],
            uff=data["uff"][i],
            uman=data["uman"][i],
            utrack=data["utrack"][i],
            Tx=data["Tx"][i],
            track=data["track"][i],
            auto=data["auto"][i],
        )
        outputs.append(u)

    # Verify outputs match expected values (within tolerance)
    np.testing.assert_allclose(
        outputs,
        data["u"],
        rtol=1e-10,
        atol=1e-12,
        err_msg=f"Test case {test_case['name']} failed",
    )


def test_pid_controller_repr():
    controller = PIDController(kp=1.0, ki=0.5, kd=0.1, umin=-10.0, umax=10.0)
    assert repr(controller) == (
        "PIDController(kp=1.0, ki=0.5, kd=0.1, TfTs=10.0, umin=-10.0, umax=10.0, "
        "u0=0.0, b=1.0)"
    )


# NaN inputs
#
# The reference implementation does not specify how NaN inputs are
# handled. This repository follows the pseudo-code as written: a NaN
# in any input that the output depends on gives a NaN output in that
# step, the internal state may be corrupted afterwards, and reset()
# must be called before the controller is used again.

NAN = float("nan")

NAN_TEST_CONTROLLERS = {
    "PID": {"kp": 1.0, "ki": 0.5, "kd": 0.1, "umin": -10.0, "umax": 10.0},
    "P": {"kp": 1.0, "ki": 0.0, "kd": 0.0, "umin": -10.0, "umax": 10.0},
}

# Inputs the output depends on, with the mode in which each is used
NAN_TEST_INPUTS = {
    "r": {},
    "y": {},
    "uff": {},
    "Tx": {},
    "utrack": {"track": True},
    "uman": {"auto": False},
}

NORMAL_INPUTS = {
    "r": 1.0,
    "y": 0.5,
    "uff": 0.0,
    "uman": 0.0,
    "utrack": 0.0,
    "Tx": 1.0,
}


def run_normal_steps(controller, n=3):
    """Run the controller for n steps with ordinary inputs."""
    return [controller(r=1.0, y=0.1 * k) for k in range(n)]


@pytest.mark.parametrize("ctrl_name", NAN_TEST_CONTROLLERS)
@pytest.mark.parametrize("input_name", NAN_TEST_INPUTS)
def test_nan_input_gives_nan_output(ctrl_name, input_name):
    controller = PIDController(**NAN_TEST_CONTROLLERS[ctrl_name])
    run_normal_steps(controller)
    inputs = {**NORMAL_INPUTS, **NAN_TEST_INPUTS[input_name]}
    inputs[input_name] = NAN
    assert np.isnan(controller(**inputs))


def test_nan_measurement_in_manual_mode():
    # In manual mode the output is uman, so a NaN measurement doesn't
    # affect it (although it still enters the filter state)
    controller = PIDController(**NAN_TEST_CONTROLLERS["PID"])
    run_normal_steps(controller)
    assert controller(r=1.0, y=NAN, uman=2.0, auto=False) == 2.0


def test_unused_nan_tracking_signal():
    # utrack is only used in tracking mode
    controller = PIDController(**NAN_TEST_CONTROLLERS["PID"])
    run_normal_steps(controller)
    assert not np.isnan(controller(r=1.0, y=0.5, utrack=NAN, track=False))


def test_nan_measurement_persists():
    # Documents the current behaviour, which is not part of the contract:
    # a NaN measurement stays in the filter state, so later outputs are
    # NaN even after valid measurements return
    controller = PIDController(**NAN_TEST_CONTROLLERS["PID"])
    run_normal_steps(controller)
    controller(r=1.0, y=NAN)
    assert all(np.isnan(run_normal_steps(controller)))


@pytest.mark.parametrize("ctrl_name", NAN_TEST_CONTROLLERS)
def test_reset_after_nan(ctrl_name):
    # After reset(), the controller behaves exactly like a new one
    controller = PIDController(**NAN_TEST_CONTROLLERS[ctrl_name])
    run_normal_steps(controller)
    controller(r=1.0, y=NAN)
    controller.reset()
    expected = run_normal_steps(
        PIDController(**NAN_TEST_CONTROLLERS[ctrl_name])
    )
    assert run_normal_steps(controller, n=3) == expected


if __name__ == "__main__":
    # Run tests with pytest
    pytest.main([__file__, "-v"])
