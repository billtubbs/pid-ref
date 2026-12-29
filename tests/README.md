# PID Controller Tests

This directory contains the tests for the Python, C++ and Julia
implementations of the PID controller. All three are tested against the
same input-output data, so they must produce the same outputs.

## File Structure

```text
tests/
├── test_cases.yaml              # Test case definitions (shared)
├── generate_io_data.py          # Script to generate the test data
├── data/                        # Shared test data
│   ├── step.csv                 # Base signal: step sequence
│   ├── random_1.csv             # Base signal: random sequence (seed=42)
│   ├── random_2.csv             # Base signal: random sequence (seed=43)
│   ├── true_to_false.csv        # Base signal: boolean switching
│   ├── false_to_true.csv        # Base signal: boolean switching
│   ├── irregular_time.csv       # Base signal: irregular execution periods
│   ├── P_step.csv               # I/O data for each test case
│   ├── PI_step.csv
│   └── ...
├── test_python_pid.py           # Python: I/O data tests (pytest)
├── test_python_pid_control.py   # Python: closed-loop tests (pytest)
├── test_python_conversion.py    # Python: continuous-time gain conversion
├── simulator.py                 # Python: plant simulators for closed-loop tests
├── test_cpp_pid.cpp             # C++: I/O data tests (Catch2)
├── Makefile                     # C++: build and run the tests
├── CPP_SETUP.md                 # C++: setup and debugging guide
├── setup_cpp_tests.sh / .bat    # C++: setup scripts
└── test_julia_pid.jl            # Julia: I/O data and unit tests
```

## Test Configuration (test_cases.yaml)

The YAML file is organized into two sections:

### 1. Controllers

Defines controller configurations:

```yaml
controllers:
  P:
    description: "P-only controller"
    kp: 1.0
    ki: 0.0
    kd: 0.0
    umin: -10.0
    umax: 10.0
```

### 2. Test Cases

Each test case specifies:

- **controller**: Controller configuration to use
- **io_data**: I/O data CSV file, in `data/`
- **inputs_spec**: Specification for each input signal

```yaml
test_cases:
  P_step:
    controller: P
    io_data: P_step.csv
    inputs_spec:
      r: step.csv        # Can be constant or filename
      y: random_1.csv
      uff: 0.0
      uman: 0.0
      utrack: 0.0
      Tx: 1.0
      auto: true
      track: false
```

Input specifications can be either:

- **Constant values**: `0.0`, `1.0`, `true`, `false`
- **CSV filenames** in `data/`: `step.csv`, `random_1.csv`, etc.

## CSV Data Formats

### Base Signal Files

Single column with header `value`:

```csv
value
0.0
0.0
1.0
1.0
...
```

### I/O Data Files

Complete input-output data with all controller inputs and output:

```csv
r,y,uff,uman,utrack,Tx,auto,track,u
0.0,0.497,0.0,0.0,0.0,1.0,true,false,0.003
0.0,-0.138,0.0,0.0,0.0,1.0,true,false,0.009
1.0,0.648,0.0,0.0,0.0,1.0,true,false,1.480
...
```

Columns:

- **r**: Reference (setpoint) signal
- **y**: Measurement signal
- **uff**: Feedforward control signal
- **uman**: Manual mode control signal
- **utrack**: Tracking signal for bumpless transfer
- **Tx**: Execution period (normalized)
- **auto**: Automatic mode flag (true/false)
- **track**: Tracking mode flag (true/false)
- **u**: Control signal output (expected value)

## How the Tests Work

The I/O data tests in each language:

1. Load the test cases from test_cases.yaml (C++ has them written into
   `test_cpp_pid.cpp`)
2. For each test case:
   - Load the complete I/O data from the CSV file
   - Create a controller with the specified configuration
   - Run the controller with the inputs from the CSV
   - Check that the outputs match the expected values (`rtol=1e-10`,
     `atol=1e-12`)

This approach ensures:

- **Repeatability**: Same inputs always produce same outputs
- **Cross-language validation**: All implementations are checked
  against the same data

- **Comprehensive testing**: All controller inputs are tested

The Python version also has closed-loop tests
(`test_python_pid_control.py`), which run the controller with simulated
first-order plants (`simulator.py`) and check the step response.

## Test Cases

Current test cases include:

| Test Case | Controller | Description |
|-----------|------------|-------------|
| P_step | P | P-only with step reference and random measurement |
| PI_step | PI | PI controller with step reference |
| PID_step | PID | Full PID with step reference |
| PID_step_irregular_time | PID | PID with irregular time intervals (adaptive timing) |
| PID_antiwindup_step | PID_saturated | PID with saturation limits (anti-windup) |
| PI_switch_manual | PI | Tests auto/manual mode switching |
| PI_switch_track | PI | Tests tracking mode for bumpless transfer |

## NaN Tests

The behaviour with NaN inputs is not covered by the CSV data, because the
reference doesn't specify it (see [NaN Inputs](../README.md#nan-inputs)
in the main README). Each language has the same unit tests for it:

- A NaN in each input the output depends on (`r`, `y`, `uff`, `Tx`;
  `utrack` in tracking mode; `uman` in manual mode) gives a NaN output,
  for a PID and a P-only controller.
- In manual mode, a NaN measurement doesn't affect the output (`uman`).
- A NaN tracking signal is ignored when tracking is off.
- A NaN measurement persists in later outputs (documents the current
  behaviour; not part of the contract).
- After `reset()`, the controller gives the same outputs as a new one.

The tests are in `test_python_pid.py`, `test_julia_pid.jl` and
`test_cpp_pid.cpp` (tagged `[nan]`).

## Python Tests

Install the Python package and the development dependencies, from the
repository root:

```bash
pip install -e python
pip install -r python/requirements-dev.txt
```

Then run the tests. They can be run from any folder:

```bash
# Run all tests
pytest tests

# Run specific test
pytest "tests/test_python_pid.py::test_pid_controller[P_step]" -v
```

## C++ Tests

### Prerequisites

Download the Catch2 v2.x single-header file into `tests/`:

```bash
cd tests
wget https://github.com/catchorg/Catch2/releases/download/v2.13.10/catch.hpp
```

See [CPP_SETUP.md](CPP_SETUP.md) for more details and for debugging in
VS Code.

### Running C++ Tests

```bash
cd tests
make test
```

Or with verbose output:

```bash
make test-verbose
```

To check that the C++ sources still compile without the C++ standard
library (see [Portability](../cpp/README.md#portability)):

```bash
make check-portable
```

## Julia Tests

From the repository root:

```bash
julia --project=julia -e 'using Pkg; Pkg.test()'
```

This runs [test_julia_pid.jl](test_julia_pid.jl) (through
`julia/test/runtests.jl`), which has the I/O data tests and unit tests
for each function. The first run installs the test dependency
([YAML.jl](https://github.com/JuliaData/YAML.jl)).

## Generating the Test Data

The I/O data is generated by the Python implementation:

```bash
python tests/generate_io_data.py
```

This script:

1. Generates base signal sequences (step.csv, random_1.csv, etc.)
2. Reads test case definitions from test_cases.yaml
3. Loads or generates inputs based on inputs_spec
4. Runs the Python PID controller with the specified inputs
5. Saves complete I/O data CSV files in tests/data/

Only regenerate the data when you add or change test cases. The random
signals come from numpy, whose last digit can differ between machines
(for example Intel and Apple silicon), so regenerating on a different
machine can change committed values by about 1e-16.

## Adding New Test Cases

### 1. Add a new controller (if needed)

```yaml
# In controllers section of test_cases.yaml
PI_fast:
  description: "Faster PI controller"
  kp: 2.0
  ki: 1.0
  kd: 0.0
  umin: -10.0
  umax: 10.0
```

### 2. Add test case

```yaml
# In test_cases section
PI_fast_step:
  controller: PI_fast
  io_data: PI_fast_step.csv
  inputs_spec:
    r: step.csv
    y: random_1.csv
    uff: 0.0
    uman: 0.0
    utrack: 0.0
    Tx: 1.0
    auto: true
    track: false
```

### 3. Generate data and run tests

```bash
python tests/generate_io_data.py
pytest tests
```

The Python and Julia tests pick up new test cases from test_cases.yaml
automatically. For C++, add a matching `TEST_CASE` to
`test_cpp_pid.cpp`.

## Creating Custom Base Signals

To add new base signal sequences, modify `generate_base_signals()` in
`generate_io_data.py`:

```python
def generate_base_signals(data_dir, length=10):
    # ... existing signals ...

    # Add your custom signal
    ramp_values = [float(i) for i in range(length)]
    save_signal_csv(data_dir / "ramp.csv", ramp_values)
```

Then reference it in test_cases.yaml:

```yaml
inputs_spec:
  r: ramp.csv
```

## Reusability

The modular structure enables:

- **Cross-language validation**: The CSV files can be used to test
  implementations in any language (e.g. MATLAB)

- **Implementation testing**: Verify any PID implementation with same data
- **Benchmarking**: Compare performance across implementations
- **Version control**: Track controller configs and expected outputs
