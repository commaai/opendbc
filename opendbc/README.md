# opendbc

opendbc is a Python API for your car.

Control the gas, brake, steering, and more. Read the speed, steering angle, and more.

## Implementation Notes

### 1. Review the existing source files, specifically the opendbc/car/ford/fordcan.py and opendbc/car/ford/tests/print_platform_codes.py files to understand the current implementation and identify areas that need improvement.

### 2. Create a reproducible emulated validation harness for the F-150/TRON path, including CAN message generation/replay tests and safety-test coverage where possible.

## Quick start

```bash
git clone https://github.com/commaai/opendbc.git
cd opendbc
