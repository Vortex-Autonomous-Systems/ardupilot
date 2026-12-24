# AP_FLAKE8_CLEAN
"""The EKF parameters that each companion flight must have.

The harness reads the parameters one time at the start of each flight, so that
the record shows the EKF of the run. The harness does not set them: the values
are the defaults of the build.

The module uses no ROS, so that ci/flight_report.py --self-test can test it.
"""

EXPECTED = {"AHRS_EKF_TYPE": 3, "EK2_ENABLE": 0, "EK3_ENABLE": 1}


def ekf_problems(values):
    """One text for each EKF parameter that is absent or that does not have the expected value.

    values: name -> value. Empty list: each value is correct."""
    problems = []
    for name, wanted in EXPECTED.items():
        value = values.get(name)
        if value is None:
            problems.append(f"{name} has no value, expected {wanted}")
        elif value != wanted:
            problems.append(f"{name} is {value:g}, expected {wanted}")
    return problems


def ekf_line(values):
    """The line for the log of the flight."""
    return "EKF: " + ", ".join(f"{name} {value:g}" for name, value in values.items())
