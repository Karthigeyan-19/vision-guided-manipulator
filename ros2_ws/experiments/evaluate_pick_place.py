import argparse
import csv
import math
import os
import random
import re
import signal
import statistics
import subprocess
import threading
import time

from datetime import datetime
from pathlib import Path


# Fixed destination of the cube
PLACE_TARGET = (0.50, 0.15, 0.27)

LOCALIZATION_THRESHOLD_MM = 5.0

PLACEMENT_THRESHOLD_MM = 10.0

MINIMUM_LIFT_MM = 100.0

WORLD_NAME = "manipulation_world"

CUBE_NAME = "pick_cube"


FIELDS = [
    "trial",
    "start_x",
    "start_y",
    "start_z",
    "estimated_x",
    "estimated_y",
    "estimated_z",
    "localization_error_mm",
    "localization_pass",
    "max_observed_z",
    "lift_mm",
    "pose_samples",
    "final_x",
    "final_y",
    "final_z",
    "placement_error_mm",
    "execution_time_s",
    "controller_exit_code",
    "success",
    "status"
]


def run_command(command, timeout=10):

    result = subprocess.run(
        command,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=timeout
    )

    if result.returncode != 0:

        raise RuntimeError(result.stdout)

    return result.stdout


# Obtain the actual cube position from Gazebo
def get_cube_pose():

    output = run_command(
        [
            "gz", "model",
            "-m", CUBE_NAME,
            "--pose"
        ],
        timeout=5
    )

    match = re.search(
        r"Pose[^\n]*:\s*\[([^\]]+)\]",
        output
    )

    if match is None:

        raise RuntimeError(
            f"Unable to read cube pose:\n{output}"
        )

    values = re.findall(
        r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?",
        match.group(1)
    )

    if len(values) != 3:

        raise RuntimeError(
            "Invalid Gazebo position"
        )

    position = tuple(
        float(value) for value in values
    )

    if not all(math.isfinite(v) for v in position):

        raise RuntimeError(
            "Non-finite Gazebo position"
        )

    return position


# Set a randomized initial position
def reset_cube(x, y):

    request = (
        f'name: "{CUBE_NAME}", '
        f'position: {{x: {x}, y: {y}, z: 0.271}}, '
        'orientation: {w: 1}'
    )

    output = run_command(
        [
            "gz", "service",
            "-s", f"/world/{WORLD_NAME}/set_pose",
            "--reqtype", "gz.msgs.Pose",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000",
            "--req", request
        ]
    )

    if not re.search(
        r"data:\s*true",
        output,
        re.IGNORECASE
    ):

        raise RuntimeError(
            f"Cube reset failed:\n{output}"
        )

    # Allow the object to settle
    time.sleep(2.0)


# Euclidean distance in millimetres
def distance_mm(a, b):

    return 1000.0 * math.dist(a, b)


# Independently record object height during execution
def monitor_cube(stop_event, samples):

    while not stop_event.is_set():

        try:

            position = get_cube_pose()

            samples.append(position)

        except Exception:

            # A missed observation should not stop
            # the controller.
            pass

        stop_event.wait(0.75)


def stop_controller(process):

    if process.poll() is not None:

        return

    try:

        os.killpg(
            process.pid,
            signal.SIGINT
        )

        process.wait(timeout=5)

    except subprocess.TimeoutExpired:

        os.killpg(
            process.pid,
            signal.SIGKILL
        )

        process.wait()

    except ProcessLookupError:

        pass


# Execute vision-guided manipulation
def run_controller(log_file):

    command = [
        "ros2", "run",
        "manipulator_control",
        "pick_place",
        "--ros-args",
        "-p", "use_sim_time:=true",
        "-p", "vision_guided:=true"
    ]

    samples = []

    stop_event = threading.Event()

    timed_out = False

    with open(log_file, "w") as log:

        start_time = time.monotonic()

        process = subprocess.Popen(
            command,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True
        )

        monitor = threading.Thread(
            target=monitor_cube,
            args=(stop_event, samples),
            daemon=True
        )

        monitor.start()

        try:

            process.wait(timeout=240)

        except subprocess.TimeoutExpired:

            timed_out = True

            stop_controller(process)

        except KeyboardInterrupt:

            stop_controller(process)

            raise

        finally:

            execution_time = (
                time.monotonic() - start_time
            )

            stop_event.set()

            monitor.join(timeout=7)

    return (
        process.returncode,
        execution_time,
        samples,
        timed_out
    )


# Extract perception estimate from controller logs
def read_detected_position(log_file):

    text = log_file.read_text(
        errors="replace"
    )

    number = r"([-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?)"

    pattern = (
        r"Detected cube centre:\s*"
        r"X=" + number +
        r"\s+Y=" + number +
        r"\s+Z=" + number
    )

    match = re.search(pattern, text)

    if match is None:

        return None

    return tuple(
        float(value)
        for value in match.groups()
    )


# Perform one complete test
def evaluate_trial(trial, rng, results_dir):

    row = {
        "trial": trial,
        "success": 0
    }

    # Conservative randomized working region
    x = round(
        rng.uniform(0.43, 0.57),
        3
    )

    y = round(
        rng.uniform(-0.21, -0.09),
        3
    )

    print(
        f"\nTrial {trial}: "
        f"Starting position ({x}, {y})",
        flush=True
    )

    log_file = (
        results_dir /
        f"trial_{trial:02d}.log"
    )

    try:

        reset_cube(x, y)

        initial = get_cube_pose()

        row.update({
            "start_x": initial[0],
            "start_y": initial[1],
            "start_z": initial[2]
        })

        if (
            abs(initial[0] - x) > 0.005
            or abs(initial[1] - y) > 0.005
            or abs(initial[2] - 0.27) > 0.005
        ):

            raise RuntimeError(
                "Cube did not settle at expected location"
            )

        # Run the actual vision-guided controller
        (
            exit_code,
            duration,
            samples,
            timed_out
        ) = run_controller(log_file)

        row["execution_time_s"] = duration

        row["controller_exit_code"] = exit_code

        row["pose_samples"] = len(samples)

        # Read the perception estimate used by controller
        estimate = read_detected_position(log_file)

        if estimate is not None:

            localization_error = distance_mm(
                estimate,
                initial
            )

            row.update({
                "estimated_x": estimate[0],
                "estimated_y": estimate[1],
                "estimated_z": estimate[2],
                "localization_error_mm":
                    localization_error,
                "localization_pass":
                    int(
                        localization_error <=
                        LOCALIZATION_THRESHOLD_MM
                    )
            })

        # Confirm whether the cube was actually lifted
        peak_height = max(
            [initial[2]] +
            [pose[2] for pose in samples]
        )

        lift_mm = (
            peak_height - initial[2]
        ) * 1000.0

        row["max_observed_z"] = peak_height

        row["lift_mm"] = lift_mm

        # Allow the placed cube to settle
        time.sleep(2.0)

        final = get_cube_pose()

        placement_error = distance_mm(
            final,
            PLACE_TARGET
        )

        row.update({
            "final_x": final[0],
            "final_y": final[1],
            "final_z": final[2],
            "placement_error_mm": placement_error
        })

        success = (
            exit_code == 0
            and not timed_out
            and estimate is not None
            and lift_mm >= MINIMUM_LIFT_MM
            and placement_error <=
                PLACEMENT_THRESHOLD_MM
        )

        row["success"] = int(success)

        if timed_out:

            row["status"] = "CONTROLLER_TIMEOUT"

        elif exit_code != 0:

            row["status"] = "CONTROLLER_FAILED"

        elif estimate is None:

            row["status"] = "NO_VISION_ESTIMATE"

        elif lift_mm < MINIMUM_LIFT_MM:

            row["status"] = "LIFT_NOT_VERIFIED"

        elif placement_error > PLACEMENT_THRESHOLD_MM:

            row["status"] = "PLACEMENT_FAILED"

        else:

            row["status"] = "SUCCESS"

        print(
            f"Localization error: "
            f"{row.get('localization_error_mm', 'N/A')}"
        )

        print(
            f"Observed lift: {lift_mm:.2f} mm"
        )

        print(
            f"Placement error: "
            f"{placement_error:.3f} mm"
        )

        print(
            f"Execution time: {duration:.2f} s"
        )

        print(
            f"Result: {row['status']}"
        )

    except Exception as error:

        row["status"] = str(error)

        print(
            f"Evaluation error: {error}"
        )

    return row


def print_summary(rows):

    successful = sum(
        int(row["success"])
        for row in rows
    )

    attempted = len(rows)

    if attempted == 0:

        return

    print("\n" + "=" * 50)

    print("EVALUATION SUMMARY")

    print("=" * 50)

    print(f"Attempted trials: {attempted}")

    print(f"Successful trials: {successful}")

    print(
        f"Success rate: "
        f"{100.0 * successful / attempted:.2f}%"
    )

    metrics = [
        (
            "localization_error_mm",
            "Localization error",
            "mm"
        ),

        (
            "placement_error_mm",
            "Placement error",
            "mm"
        ),

        (
            "execution_time_s",
            "Execution time",
            "s"
        )
    ]

    for key, label, unit in metrics:

        values = [
            float(row[key])
            for row in rows
            if key in row
        ]

        if not values:

            continue

        mean = statistics.mean(values)

        rmse = math.sqrt(
            statistics.mean(
                value ** 2 for value in values
            )
        )

        print(f"\n{label}:")

        print(f"  Samples: {len(values)}")

        print(f"  Mean: {mean:.3f} {unit}")

        if len(values) > 1:

            print(
                f"  Std. deviation: "
                f"{statistics.stdev(values):.3f} {unit}"
            )

        print(
            f"  Maximum: {max(values):.3f} {unit}"
        )

        if key != "execution_time_s":

            print(f"  RMSE: {rmse:.3f} {unit}")


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--trials",
        type=int,
        default=10
    )

    parser.add_argument(
        "--seed",
        type=int,
        default=42
    )

    args = parser.parse_args()

    if args.trials < 1:

        parser.error("--trials must be positive")

    rng = random.Random(args.seed)

    timestamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S"
    )

    results_dir = (
        Path(__file__).resolve().parent /
        "results" /
        f"run_{timestamp}_seed{args.seed}"
    )

    results_dir.mkdir(
        parents=True,
        exist_ok=True
    )

    csv_path = (
        results_dir /
        "evaluation.csv"
    )

    rows = []

    print("Starting randomized evaluation")

    print(f"Requested trials: {args.trials}")

    print(f"Random seed: {args.seed}")

    print(f"Results directory: {results_dir}")

    with open(csv_path, "w", newline="") as file:

        writer = csv.DictWriter(
            file,
            fieldnames=FIELDS
        )

        writer.writeheader()

        file.flush()

        for trial in range(1, args.trials + 1):

            row = evaluate_trial(
                trial,
                rng,
                results_dir
            )

            rows.append(row)

            writer.writerow(row)

            file.flush()

            # Stop on failure because the robot may
            # still be holding the cube or be near
            # the workbench.
            if not row["success"]:

                print(
                    "\nStopping evaluation after failure."
                )

                print(
                    "Inspect the robot and reset the "
                    "simulation before continuing."
                )

                break

    print_summary(rows)

    print(
        f"\nResults saved to: {csv_path}"
    )


if __name__ == "__main__":

    main()
