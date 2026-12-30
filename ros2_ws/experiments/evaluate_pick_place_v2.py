import argparse
import csv
import random
import re
import time

from datetime import datetime
from pathlib import Path

# Reuse our original evaluation functions
import evaluate_pick_place as baseline


FIELDS = baseline.FIELDS + [
    "setup_attempts",
    "setup_status",
    "controller_attempted",
    "setup_detail"
]


def reset_cube_verified(x, y, setup_log):

    messages = []

    for attempt in range(1, 4):

        print(
            f"  Reset attempt {attempt}/3",
            flush=True
        )

        request = (
            f'name: "{baseline.CUBE_NAME}", '
            f'position: {{x: {x}, y: {y}, z: 0.271}}, '
            'orientation: {w: 1}'
        )

        acknowledged = False

        try:

            output = baseline.run_command(
                [
                    "gz", "service",

                    "-s",
                    f"/world/{baseline.WORLD_NAME}/set_pose",

                    "--reqtype",
                    "gz.msgs.Pose",

                    "--reptype",
                    "gz.msgs.Boolean",

                    "--timeout",
                    "10000",

                    "--req",
                    request
                ],
                timeout=15
            )

            acknowledged = bool(
                re.search(
                    r"data:\s*true",
                    output,
                    re.IGNORECASE
                )
            )

            messages.append(
                f"Attempt {attempt}: {output.strip()}"
            )

        except Exception as error:

            messages.append(
                f"Attempt {attempt}: "
                f"Service error: {error}"
            )

        # Allow the cube to settle
        time.sleep(2.0)

        # Always verify the actual position,
        # even when the service response timed out.
        try:

            position = baseline.get_cube_pose()

            verified = (
                abs(position[0] - x) <= 0.005
                and abs(position[1] - y) <= 0.005
                and abs(position[2] - 0.27) <= 0.005
            )

            messages.append(
                f"Actual position: {position}, "
                f"Verified: {verified}"
            )

            if verified:

                status = (
                    "ACK_AND_POSE_VERIFIED"
                    if acknowledged
                    else "POSE_VERIFIED_WITHOUT_ACK"
                )

                setup_log.write_text(
                    "\n".join(messages)
                )

                return (
                    position,
                    attempt,
                    status,
                    messages[-1]
                )

        except Exception as error:

            messages.append(
                f"Pose verification error: {error}"
            )

        setup_log.write_text(
            "\n".join(messages)
        )

        if attempt < 3:

            print(
                "  Setup not verified. Retrying...",
                flush=True
            )

            time.sleep(2.0)

    return (
        None,
        3,
        "SETUP_FAILED",
        messages[-1]
    )


def evaluate_trial(trial, rng, results_dir):

    row = {
        "trial": trial,
        "success": 0,
        "controller_attempted": 0
    }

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

    controller_log = (
        results_dir /
        f"trial_{trial:02d}.log"
    )

    setup_log = (
        results_dir /
        f"trial_{trial:02d}_setup.log"
    )

    # PHASE 1: Prepare and verify the object
    (
        initial,
        attempts,
        setup_status,
        detail
    ) = reset_cube_verified(
        x,
        y,
        setup_log
    )

    row.update({
        "setup_attempts": attempts,
        "setup_status": setup_status,
        "setup_detail": detail
    })

    if initial is None:

        row["status"] = "SETUP_FAILED"

        print(
            "  Gazebo setup could not be verified."
        )

        return row

    row.update({
        "start_x": initial[0],
        "start_y": initial[1],
        "start_z": initial[2]
    })

    print("  Initial object position verified")

    try:

        # PHASE 2: Execute vision-guided control
        row["controller_attempted"] = 1

        print(
            "  Executing vision-guided pick and place...",
            flush=True
        )

        (
            exit_code,
            duration,
            samples,
            timed_out
        ) = baseline.run_controller(
            controller_log
        )

        row.update({
            "execution_time_s": duration,
            "controller_exit_code": exit_code,
            "pose_samples": len(samples)
        })

        # PHASE 3: Evaluate localization
        estimate = baseline.read_detected_position(
            controller_log
        )

        if estimate is not None:

            localization_error = baseline.distance_mm(
                estimate,
                initial
            )

            row.update({
                "estimated_x": estimate[0],
                "estimated_y": estimate[1],
                "estimated_z": estimate[2],

                "localization_error_mm":
                    localization_error,

                "localization_pass": int(
                    localization_error <=
                    baseline.LOCALIZATION_THRESHOLD_MM
                )
            })

        # PHASE 4: Verify actual lift
        peak_height = max(
            [initial[2]] +
            [pose[2] for pose in samples]
        )

        lift_mm = (
            peak_height - initial[2]
        ) * 1000.0

        row["max_observed_z"] = peak_height

        row["lift_mm"] = lift_mm

        # PHASE 5: Verify final placement
        time.sleep(2.0)

        final = baseline.get_cube_pose()

        placement_error = baseline.distance_mm(
            final,
            baseline.PLACE_TARGET
        )

        row.update({
            "final_x": final[0],
            "final_y": final[1],
            "final_z": final[2],
            "placement_error_mm": placement_error
        })

        # PHASE 6: Classify trial result
        if timed_out:

            status = "CONTROLLER_TIMEOUT"

        elif exit_code != 0:

            status = "CONTROLLER_FAILED"

        elif estimate is None:

            status = "NO_VISION_ESTIMATE"

        elif lift_mm < baseline.MINIMUM_LIFT_MM:

            status = "LIFT_NOT_VERIFIED"

        elif placement_error > baseline.PLACEMENT_THRESHOLD_MM:

            status = "PLACEMENT_FAILED"

        else:

            status = "SUCCESS"

        row["status"] = status

        row["success"] = int(
            status == "SUCCESS"
        )

        if estimate is not None:

            print(
                f"  Localization error: "
                f"{localization_error:.3f} mm"
            )

        print(
            f"  Observed lift: {lift_mm:.3f} mm"
        )

        print(
            f"  Placement error: "
            f"{placement_error:.3f} mm"
        )

        print(
            f"  Execution time: {duration:.3f} s"
        )

        print(
            f"  Result: {status}"
        )

    except Exception as error:

        row["status"] = "EVALUATION_ERROR"

        row["setup_detail"] = str(error)

        print(
            f"  Evaluation error: {error}"
        )

    return row


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--trials",
        type=int,
        default=30
    )

    parser.add_argument(
        "--seed",
        type=int,
        default=43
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
        f"run_v2_{timestamp}_seed{args.seed}"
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

    print("ROBUST MANIPULATOR EVALUATION")

    print(f"Requested trials: {args.trials}")

    print(f"Random seed: {args.seed}")

    print(f"Results: {results_dir}")

    with open(
        csv_path,
        "w",
        newline=""
    ) as file:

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

            if not row["success"]:

                print(
                    "\nEvaluation stopped after an "
                    "unsuccessful or unverified trial."
                )

                print(
                    "Inspect and reset the simulation "
                    "before continuing."
                )

                break

    baseline.print_summary(rows)

    setup_failures = sum(
        row["setup_status"] == "SETUP_FAILED"
        for row in rows
    )

    controller_attempts = sum(
        row["controller_attempted"]
        for row in rows
    )

    successes = sum(
        row["success"]
        for row in rows
    )

    print("\nADDITIONAL STATISTICS")

    print(
        f"Setup failures: {setup_failures}"
    )

    print(
        f"Controller attempts: {controller_attempts}"
    )

    if controller_attempts:

        print(
            f"Success per controller attempt: "
            f"{100.0 * successes / controller_attempts:.2f}%"
        )

    print(f"\nResults saved to: {csv_path}")


if __name__ == "__main__":

    main()
