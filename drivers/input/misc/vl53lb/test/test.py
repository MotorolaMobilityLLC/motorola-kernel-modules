import os
import time
import random
import subprocess
import threading
import signal
from datetime import datetime

# ============================================================
# Configuration parameters
# ============================================================

# List of commands to be executed (sequentially first, then randomly)
COMMANDS = [
    ["sudo", "./build/test"],
    ["sudo", "./build/test", "-t", "5"],
    ["sudo", "./build/test", "-t", "6"],
    ["sudo", "./build/test", "-t", "7"],
    ["sudo", "./build/test", "-t", "8"],
    ["sudo", "./build/test", "-t", "9"],
    ["sudo", "./build/test", "-P", "0"],
    ["sudo", "./build/test", "-T"],
    ["sudo", "./build/test", "-T10000,10"],
    ["sudo", "./build/test", "-P", "1"],
    ["sudo", "./build/test", "-D"],
    ["sudo", "./build/test", "-D0"],
    ["sudo", "./build/test", "-P", "2"],
    ["sudo", "./build/test", "-R1,0,0,0,0,0,500"],
    ["sudo", "./build/test", "-R"],
    ["sudo", "./build/test", "-X"],
    ["sudo", "./build/test", "-g", "1"],
    ["sudo", "./build/test", "-g", "0"],
    ["sudo", "./build/test", "-e", "4"]
]

# Minimum runtime (seconds) for random phase before we may interrupt
MIN_RUN_TIME = 1

# Maximum runtime (seconds) for random phase before we may interrupt
MAX_RUN_TIME = 100

# Probability to send SIGINT after MIN_RUN_TIME~MAX_RUN_TIME (0.0–1.0)
TERMINATE_PROBABILITY = 0.5

# Number of random execution loops (0 means infinite)
LOOP_COUNT = 100

# Wait time (seconds) between commands in random phase
WAIT_BETWEEN_COMMANDS = 1

# Log file path
LOG_FILE = "command_execution.log"


# ============================================================
# Logging helper
# ============================================================

def log(message, level="INFO"):
    """
    Log a message with timestamp and level to both console and file.
    Errors are printed in red on the console.
    """
    timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    log_line = f"[{timestamp}] [{level}] {message}\n"

    # Console output
    if level == "ERROR":
        print(f"\033[31m{log_line.strip()}\033[0m")
    else:
        print(log_line.strip())

    # File output
    try:
        with open(LOG_FILE, "a") as f:
            f.write(log_line)
    except Exception as e:
        print(f"Failed to write to log: {e}")


# ============================================================
# Result helpers
# ============================================================

def make_result(return_code, actively_terminated=False, command=None):
    """
    Build a normalized execution result object.

    Fields:
        return_code: process/function return code
        actively_terminated: True if this script actively sent SIGINT/kill
        command: original command list
    """
    return {
        "return_code": return_code,
        "actively_terminated": actively_terminated,
        "command": command
    }


def is_command_error(result):
    """
    Determine whether a command should be counted as an error.

    Rules:
    - return_code == 0: success
    - return_code == 2 and actively_terminated == True: not an error
    - all other non-zero return codes: error
    """
    return_code = result["return_code"]
    actively_terminated = result["actively_terminated"]

    if return_code == 0:
        return False
    if return_code == 2 and actively_terminated:
        return False
    return True


def log_stats(total_commands, error_commands):
    """
    Log current statistics.
    """
    log(f"[STATS] total_commands={total_commands}, error_commands={error_commands}")


# ============================================================
# Child process output reader and auto-input
# ============================================================

def read_stream(stream_in, stream_out, prefix, output_list=None):
    """
    Read lines from child's stdout/stderr, log them,
    and automatically respond to known prompts by writing to stdin.

    Parameters:
        stream_in:   child's stdin (file-like object)
        stream_out:  child's stdout (file-like object)
        prefix:      prefix string for logging (e.g. "STDOUT")
        output_list: optional list to store all output lines
    """
    while True:
        line = stream_out.readline()
        if not line:
            break

        stripped = line.strip()
        output = f"{prefix}: {stripped}"
        log(output)
        if output_list is not None:
            output_list.append(output)

        lower_line = stripped.lower()

        try:
            if "press any key to continue" in lower_line:
                stream_in.write("\n")
                stream_in.flush()
            elif "please input sample_period" in lower_line:
                stream_in.write("100\n")
                stream_in.flush()
        except Exception as e:
            log(f"Failed to write to child stdin: {e}", "WARNING")
            break

    try:
        stream_out.close()
    except Exception:
        pass


# ============================================================
# Random command execution with optional interruption
# ============================================================

def run_random_command():
    """
    Select a command randomly from COMMANDS, execute it,
    and optionally interrupt it with SIGINT after a random runtime.

    Returns:
        dict:
        {
            "return_code": int,
            "actively_terminated": bool,
            "command": list
        }
    """
    command = random.choice(COMMANDS)
    log(f"Selected command: {command}")

    process = None
    try:
        process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            preexec_fn=os.setsid,
            bufsize=1
        )
        log(f"Command started, PID: {process.pid}")

        stdout_output = []
        stdout_thread = threading.Thread(
            target=read_stream,
            args=(process.stdin, process.stdout, "STDOUT", stdout_output),
            daemon=True
        )
        stdout_thread.start()

        run_time = random.uniform(MIN_RUN_TIME, MAX_RUN_TIME)
        log(f"Planned runtime: {run_time:.2f} seconds")

        elapsed = 0.0
        check_interval = 0.5

        while True:
            time.sleep(check_interval)

            if process.poll() is not None:
                break

            if elapsed < run_time:
                elapsed += check_interval
            else:
                if random.random() <= TERMINATE_PROBABILITY:
                    try:
                        pgid = os.getpgid(process.pid)
                        os.killpg(pgid, signal.SIGINT)
                        log("send SIGINT")
                        return_code = process.wait(timeout=5)
                        log(f"Command terminated actively, return code: {return_code}")
                        stdout_thread.join(timeout=1)
                        return make_result(
                            return_code=return_code,
                            actively_terminated=True,
                            command=command
                        )
                    except subprocess.TimeoutExpired:
                        process.kill()
                        log("Command failed to terminate normally, forced kill", "WARNING")
                        stdout_thread.join(timeout=1)
                        return make_result(
                            return_code=1,
                            actively_terminated=True,
                            command=command
                        )

        stdout_thread.join(timeout=1)

        return_code = process.returncode
        if return_code != 0:
            log(f"Command failed: {return_code}", "ERROR")
        else:
            log("Command terminated normally")

        return make_result(
            return_code=return_code,
            actively_terminated=False,
            command=command
        )

    except KeyboardInterrupt:
        log("KeyboardInterrupt received, trying to terminate child process...", "WARNING")
        try:
            if process and process.poll() is None:
                pgid = os.getpgid(process.pid)
                os.killpg(pgid, signal.SIGINT)
                log("send SIGINT")
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    log("Child process did not exit on SIGINT, killing...", "WARNING")
                    process.kill()
        except Exception as e:
            log(f"Error while handling KeyboardInterrupt: {e}", "ERROR")
        return make_result(
            return_code=2,
            actively_terminated=True,
            command=command
        )
    except Exception as e:
        log(f"error: {str(e)}", "ERROR")
        return make_result(
            return_code=3,
            actively_terminated=False,
            command=command
        )
    finally:
        if process and process.stdin:
            try:
                process.stdin.close()
            except Exception:
                pass


# ============================================================
# Sequential command execution (no interruption)
# ============================================================

def run_command_no_interrupt(command):
    """
    Execute a single command and wait until it finishes naturally.
    No random interruption is applied in this function.

    Returns:
        dict:
        {
            "return_code": int,
            "actively_terminated": bool,
            "command": list
        }
    """
    log(f"[SEQUENTIAL] Start command: {command}")
    process = None
    try:
        process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            preexec_fn=os.setsid,
            bufsize=1
        )
        log(f"[SEQUENTIAL] Command started, PID: {process.pid}")

        stdout_output = []
        stdout_thread = threading.Thread(
            target=read_stream,
            args=(process.stdin, process.stdout, "STDOUT", stdout_output),
            daemon=True
        )
        stdout_thread.start()

        return_code = process.wait()
        stdout_thread.join(timeout=1)

        if return_code != 0:
            log(f"[SEQUENTIAL] Command finished with error: {return_code}", "ERROR")
        else:
            log("[SEQUENTIAL] Command finished normally")

        return make_result(
            return_code=return_code,
            actively_terminated=False,
            command=command
        )

    except KeyboardInterrupt:
        log("[SEQUENTIAL] KeyboardInterrupt received, trying to terminate child process...", "WARNING")
        try:
            if process and process.poll() is None:
                pgid = os.getpgid(process.pid)
                os.killpg(pgid, signal.SIGINT)
                log("[SEQUENTIAL] send SIGINT")
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    log("[SEQUENTIAL] Child process did not exit on SIGINT, killing...", "WARNING")
                    process.kill()
        except Exception as e:
            log(f"[SEQUENTIAL] Error while handling KeyboardInterrupt: {e}", "ERROR")
        return make_result(
            return_code=2,
            actively_terminated=True,
            command=command
        )
    except Exception as e:
        log(f"[SEQUENTIAL] error: {str(e)}", "ERROR")
        return make_result(
            return_code=3,
            actively_terminated=False,
            command=command
        )
    finally:
        if process and process.stdin:
            try:
                process.stdin.close()
            except Exception:
                pass


# ============================================================
# Main entry: sequential phase + random phase
# ============================================================

def main():
    """
    Main entry point.

    Phase 1:
        Execute all commands in COMMANDS sequentially, one by one,
        without random interruption.

    Phase 2:
        Execute commands randomly with possible interruption,
        according to MIN_RUN_TIME, MAX_RUN_TIME and TERMINATE_PROBABILITY.
    """
    total_commands = 0
    error_commands = 0

    log("===== Random Command Executor Started =====")
    log(f"Command list: {COMMANDS}")
    loop_info = LOOP_COUNT if LOOP_COUNT > 0 else "infinite"
    log(
        f"Configuration: Runtime [{MIN_RUN_TIME}-{MAX_RUN_TIME}] seconds, "
        f"Termination probability {TERMINATE_PROBABILITY * 100}%, "
        f"Loop count {loop_info}"
    )

    try:
        # ----------------- Phase 1: Sequential execution -----------------
        log("===== Phase 1: Sequential execution (no interruption) =====")
        for idx, cmd in enumerate(COMMANDS, start=1):
            log(f"\n[SEQUENTIAL] >>> Command #{idx}/{len(COMMANDS)}: {cmd}")
            result = run_command_no_interrupt(cmd)
            rc = result["return_code"]

            total_commands += 1
            if is_command_error(result):
                error_commands += 1

            log(f"[SEQUENTIAL] <<< Command finished with return code: {rc}")
            log_stats(total_commands, error_commands)

            if rc < 0:
                log("[SEQUENTIAL] Aborting due to command failure.", "ERROR")
                return

        # ----------------- Phase 2: Random execution ---------------------
        log("===== Phase 2: Random execution with possible interruption =====")
        loop_index = 1
        while True:
            log(f"\n----- Execution round {loop_index} -----")
            result = run_random_command()
            return_code = result["return_code"]

            total_commands += 1
            if is_command_error(result):
                error_commands += 1

            log(f"<<< Random command finished with return code: {return_code}")
            log_stats(total_commands, error_commands)

            if return_code < 0:
                break

            if LOOP_COUNT > 0 and loop_index >= LOOP_COUNT:
                break

            log(f"Waiting {WAIT_BETWEEN_COMMANDS} seconds before next round...")
            time.sleep(WAIT_BETWEEN_COMMANDS)
            loop_index += 1

    except KeyboardInterrupt:
        log("\nProgram interrupted by user", "INFO")
    finally:
        log(f"[FINAL STATS] total_commands={total_commands}, error_commands={error_commands}")
        log("===== Random Command Executor Stopped =====")


if __name__ == "__main__":
    main()