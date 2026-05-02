import os
import subprocess
import sys
from datetime import datetime

Import("env")


def log_adc(*args, **kwargs):
    project_dir = env.subst("$PROJECT_DIR")
    log_dir = os.path.join(project_dir, "log")
    os.makedirs(log_dir, exist_ok=True)

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(log_dir, f"adc_log_{timestamp}.csv")

    pio = os.path.join(os.path.expanduser("~"), ".platformio", "penv", "Scripts", "pio.exe")
    if not os.path.exists(pio):
        pio = sys.executable
        command = [pio, "-m", "platformio", "device", "monitor", "-b", "115200"]
    else:
        command = [pio, "device", "monitor", "-b", "115200"]

    print(f"Writing ADC log to {log_path}")
    print("Press Ctrl+C to stop logging.")

    with open(log_path, "w", encoding="utf-8", newline="") as output:
        subprocess.run(command, cwd=project_dir, stdout=output, stderr=subprocess.STDOUT)


env.AddCustomTarget(
    name="log_adc",
    dependencies=None,
    actions=[log_adc],
    title="Log ADC CSV",
    description="Capture serial monitor output into ./log/adc_log_YYYYMMDD_HHMMSS.csv",
)
