"""Build and run the Windows x64 register fixtures without connecting to a board."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    project = Path(__file__).resolve().parents[1]
    cc = shutil.which(os.environ.get("CC", "gcc"))
    if os.name != "nt" or cc is None:
        raise SystemExit("These optional fixtures use Windows x64 and MinGW-w64 GCC.")
    common = [cc, "-std=gnu11", "-O2", "-DAURON_KIT_FULL", "-DAURON_KIT_SCORE=1",
              "-DDXL_POLLING=0", "-DKIT_RPM_STEPS=1600u", "-Iinclude", "-Isrc"]
    with tempfile.TemporaryDirectory(prefix="auron-host-") as build:
        for name, lcd_i2c, sources in (
            # This fixture includes wiper.c and observes LCD glyphs and GPIO writes in RAM.
            ("kit_regression", 0, ["src/oled.c", "src/dxl_manual.c", "src/dxl_uart.c"]),
            ("restart_test", 1, ["src/wiper.c", "src/oled.c"]),
        ):
            output = Path(build)/f"{name}.exe"
            args = [*common, f"-DKIT_LCD_I2C={lcd_i2c}", f"tests/{name}.c",
                    *sources, "-o", str(output)]
            subprocess.run(args, cwd=project, check=True)
            subprocess.run([str(output)], cwd=project, check=True, timeout=30)


if __name__ == "__main__":
    main()
