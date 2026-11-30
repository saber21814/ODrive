"""Launch using a prepared local Python environment when available."""

from importlib.util import find_spec
from pathlib import Path
from shutil import which
import subprocess
import sys


APP_DIR = Path(__file__).resolve().parent


def main():
    app = APP_DIR / "app.py"
    if all(find_spec(module) is not None for module in ("numpy", "scipy", "tkinter")):
        from app import main as run

        return run()
    candidates = [APP_DIR / ".venv" / "Scripts" / "python.exe"]
    conda = which("conda.exe")
    if conda is not None:
        candidates.append(Path(conda).resolve().parent.parent / "python.exe")
    candidates.append(APP_DIR.parents[1] / "仿真" / ".venv" / "Scripts" / "python.exe")
    for python in candidates:
        if python.is_file() and python.resolve() != Path(sys.executable).resolve():
            return subprocess.call([str(python), "-B", str(app), *sys.argv[1:]])
    print("需要带 Tk 的 Python 3.10 或更新版本。请安装 requirements.txt 中的依赖后重新启动。",
          file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
