"""Build tools/lights_preview.cpp with the library's effect code and write a self-contained page
that plays every light scene.

    python tools/make_preview.py [output.html]      (from Libraries/amr_lights)

Needs a C++ compiler: g++, clang++, or "pip install ziglang" (used through python -m ziglang).
"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def compiler():
    for cxx in ("g++", "clang++"):
        if shutil.which(cxx):
            return [cxx]
    return [sys.executable, "-m", "ziglang", "c++"]


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "lights_preview.html")
    with tempfile.TemporaryDirectory() as tmp:
        exe = os.path.join(tmp, "lights_preview.exe")
        sources = [os.path.join(HERE, "lights_preview.cpp")] + [
            os.path.join(ROOT, "src", f) for f in ("lights_model.cpp", "lights_render.cpp")]
        subprocess.run(compiler() + ["-std=c++17", "-O2", "-I", os.path.join(ROOT, "src"), *sources,
                                     "-o", exe], check=True)
        data = subprocess.run([exe], check=True, capture_output=True, text=True).stdout
    with open(os.path.join(HERE, "preview.html"), encoding="utf-8") as f:
        page = f.read().replace("/*DATA*/", data.strip())
    with open(out, "w", encoding="utf-8") as f:
        f.write(page)
    print(f"wrote {out} ({len(page) // 1024} KB)")


if __name__ == "__main__":
    main()
