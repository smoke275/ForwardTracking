from setuptools import setup, Extension
from pybind11.setup_helpers import Pybind11Extension, build_ext
import sys

# Define the extension module
ext_modules = [
    Pybind11Extension(
        "reachability_cpp",
        ["bindings.cpp", "reachability_core.cpp"],
        include_dirs=["./"],
        cxx_std=17,
        extra_compile_args=[
            "-O3",  # Maximum optimization
            "-march=native",  # Use CPU-specific optimizations
            "-ffast-math",  # Fast math operations
        ] if sys.platform != "win32" else ["/O2"],
    ),
]

setup(
    name="reachability_cpp",
    version="0.1.0",
    author="Your Name",
    description="Fast C++ implementation of forward reachability computation",
    ext_modules=ext_modules,
    cmdclass={"build_ext": build_ext},
    zip_safe=False,
    python_requires=">=3.7",
)
