#!/bin/bash
# Build script for gap_potential_cpp package

set -e  # Exit on error

echo "=========================================="
echo "Building Gap Potential C++ Package"
echo "=========================================="

# Check if we're in the right directory
if [ ! -f "setup.py" ]; then
    echo "Error: setup.py not found. Please run this script from the gap_potential_cpp directory."
    exit 1
fi

# Clean previous builds
echo ""
echo "Cleaning previous builds..."
rm -rf build/
rm -rf dist/
rm -rf *.egg-info
rm -f *.so
rm -f *.pyd
echo "✓ Clean complete"

# Check for pybind11
echo ""
echo "Checking for pybind11..."
python3 -c "import pybind11" 2>/dev/null
if [ $? -ne 0 ]; then
    echo "pybind11 not found. Installing..."
    pip install pybind11
fi
echo "✓ pybind11 available"

# Build the extension
echo ""
echo "Building C++ extension..."
python3 setup.py build_ext --inplace
echo "✓ Build complete"

# Verify the build
echo ""
echo "Verifying build..."
if [ -f gap_potential_cpp*.so ] || [ -f gap_potential_cpp*.pyd ]; then
    echo "✓ Shared library created successfully"
    ls -lh gap_potential_cpp*.so gap_potential_cpp*.pyd 2>/dev/null | head -1
else
    echo "✗ Build failed - shared library not found"
    exit 1
fi

# Test import
echo ""
echo "Testing import..."
python3 -c "import gap_potential_cpp; print('✓ Module imports successfully')"

echo ""
echo "=========================================="
echo "Build completed successfully!"
echo "=========================================="
echo ""
echo "To test the module, run:"
echo "  python3 example_usage.py"
echo ""
echo "To install system-wide, run:"
echo "  pip install ."
echo ""
