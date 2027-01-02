## Summary

<!-- Briefly describe what this PR changes and why. -->

Fixes #<!-- issue number, or remove if N/A -->

## Scope

- [ ] Velox 2D (`src/physics/`)
- [ ] Velox 3D (`src/physics3d/`)
- [ ] Public API / ABI (`include/velox/`, `src/api/`)
- [ ] Visualizer (`visualizer/`)
- [ ] Build / CMake / CI (`CMakeLists.txt`, `src/CMakeLists.txt`, `.github/`)
- [ ] Documentation (`README.md`, `docs/`)

## Testing

- [ ] Built cleanly in `Release` mode (specify OS/compiler/arch below)
- [ ] Ran `ctest --test-dir build -C Release --output-on-failure`
- [ ] Added or updated unit/scene tests for behavior changes

**Test environment:**
- OS / Arch:
- Compiler:
- `VELOX_SIMD`: ON / OFF

## Checklist

- [ ] PR is focused on a single logical change with no unrelated formatting churn
- [ ] No new unnecessary heap allocations inside physics solver hot paths (if applicable)
- [ ] `docs/api_reference.md` updated for any public API changes (if applicable)
