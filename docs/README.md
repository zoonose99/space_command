# Documentation

From the project root, configure and build the optional CMake documentation target:

```powershell
cmake -S . -B build -DSPACE_COMMAND_BUILD_DOCS=ON
cmake --build build --target space_command_docs
```

Generated HTML and XML are written under `docs/generated`.
