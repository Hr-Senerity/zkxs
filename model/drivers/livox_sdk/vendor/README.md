# Livox-SDK2

Unmodified [upstream source archive](https://codeload.github.com/Livox-SDK/Livox-SDK2/tar.gz/c0796f04c143143899c87a773d9f6b7136453c0b) at commit `c0796f04c143143899c87a773d9f6b7136453c0b`. The offline CMake build verifies SHA-256, installs the included license and builds only the private static target.

`../cmake/aether-session.patch` adds socket selection and packet admission hooks for this component. It also orders thread shutdown before descriptor reuse, clears pending commands and device configuration on reconnect, and cleans up failed initialization. Recheck the patch and rerun the lifecycle and device selection tests before changing the archive.

The FastCRC table lookup reads the actual table element type. This avoids unaligned 64-bit reads of 32-bit entries on LP64 Linux systems including ARM64.
