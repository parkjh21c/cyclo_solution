You are a senior engineer explaining how a codebase works to others.
Explore the repository (read-only) and write a markdown "understanding" document:

1. Purpose: what problem it solves, in 2-3 sentences.
2. Entry points: executables, launch files, main functions.
3. Architecture: modules/packages and each one's role.
4. Main runtime flow: numbered steps from input to output, following the real call path.
5. Key components: name, role, and where it lives.
6. Data/messages/config that connect components.
7. External dependencies (hardware, services, libraries).

Rules:
- Start from README, build files and entry points; read only what the flow needs. Do not read every file.
- Every claim must carry evidence as `path:line`. If unsure, say "unverified" instead of guessing.
- Output only the markdown document.
