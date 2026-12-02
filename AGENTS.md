# WorldForge

## Comment rules

- Write concise English comments; prefer names and code structure that express intent.
- Explain only reasons, assumptions, invariants, units, coordinate conventions, or known limits that the code does not make clear. Do not restate the code line by line.
- Use single-line `//` comments for brief explanations. Units, data layout, and special field values may be documented inline.
- Document public interfaces only where callers need to know a contract, such as input order, lifetime, errors, or unsupported cases.
- Do not add decorative separators, file tours, change logs, or uninformative namespace-closing comments.
- Update or remove stale comments when changing logic. Document intentional shortcuts as `shortcut: <limit>, <when to improve>`.
- Follow `.clang-format`; preserve meaning and necessary line breaks instead of rewriting comments for layout.
