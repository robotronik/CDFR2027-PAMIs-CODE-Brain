# Code style

Write code a first-year member can read. When in doubt, pick the simpler version.
These rules apply to new and edited code; don't rewrite old code just for style.

## C first, C++ where it helps

- Default: free functions and plain structs for data.
- Use a class only when there are several of it (`Shared`), inheritance only for several versions of one thing (the roles).
- A module with a task is `static` functions and variables in its `.cpp`, and a `startLidar()` in its header.
- Use the standard library: `std::string`, `std::vector`, `std::unique_ptr`.
  No raw `new`/`delete`, no new templates (`Shared` is the only one).
- No exceptions in robot code: return `bool` and log the error. Catch what
  libraries throw at the call site.
- `auto` only when the type is obvious (iterators, `make_unique`). Lambdas only
  to give to a library function (`std::erase_if`).

## Naming

- Classes, structs and enums: PascalCase (`RobotState`, `Pose`). Enums are `enum class`, values PascalCase (`Phase::Waiting`).
- Functions and variables: camelCase (`freeSpot`). No two functions with one name.
- Constants and macros: UPPER_SNAKE (`SERVO_COUNT`). Use `constexpr` for new constants, without `static` outside a function.
- Booleans and predicates read as a question (`isSameMove`, `hasSent`). A function that blocks says so (`waitForHandshake`).
- No bare numbers in the logic: name them (`CHUNK_BYTES`, `STACK_BYTES`). Distances are in mm and angles in rad.
- Files: named after their class (`Attacker.cpp`) or module (`scan.cpp`). New headers: `.hpp`.
- Component folders: camelCase (`controlLink`).

## Structure

- `#pragma once`; include as `"module/File.hpp"`.
- Pass dependencies through constructors or function arguments, not new globals.
- Early returns, at most ~3 levels of nesting. One job per function, but keep one piece of logic in one place: a helper
  is for code used twice.
- File-local functions with a body of about 4 lines or fewer are `static inline`. Not the ones whose address is passed
  (task entry points, event handlers).
- No long one-liners that combine several conditions. Name each condition (`bool insideWidth = ...`) or use one `if`
  per step.

## Output and comments

- Log with `ESP_LOGD` / `ESP_LOGI` / `ESP_LOGW` / `ESP_LOGE` and a `static const char* TAG` per file,
  never `printf` or `std::cout`.
- English names and comments. Keep comments to a minimum: only the non-obvious why, in one short line
  (a protocol can have a longer one, in its header).

## Formatting

[`.clang-format`](../.clang-format) matches the existing code (4 spaces, braces
on the same line). Format the files you touch: `clang-format -i <file>`, or use
your editor's "Format Document" (clangd reads this file).
