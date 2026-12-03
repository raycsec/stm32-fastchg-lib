# Contributing

Thanks for improving `stm32-fastchg-lib`.

## Before opening a pull request

1. `make test` must pass (host simulation: core/PD, vendors/DPDM, multiport/STM32 port).
2. `make asan` must pass with no ASan/UBSan reports.
3. Keep the strict C99 warning set clean: `-Wall -Wextra -Wpedantic -Werror -Wshadow -Wundef -Wstrict-prototypes`.
4. New protocol or port behaviour needs a regression test in `tests/`.
5. Vendor keys must never be committed: use runtime key hand-off only.

## Style

- C99 only, no VLAs, no heap allocation.
- No mutable global state: all state lives in the caller-owned structs.
- Keep public API changes documented in `CHANGELOG.md`.
