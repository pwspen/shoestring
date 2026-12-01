# tests

Unit tests for the `robot` package. The layout mirrors `src/robot/`:
`foo.py` there is tested by `foo_test.py` in the matching folder here.

- Never put tests next to the code in `src/`.
- Every folder needs an `__init__.py` so discovery finds it.
- Run all from the repo root: `uv run python -m unittest discover -s tests -p '*_test.py'`,
  or one with e.g. `uv run python -m unittest tests.control.limiter_test`.
