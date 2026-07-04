# Contributing

Thanks for considering a contribution!

## Workflow

1. Fork the repo and create a topic branch off `main`.
2. Keep commits focused; one logical change per commit.
3. Add or update tests for anything you change — in particular:
   - loader changes must be covered in `kontrolem_controllers_base/test/`,
   - control-law changes must keep the **numerical-equivalence tests**
     against the Python parent green (regenerate
     `test/artifacts/` with `scripts/generate_test_artifacts.py` and commit
     the result together with the code),
   - `update()` must stay allocation-free (`test_rt_allocation` enforces it).
4. `colcon build && colcon test` on ROS 2 Humble must pass (CI runs both).
5. Open a PR against `main` with a short description of the why.

## Ground rules

- **No controller synthesis in this repo** — it belongs in the Python
  parent ([kontrolem](https://github.com/rahgirrafi/kontrolem)).
- The export contract (`docs/export_contract.md`) is authoritative; changes
  to it must go through the parent repo's exporter first.
- Realtime discipline in `update()`: no allocation, no locks, no blocking.
