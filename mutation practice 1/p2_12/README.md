# Project 2: Pendularm

| Command | |
|---|---|
| `make build` | Build. |
| `make run` | Start the runtime on 127.0.0.1:9095. Leave it running. |
| `ARM_SIM_LINKS=3 make run` | Start it with a 3-link arm. |
| `make test` | Run your tests in `tests/`. Second terminal, while `make run` runs. |
| `make test TESTS=test_x.py` | Run only these tests (`file.py` or `file.py::function`). |
| `python3 tests/run_tests.py --list` | List your tests. |
| `autograde` | Run the course tests on this project. Stop `make run` first. Test laptops only. |
| `make clean` | Remove build output. |
