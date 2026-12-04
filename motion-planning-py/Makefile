RUN_NODES := param_server path_planner_2d motion_planner

.PHONY: build run test clean

build:
	python3 -m compileall -q src

run: build
	exec python3 src/launch.py rosbridge_server $(RUN_NODES)

test:
	@python3 tests/run_tests.py $(TESTS)

clean:
	find src tests -name __pycache__ -type d -prune -exec rm -rf {} +
	rm -rf tests/.build
