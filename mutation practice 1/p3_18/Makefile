RUN_NODES := param_server robot_state_publisher robot_world_state_publisher
DEMO_NODES := $(RUN_NODES) joint_state_publisher finite_state_machine

.PHONY: build run demo test clean

build:
	python3 -m compileall -q src

run: build
	exec python3 src/launch.py rosbridge_server $(RUN_NODES)

demo: build
	exec python3 src/launch.py rosbridge_server $(DEMO_NODES)

test:
	@python3 tests/run_tests.py $(TESTS)

clean:
	find src tests -name __pycache__ -type d -prune -exec rm -rf {} +
	rm -rf tests/.build
