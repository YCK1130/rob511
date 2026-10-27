RUNTIME := rosbridge_server ik_node ik_action_node ik_trial_node arm_sim_node

.PHONY: build run test clean

build:
	python3 -m compileall -q src

run: build
	exec python3 src/launch.py $(RUNTIME)

test:
	@python3 tests/run_tests.py $(TESTS)

clean:
	find src tests -name __pycache__ -type d -prune -exec rm -rf {} +
	rm -rf tests/.build
