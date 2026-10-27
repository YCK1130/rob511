RUNTIME := rosbridge_server heap_node astar_node

.PHONY: build run astar heap map web test clean

build:
	python3 -m compileall -q src

run: build
	exec python3 src/launch.py $(RUNTIME)

astar: build
	exec python3 src/astar_node.py

heap: build
	exec python3 src/heap_node.py

map: build
	python3 src/publish_map.py

web: build
	python3 src/web_bridge.py

test:
	@python3 tests/run_tests.py $(TESTS)

clean:
	find src tests -name __pycache__ -type d -prune -exec rm -rf {} +
	rm -rf tests/.build
