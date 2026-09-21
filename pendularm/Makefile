CARGO := cargo

.PHONY: build run astar heap map clean test web

build:
	$(CARGO) build --release --locked --offline

run: build
	./target/release/rosbridge_server & broker_pid=$$!; trap 'kill $$broker_pid' EXIT INT TERM; ./target/release/arm_sim_node; node_status=$$?; kill $$broker_pid; exit $$node_status

astar: build
	exec ./target/release/astar_node

heap: build
	exec ./target/release/heap_node

map: build
	./target/release/publish_map

clean:
	$(CARGO) clean

# Not part of the grading ABI; convenience targets for local development.
test:
	$(CARGO) test --release --locked --offline

# Interactive map/service console. Run `make run` in another terminal first,
# then this, then open http://127.0.0.1:8090/.
web: build
	./target/release/web_bridge
