CARGO := cargo

.PHONY: build run clean test

build:
	$(CARGO) build --release --locked --offline

run: build
	./target/release/rosbridge_server & broker_pid=$$!; trap 'kill $$broker_pid' EXIT INT TERM; ./target/release/arm_sim_node; node_status=$$?; kill $$broker_pid; exit $$node_status

clean:
	$(CARGO) clean

# Not part of the grading ABI; convenience targets for local development.
test:
	$(CARGO) test --release --locked --offline

