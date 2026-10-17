CARGO := cargo
RUN_NODES := param_server robot_state_publisher robot_world_state_publisher
DEMO_NODES := $(RUN_NODES) joint_state_publisher finite_state_machine

.PHONY: build run demo launch clean test viewer

build:
	$(CARGO) build --release --locked --offline

run: build
	@$(MAKE) --no-print-directory launch NODES="$(RUN_NODES)"

demo: build
	@$(MAKE) --no-print-directory launch NODES="$(DEMO_NODES)"

launch:
	./target/release/rosbridge_server & pids=$$!; \
	for node in $(NODES); do ./target/release/$$node & pids="$$pids $$!"; done; \
	trap 'kill $$pids 2>/dev/null' EXIT INT TERM; \
	wait

clean:
	$(CARGO) clean

test:
	$(CARGO) test --release --locked --offline

viewer:
	$(CARGO) run --release --locked --offline --manifest-path viewer/bridge/Cargo.toml
