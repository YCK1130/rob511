CARGO := cargo
RUN_NODES := param_server robot_state_publisher robot_world_state_publisher
MBOT_NODES := $(RUN_NODES) mbot_bridge_client
VIEWER := viewer/bridge/target/release/urdf-viewer-bridge

.PHONY: build run mbot launch clean test viewer viewer-build

build:
	$(CARGO) build --release --locked --offline

run: build
	@$(MAKE) --no-print-directory launch NODES="$(RUN_NODES)"

mbot: build
	@$(MAKE) --no-print-directory launch NODES="$(MBOT_NODES)"

launch:
	./target/release/rosbridge_server & pids=$$!; \
	for node in $(NODES); do ./target/release/$$node & pids="$$pids $$!"; done; \
	trap 'kill $$pids 2>/dev/null' EXIT INT TERM; \
	wait

clean:
	$(CARGO) clean
	$(CARGO) clean --manifest-path viewer/bridge/Cargo.toml

test:
	$(CARGO) test --release --locked --offline

viewer-build:
	$(CARGO) build --release --locked --manifest-path viewer/bridge/Cargo.toml

viewer: viewer-build
	./$(VIEWER)
