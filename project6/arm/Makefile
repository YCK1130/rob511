CARGO := cargo
RUN_NODES := param_server robot_state_publisher robot_world_state_publisher
DEMO_NODES := $(RUN_NODES) joint_state_publisher finite_state_machine
ARM_NODES := $(RUN_NODES) rosbridge_robot_client finite_state_machine
VIEWER := viewer/bridge/target/release/urdf-viewer-bridge

.PHONY: build run demo arm launch clean test viewer viewer-build meshes

build:
	$(CARGO) build --release --locked --offline

run: build
	@$(MAKE) --no-print-directory launch NODES="$(RUN_NODES)"

demo: build
	@$(MAKE) --no-print-directory launch NODES="$(DEMO_NODES)"

arm: build
	@$(MAKE) --no-print-directory launch NODES="$(ARM_NODES)"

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

meshes:
	@test -d viewer/web/meshes/interbotix_xsarm_descriptions/meshes/rx200_meshes || ./viewer/download_meshes.sh

viewer-build: meshes
	$(CARGO) build --release --locked --manifest-path viewer/bridge/Cargo.toml

viewer: viewer-build
	./$(VIEWER)
