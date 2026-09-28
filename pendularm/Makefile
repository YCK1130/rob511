CARGO := cargo
# Started alongside the broker; arm_sim_node runs in the foreground.
HELPER_NODES := ik_node ik_action_node ik_trial_node

.PHONY: build run clean test

build:
	$(CARGO) build --release --locked --offline

run: build
	./target/release/rosbridge_server & pids=$$!; \
	for node in $(HELPER_NODES); do ./target/release/$$node & pids="$$pids $$!"; done; \
	trap 'kill $$pids 2>/dev/null' EXIT INT TERM; \
	./target/release/arm_sim_node; node_status=$$?; kill $$pids 2>/dev/null; exit $$node_status

clean:
	$(CARGO) clean

# Not part of the grading ABI; convenience targets for local development.
test:
	$(CARGO) test --release --locked --offline

