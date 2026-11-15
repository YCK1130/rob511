CARGO := cargo
RUN_NODES := param_server inverse_kinematics

.PHONY: build run clean test unit

build:
	$(CARGO) build --release --locked --offline

run: build
	./target/release/rosbridge_server & pids=$$!; \
	for node in $(RUN_NODES); do ./target/release/$$node & pids="$$pids $$!"; done; \
	trap 'kill $$pids 2>/dev/null' EXIT INT TERM; \
	wait

test:
	@python3 tests/run_tests.py $(TESTS)

unit:
	$(CARGO) test --release --locked --offline

clean:
	$(CARGO) clean
	rm -rf tests/.build
