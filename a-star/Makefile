CARGO := cargo

.PHONY: build run map clean test

build:
	$(CARGO) build --release --locked --offline

run: build
	exec ./target/release/rosbridge_server

map: build
	./target/release/publish_map

clean:
	$(CARGO) clean

# Not part of the grading ABI; convenience target for local development.
test:
	$(CARGO) test --release --locked --offline
