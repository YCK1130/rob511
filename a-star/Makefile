CARGO := cargo

.PHONY: build run map clean test web

build:
	$(CARGO) build --release --locked --offline

run: build
	exec ./target/release/rosbridge_server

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
