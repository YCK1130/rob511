CARGO := cargo

.PHONY: build run map clean

build:
	$(CARGO) build --release --locked --offline

run: build
	exec ./target/release/rosbridge_server

map: build
	./target/release/publish_map

clean:
	$(CARGO) clean
