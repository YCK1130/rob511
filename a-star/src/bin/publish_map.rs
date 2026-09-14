use astar_project::json::Json;
use std::io::Write;
use std::net::TcpStream;

const ADDR: &str = "127.0.0.1:9095";

/// Draft demo map: 5x5, resolution 0.5, nonzero origin, with two obstacle
/// columns (a gap at y=2) so a plan through it has to detour.
fn demo_map() -> Json {
    let width = 5i64;
    let height = 5i64;
    let resolution = 0.5f64;
    let origin_x = -1.0f64;
    let origin_y = -1.0f64;

    let rows: [[i64; 5]; 5] = [
        [0, 0, 0, 0, 0],
        [0, 0, 100, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 100, 0, 0],
        [0, 0, 0, 0, 0],
    ];
    let mut data = Vec::with_capacity((width * height) as usize);
    for row in rows.iter() {
        for &v in row.iter() {
            data.push(Json::Number(v as f64));
        }
    }

    Json::obj(vec![
        (
            "header",
            Json::obj(vec![("frame_id", Json::String("map".into()))]),
        ),
        (
            "info",
            Json::obj(vec![
                ("resolution", Json::Number(resolution)),
                ("width", Json::Number(width as f64)),
                ("height", Json::Number(height as f64)),
                (
                    "origin",
                    Json::obj(vec![
                        (
                            "position",
                            Json::obj(vec![
                                ("x", Json::Number(origin_x)),
                                ("y", Json::Number(origin_y)),
                                ("z", Json::Number(0.0)),
                            ]),
                        ),
                        (
                            "orientation",
                            Json::obj(vec![
                                ("x", Json::Number(0.0)),
                                ("y", Json::Number(0.0)),
                                ("z", Json::Number(0.0)),
                                ("w", Json::Number(1.0)),
                            ]),
                        ),
                    ]),
                ),
            ]),
        ),
        ("data", Json::Array(data)),
    ])
}

fn main() {
    let mut stream =
        TcpStream::connect(ADDR).unwrap_or_else(|e| panic!("failed to connect to {}: {}", ADDR, e));

    let advertise = Json::obj(vec![
        ("op", Json::String("advertise".into())),
        ("topic", Json::String("/map".into())),
        ("type", Json::String("nav_msgs/OccupancyGrid".into())),
    ]);
    let publish = Json::obj(vec![
        ("op", Json::String("publish".into())),
        ("topic", Json::String("/map".into())),
        ("msg", demo_map()),
    ]);

    writeln!(stream, "{}", advertise).expect("failed to send advertise");
    writeln!(stream, "{}", publish).expect("failed to send publish");
    stream.flush().expect("failed to flush");

    println!("published demo map to /map");
}
