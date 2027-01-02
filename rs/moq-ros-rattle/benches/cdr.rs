use moq_ros_rattle::{CompiledSchema, ros_schema};
use serde_json::{Value, json};
use std::{collections::BTreeMap, fs};
use swole::bench;

const TYPES: [&str; 5] = [
    "geometry_msgs/msg/Twist",
    "sensor_msgs/msg/Imu",
    "nav_msgs/msg/Odometry",
    "sensor_msgs/msg/PointCloud2",
    "nav_msgs/msg/OccupancyGrid",
];

fn definition(name: &str, refs: &mut BTreeMap<String, String>) -> String {
    let text = fs::read_to_string(format!(
        "../../tests/fixtures/ros_schema/jazzy/official/{name}.msg"
    ))
    .unwrap();
    for dep in ros_schema::msg_dependencies_text(name, &text)
        .unwrap()
        .lines()
    {
        if !refs.contains_key(dep) {
            let body = definition(dep, refs);
            refs.insert(dep.to_owned(), body);
        }
    }
    text
}

struct Frame {
    schema: CompiledSchema,
    cdr: Vec<u8>,
    json: String,
    mode: String,
}

impl Frame {
    fn decode(&self) -> String {
        match self.mode.as_str() {
            "base64" => self.schema.decode_base64(&self.cdr),
            "metadata" => self.schema.decode_metadata(&self.cdr),
            "numbers" => self.schema.decode(&self.cdr),
            _ => unreachable!(),
        }
        .unwrap()
    }

    fn encode(&self) -> Vec<u8> {
        match self.mode.as_str() {
            "base64" => self.schema.encode_base64(&self.json),
            "metadata" => self.schema.encode_with_blobs(&self.json, &self.cdr),
            "numbers" => self.schema.encode(&self.json),
            _ => unreachable!(),
        }
        .unwrap()
    }
}

fn cases() -> Vec<String> {
    let mut cases = Vec::new();
    for name in TYPES {
        for mode in ["numbers", "base64", "metadata"] {
            // Even one digit per cell exceeds MAX_JSON_BYTES at 10 MiB.
            if name.ends_with("Grid") && mode == "numbers" {
                continue;
            }
            for wire in ["cdr1", "xcdr2"] {
                cases.push(format!("{name}-{mode}-{wire}"));
            }
        }
    }
    cases
}

fn setup(case: String) -> Frame {
    let mut parts = case.split('-');
    let name = parts.next().unwrap();
    let mode = parts.next().unwrap().to_owned();
    let xcdr2 = parts.next() == Some("xcdr2");
    let mut refs = BTreeMap::new();
    let text = definition(name, &mut refs);
    let refs = refs
        .into_iter()
        .map(|(key, value)| format!("{key}\n{value}"))
        .collect::<Vec<_>>()
        .join("\n===\n");
    let schema = CompiledSchema::new(name, &text, &refs).unwrap();
    let cloud = name.ends_with("PointCloud2");
    let grid = name.ends_with("Grid");
    let capture = if cloud { "xcdr2" } else { "official" };
    let captures = fs::read_to_string(format!(
        "../../tests/fixtures/ros_cdr/jazzy/{capture}/captures.jsonl"
    ))
    .unwrap();
    let sample = captures
        .lines()
        .map(|s| serde_json::from_str::<Value>(s).unwrap())
        .find(|v| v["type"] == name)
        .unwrap();
    let mut value = sample["json"].clone();
    // Choose string lengths that put every double on an eight-byte boundary in both representations.
    if name.ends_with("Odometry") {
        value["header"]["frame_id"] = json!("odom_long");
    }
    if grid {
        value["header"]["frame_id"] = json!("grid");
    }
    let size = if cloud {
        32 * 1024
    } else if grid {
        10 * 1024 * 1024
    } else {
        0
    };
    if size > 0 {
        value["data"] = json!({"offset":0, "length":size});
        if grid {
            value["info"]["width"] = json!(4096);
            value["info"]["height"] = json!(2560);
        } else {
            value["width"] = json!(4096);
            value["point_step"] = json!(8);
            value["row_step"] = json!(size);
        }
    }
    let blobs = (0..size).map(|i| (i % 101) as u8).collect::<Vec<_>>();
    let mut cdr = schema
        .encode_with_blobs(&value.to_string(), &blobs)
        .unwrap();
    let expected = schema.decode_metadata(&cdr).unwrap();
    if xcdr2 {
        cdr[1] = 7;
        if cloud {
            // Preserve the Cyclone capture's PointField[] DHEADER and unchanged field records.
            let hex = sample["hex"].as_str().unwrap();
            let original = (0..hex.len())
                .step_by(2)
                .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
                .collect::<Vec<_>>();
            cdr.splice(32..32, original[32..36].iter().copied());
            assert_eq!(&cdr[32..88], &original[32..88]);
        } else {
            assert_eq!(schema.decode_metadata(&cdr).unwrap(), expected);
        }
    }
    let mut frame = Frame {
        schema,
        cdr,
        mode,
        json: String::new(),
    };
    frame.json = frame.decode();
    let encoded = frame.encode();
    assert_eq!(
        frame.schema.decode_base64(&encoded).unwrap(),
        frame.schema.decode_base64(&frame.cdr).unwrap()
    );
    if let Some(dir) = std::env::var_os("CDR_FIXTURES") {
        let file = case.replace('/', "_");
        fs::write(std::path::Path::new(&dir).join(&file), &frame.cdr).unwrap();
        println!(
            "{}",
            json!({"file":file,"name":name,"definition":text,"references":refs,"mode":frame.mode,"cdr":frame.cdr.len(),"json":frame.json.len(),"blob":size})
        );
    }
    frame
}

#[bench(args = cases(), setup = setup)]
fn decode(frame: &Frame) -> String {
    frame.decode()
}

#[bench(args = cases().into_iter().filter(|s| s.ends_with("-cdr1")), setup = setup)]
fn encode(frame: &Frame) -> Vec<u8> {
    frame.encode()
}

#[bench(args = [16, 128])]
fn chain(count: usize) -> CompiledSchema {
    let refs = (0..count)
        .map(|i| {
            if i == 0 {
                "bench/msg/N000\nbool leaf".to_string()
            } else {
                format!("bench/msg/N{i:03}\nN{:03} child", i - 1)
            }
        })
        .collect::<Vec<_>>()
        .join("\n===\n");
    CompiledSchema::new("bench/msg/Root", &format!("N{:03} child", count - 1), &refs).unwrap()
}

#[bench(args = [8192, 134217728], setup = |size| (vec![1u8;size],vec![0u8;size]))]
fn copy(buffers: &mut (Vec<u8>, Vec<u8>)) {
    buffers.1.copy_from_slice(&buffers.0);
    std::hint::black_box(&buffers.1);
}

fn main() {
    if std::env::var_os("CDR_FIXTURES").is_some() {
        for case in cases() {
            setup(case);
        }
    } else {
        swole::main();
    }
}
