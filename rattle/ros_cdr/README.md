# Proven ROS 2 CDR/XCDR codec

`ros_cdr` converts ROS 2 CDR frames to JSON and back, with no IO. It shares `ros_schema`'s message model, and `snek` emits the same implementation as Rust and browser WASM.

`compile_schema_text` (`.msg`), `compile_idl_text` (`.idl`), and `compile_type_description` (REP-2011 `TypeDescription` JSON) parse and check a definition and its references once, in any order, and build an `RSC\x02` descriptor through one shared compiler. `hash_type_description`, `ros2msg_from_type_description`, and `json_schema_from_type_description` share `ros_cdr::json`'s proven RFC 8259 lexer and validate REP-2011 `TypeDescription` JSON directly without round-tripping through `.msg` text. Pass those bytes once to `open_schema`. Each frame borrows the resulting immutable `CompiledSchema`. The Rust wrapper shares the handle across clones.

Every byte format below applies to both sequences (`uint8[]`, `int8[]`) and fixed arrays (`uint8[N]`, `int8[N]`). Base64 and blob inputs must match fixed lengths and stay within bounded sequence capacities before the codec writes their bytes.

| Export | JSON of a byte sequence or fixed array |
| --- | --- |
| `cdr_to_json`, `json_to_cdr` | An array of numbers |
| `cdr_to_json_base64`, `json_to_cdr_base64` | A base64 string |
| `cdr_to_json_metadata` | `{"offset":..,"length":..}` of the bytes in the frame |
| `json_to_cdr_with_blobs` | `{"offset":..,"length":..}` of the bytes in its `blobs` argument |

The last two carry images and point clouds, whose bytes never become text. A frame is its own blobs: `json_to_cdr_with_blobs` turns the metadata of a frame, with that frame, back into it.

Each returns a `Result` with a `CdrError` that says what was wrong: `InvalidSchema`, `UnsupportedEncoding`, `InvalidFrame`, `InvalidJson`, `UnknownField`, `DuplicateField`, `MissingField`, `PayloadTooLarge` or `OutOfMemory`. Schema parsing and descriptor processing report `PayloadTooLarge` for size limits, `OutOfMemory` for allocation failures, and `InvalidSchema` for malformed schemas.

## Direct conversions

`encode_twist_cdr` takes six finite velocities in linear then angular order. `encode_compressed_video` writes the timestamp, frame ID, payload and format. `media_header` returns offsets into the input for the payload and text alongside typed scalar fields for Image, CompressedImage, CompressedVideo, RawAudio and FFMPEGPacket. Use it with the matching standard message layout.

`wrap_result` and `unwrap_result` borrow the standalone Result schema. Both validate the entire source and emit little-endian CDR1. The status prefix moves the first field by its alignment. Copying the body is valid only when that shift is a multiple of every following alignment, including nested fields. Other layouts, big-endian inputs and XCDR2 go through the field walker to realign each scalar.

## Frames

- Reads CDR1 (`0x0000`, `0x0001`), plain XCDR2 (`0x0006`, `0x0007`) and delimited XCDR2 (`0x0008`, `0x0009`) of either byte order. Parameter lists and mutable types (`0x0002`-`0x0005`, `0x000a`, `0x000b`) are `UnsupportedEncoding`, since `ros_schema` doesn't carry the member IDs that they need. So is `wstring`.
- The header's representation covers every struct of a frame. A frame that mixes final and appendable structs doesn't match its DHEADERs, and fails.
- Behind the last field there may be nothing, or padding to a multiple of four bytes. The header's options aren't trusted for that: Fast DDS sets them on payloads that it doesn't pad.
- Writes little-endian CDR1, which every ROS 2 middleware reads.

## JSON

- Input is strict RFC 8259. Members may come in any order, but none may be unknown, missing or repeated.
- Floats are the shortest text that reads back as the same bits, in at most 24 bytes. NaN and the infinities are `null`, and `null` is NaN.
- 64-bit integers are strings, and may be numbers in input. Smaller integers have to be numbers.
- The span of a blob has exactly `offset` and `length`, in either order, spelled without escapes. Both are unsigned integers and no strings. A span that reaches out of the blobs is `InvalidJson`.

## Limits

16 MiB for a frame and for its JSON, and 64 MiB for a frame of `cdr_to_json_metadata` or `json_to_cdr_with_blobs`, whose JSON keeps to 16 MiB. 1,048,576 elements for a sequence of anything but bytes, 512 references, and 64 levels of nesting. Sizes are checked before anything is allocated for them.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Every export returns for all inputs, without a panic or undefined behavior. | **Proven** by the committed MIR of `ros_cdr`, on 32-bit and 64-bit targets. |
| Successful descriptor reads return the requested number of bytes. Field lookups stay within the message and field tables, and key slices end at their recorded offsets within the pool. | **Proven** by the postconditions of `schema::take`, `fields` and `key`. Partition, permutation, rank and version checks at import are **tested** by descriptor mutations. |
| Extracting a media header requires no allocation and a successful payload span fits in the input. | **Proven** by the default allocation rule and the `direct::payload` postcondition. Header values and truncated inputs are **tested** against schema-encoded messages. |
| Direct Twist, CompressedVideo and action result conversions agree with the general codec. | **Tested** with Rust and WASM comparisons, including Result layouts whose first scalar has smaller alignment than a later scalar. |
| A float's text fits in 24 bytes, and takes bounded loops and no allocation. | **Proven** by the `ensures` of `float.rt` and the crate's `no_more` default. |
| The digits of a float are the shortest that read back as it. | **Proven** in Rattle's `core::str::print_float`, which finds them. The layout that `float.rt` gives them is **tested** at every exponent of `f32` and `f64`, for every power of two among subnormals, and in arrays of 307,200 and more random bit patterns, against the formatters and parsers of Rust and JavaScript. |
| Only the functions that `specs/Allows.antt` names may allocate. | **Proven** by the `no_more` default with no unrestricted allowances. |
| Every export propagates `OutOfMemory` without leaks and distinguishes schema size limits from malformed input. | **Tested** by failing each allocation in Rust and checking the exact error and live bytes, plus oversized and malformed schemas in Rust and WASM. |
| Generated Rust and WASM agree with the source. | **Tested**: `tests/ros_cdr.mjs` replays the calls of `tests/ros_cdr.rs`, including mutated frames and JSON, and compares outputs and errors. |
| CDR1 frames of ROS 2 decode to their exact values and encode to the same bytes, but for garbage in padding. | **Tested** with every official Jazzy capture. |
| XCDR2 frames decode to their exact values. | **Tested** with frames that CycloneDDS and Fast DDS readers received, plain and delimited, with nested structs and with arrays and sequences of structs and strings. |
| Malformed frames and JSON fail with the right `CdrError`. | **Tested** by tables of cases, truncation and mutation. |
| A hostile length can't allocate much, and JSON arrays need no table of their elements. | **Tested** by the peak of allocated bytes. |
| Spans of blobs are strict, and stay in the blobs. | **Tested** by tables of spans that are malformed, out of bounds or too long for their field. |
| `json_to_cdr_with_blobs` reverses `cdr_to_json_metadata`. | **Tested** with every capture, and byte for byte with frames of up to 64 MiB in Rust and WASM. |
| Fields that reuse a blob can't grow a frame over 64 MiB. | **Tested** with up to 50,000 spans of one blob, by the error and the peak of allocated bytes. |
| REP-2011 `TypeDescription` JSON validation, RIHS01 hashing, `ros2msg` rendering, and `RSC\x02` compilation preserve exact `type_id`s (including IDL `char` `13`) and reject malformed, cyclic, or unused references. | Acyclicity is **proven** by `ros_schema`'s bounded rank verifier; `json` lexer termination and bounds are **proven** by `Invariants.antt`. Exact RIHS01 hashes, `ros2msg` output, CDR round-trips, and OOM handling are **tested** in Rust and WASM. |
<!-- /proven -->
