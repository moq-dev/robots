# CDR measurements

Use the 0.6.1 swole runner in the Nix development shell from the checkout root, with the base commit containing this harness.

```sh
mkdir -p .tmp/frames
quest gate swole sim "$base" --bench cdr --filter Twist-numbers-cdr1 --filter PointCloud2-base64-cdr1 --filter 'chain[16]'
quest gate swole bench "$base" --bench cdr --report .tmp/cdr.json
CDR_FIXTURES="$PWD/.tmp/frames" quest gate cargo bench -p moq-ros-rattle --bench cdr > .tmp/frames.jsonl
quest gate just build-js-sdk
quest gate bun js/ros/benches/cdr.ts
```

Both runtimes use frames based on Jazzy fixtures. Decode covers CDR1 and plain XCDR2. Encode always produces CDR1. At 10 MiB even one digit and a separator per cell exceed the 16 MiB JSON limit. The grid therefore uses base64 and spans. Teleop times synchronous send after a lease grant on an in-process origin. Compilation and checking the decoded values are outside frame timings.

## RSC v1 baseline

fedora, x86_64, Ryzen 9 9950X, one logical CPU, shared host. The 8 KiB and 128 MiB copy benchmarks (two buffers, fitting L1D and exceeding L3 respectively) took 37.53 ns and 15.50 ms. Counting reads and writes gives empirical reference rates of 436.6 and 17.32 GB/s. These single-thread rates depend on contention and frequency. L1 extrapolates perfectly hot data even when it would not fit. DRAM assumes a cold stream. Neither models parsing, allocation, extra passes, cache-line ownership or JS boundary copies.

Minimum traffic is CDR plus JSON bytes. Metadata decode skips the blob and blob encode reads it once in addition to JSON. Time in ns is traffic divided by GB/s. Measured cycles are user-mode perf counts per CDR byte, including skipped bytes in the denominator. XCDR2 cloud adds four bytes. Scalar modes have identical JSON. These unpaired measurements establish scale only.

| CDR1 case | Frame B | JSON B | Decode / encode L1 ns | Decode / encode DRAM ns | Decode / encode cycles/B |
| --- | ---: | ---: | ---: | ---: | ---: |
| Twist numbers | 52 | 75 | 0.29 / 0.29 | 7.33 / 7.33 | 94.5692 / 187.4827 |
| Imu numbers | 316 | 402 | 1.64 / 1.64 | 41.45 / 41.45 | 100.0095 / 65.3323 |
| Odometry numbers | 724 | 607 | 3.05 / 3.05 | 76.85 / 76.85 | 67.4448 / 45.3550 |
| PointCloud2 numbers | 32869 | 95654 | 294.37 / 294.37 | 7420.50 / 7420.50 | 72.4269 / 81.9648 |
| PointCloud2 base64 | 32869 | 43969 | 175.99 / 175.99 | 4436.37 / 4436.37 | 9.3568 / 19.7660 |
| PointCloud2 metadata | 32869 | 304 | 0.93 / 151.03 | 23.38 / 3807.22 | 0.7592 / 0.5674 |
| OccupancyGrid base64 | 10485864 | 13981273 | 56040.17 / 56040.17 | 1412652.25 / 1412652.25 | 8.8541 / 22.7600 |
| OccupancyGrid metadata | 10485864 | 287 | 0.90 / 48034.61 | 22.58 / 1210849.36 | 0.0030 / 0.3977 |
