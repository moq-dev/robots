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

## Rust results on fedora, Ryzen 9 9950X, x86_64

Five `quest gate` runs of `swole bench 8ac4cab --bench cdr` with alternating base and head samples at 220c946. This is the first measurement after the byte-array encoder and rank proof. Each column is a median. Changes use the five paired time ratios, so can differ from dividing the two median durations on this shared machine. The numbers rows cover scalar messages in all modes since their schemas lack byte collections. See the traffic bounds above for each case.

| Operation | Base ns | Head ns | Paired change | Cycles/B before / after | Allocations before / after |
| --- | ---: | ---: | ---: | ---: | ---: |
| compile chain [128] | 5,091,362.0 | 90,878.0 | -98.2% | — | 1693 / 1694 |
| compile chain [16] | 19,472.0 | 9,396.8 | -51.8% | — | 231 / 232 |
| decode Twist numbers CDR1 | 924.1 | 244.9 | -73.6% | 97.323 / 24.719 | 32 / 1 |
| decode Twist numbers XCDR2 | 891.8 | 244.4 | -72.5% | 101.919 / 25.473 | 32 / 1 |
| decode OccupancyGrid base64 CDR1 | 13,571,215.0 | 3,705,061.0 | -72.8% | 6.871 / 2.075 | 134 / 1 |
| decode OccupancyGrid base64 XCDR2 | 17,108,594.0 | 5,097,168.0 | -70.0% | 7.855 / 2.414 | 134 / 1 |
| decode OccupancyGrid metadata CDR1 | 5,365.8 | 592.0 | -88.2% | 0.002 / <0.001 | 119 / 2 |
| decode OccupancyGrid metadata XCDR2 | 3,431.2 | 414.8 | -87.9% | 0.002 / <0.001 | 119 / 2 |
| decode Odometry numbers CDR1 | 5,517.7 | 1,626.2 | -70.4% | 41.055 / 11.695 | 149 / 1 |
| decode Odometry numbers XCDR2 | 5,630.9 | 1,601.0 | -71.4% | 40.445 / 11.705 | 149 / 1 |
| decode Imu numbers CDR1 | 3,395.5 | 823.0 | -75.9% | 58.627 / 14.185 | 100 / 1 |
| decode Imu numbers XCDR2 | 3,342.6 | 827.2 | -75.4% | 57.722 / 14.312 | 100 / 1 |
| decode PointCloud2 base64 CDR1 | 43,990.0 | 11,052.0 | -74.8% | 6.903 / 1.722 | 96 / 1 |
| decode PointCloud2 base64 XCDR2 | 44,252.0 | 11,056.0 | -75.1% | 6.932 / 1.765 | 96 / 1 |
| decode PointCloud2 metadata CDR1 | 2,596.8 | 352.1 | -86.3% | 0.461 / 0.066 | 89 / 2 |
| decode PointCloud2 metadata XCDR2 | 2,610.8 | 355.0 | -86.4% | 0.437 / 0.065 | 89 / 2 |
| decode PointCloud2 numbers CDR1 | 279,870.0 | 206,370.0 | -26.0% | 44.653 / 32.529 | 97 / 2 |
| decode PointCloud2 numbers XCDR2 | 280,870.0 | 204,860.0 | -26.1% | 43.887 / 33.283 | 97 / 2 |
| encode Twist numbers CDR1 | 949.9 | 286.0 | -69.7% | 110.869 / 37.177 | 34 / 4 |
| encode OccupancyGrid base64 CDR1 | 39,491,000.0 | 20,017,000.0 | -49.1% | 19.381 / 9.895 | 139 / 7 |
| encode OccupancyGrid blobs CDR1 | 461,040.0 | 484,721.0 | inconclusive | 0.134 / 0.104 | 123 / 7 |
| encode Odometry numbers CDR1 | 6,064.7 | 2,368.4 | -60.7% | 45.713 / 17.863 | 154 / 7 |
| encode Imu numbers CDR1 | 3,526.2 | 1,134.9 | -67.8% | 59.547 / 20.350 | 105 / 6 |
| encode PointCloud2 base64 CDR1 | 156,300.0 | 71,059.0 | -53.9% | 23.615 / 11.657 | 100 / 6 |
| encode PointCloud2 blobs CDR1 | 5,980.1 | 2,083.6 | -64.7% | 0.920 / 0.274 | 93 / 9 |
| encode PointCloud2 numbers CDR1 | 564,550.0 | 206,500.0 | -62.5% | 85.433 / 18.022 | 100 / 7 |

Grid blob encode had no demonstrated improvement in any of the five runs. A 10 MiB source plus destination can fit in this processor's L3, so the warm copy can beat the cold DRAM estimate. Graph setup includes formatting and parsing definitions. It takes one extra allocation for shared ownership. Cloning an open Rust handle takes no allocations.

The instruction simulator estimated 68% and 51% fewer cycles for Twist decode and encode, 59% and 72% fewer for PointCloud2 base64 and 36% fewer for compiling a chain of 16 references. Simulation guided iteration. The table uses wall time and hardware counters.

### Contiguous numeric decode

Five further alternating pairs under `quest gate` compared 917644f with 220c946 on the same host. The decimal byte loop stages up to 64 bytes per append. The little-endian double loop aligns the start of a nonempty array once. These are incremental changes relative to the table above. Every pair favored the new decoder.

| CDR1 numbers | Before ns | After ns | Paired change | Cycles/B before / after | Simulated cycle change |
| --- | ---: | ---: | ---: | ---: | ---: |
| PointCloud2 decode | 206,090 | 48,224 | -76.6% | 31.945 / 7.490 | -74.8% |
| Odometry decode | 1,618.8 | 1,495.5 | -7.9% | 11.694 / 10.797 | -3.2% |
| Imu decode | 816.1 | 778.3 | -4.6% | 13.686 / 13.207 | -0.8% |

The encoder showed no additional improvement. The paired changes were +1.0% for PointCloud2, +2.4% for Odometry and +0.1% for Imu. Two Odometry pairs were slower and three were inconclusive. Its simulated encoder instruction count stayed at 68,183.
