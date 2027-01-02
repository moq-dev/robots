# ROS 2 wire captures

Each binary is one complete UDP payload from a real ROS 2 session on Linux aarch64, captured on 2027-01-01. No payload bytes were edited. The leading RTPS header, timestamps, random GUIDs, vendor submessages, options and padding are original.

| Directory | ros-base image digest on Docker Hub                                       | RMW and DDS                                  |
| --------- | ------------------------------------------------------------------------- | -------------------------------------------- |
| jazzy     | `sha256:bee8749db010911a3c605b68cefbb9468163b196ea36dede752506f56272b535` | rmw_fastrtps_cpp 8.4.6, Fast DDS 2.14.8      |
| humble    | `sha256:830a83ab5396b39e86b472519e908c591fc55a21eabe8d1028ecc8575a9e0b0c` | rmw_fastrtps_cpp 6.2.11, Fast DDS 2.6.12     |
| cyclone   | Same Humble image with ros-humble-rmw-cyclonedds-cpp installed            | rmw_cyclonedds_cpp 1.3.6, Cyclone DDS 0.10.5 |

## Recording conditions

1. Prepare the images and Cyclone packages before recording. Run each pair of rclpy processes in its own rootless Podman container, on an internal network on TEST-NET-1 (`192.0.2.0/24`), with ROS_DOMAIN_ID 42, hostname `.` and NET_RAW for the recorder. Use the UDPv4 transport alone for Fast DDS and set the participant properties `fastdds.physical_data.host` and `fastdds.physical_data.user` to `-` in FASTRTPS_DEFAULT_PROFILES_FILE. This removes identifying metadata at the source.
2. Record inside that network namespace only. Keep complete IPv4 UDP payloads beginning with RTPS. Exclude packet headers, duplicate loopback copies, unrelated endpoints and partial packets.
3. In two processes create a reliable depth-10 publisher and subscription on `/wire_sample` (std_msgs/msg/String), and a client and server on `/wire_call` (std_srvs/srv/SetBool). Wait for a matched subscription and service readiness. Publish `payload-one`, then 70,000 lowercase x characters. Call with true, reply with success and `version-one`, wait for acknowledgments and shut down.
4. Select the reader and writer SPDP announcements, both SEDP endpoints, control traffic, small sample, all fragments, request, reply and writer disposal. Check the selected files against the original datagrams and inspect strings and locators. Addresses here are TEST-NET-1, loopback and DDS multicast 239.255.0.1.

Jazzy includes the RIHS01 in PID_USER_DATA and both RPC PIDs. Humble Fast DDS uses only 0x800f. Cyclone identifies itself as RTPS 2.1, carries the service identity inside CDR, and groups up to ten fragments in one DATA_FRAG. The two Fast DDS captures have 65,324 and 65,384 byte fragment sizes.

## RustDDS interoperability

`rustdds/spdp.bin` is the complete SPDP UDP payload from this repository's `ros_peer` example with RustDDS 0.15.1. Record with ROS_DOMAIN_ID 42 inside a new user, network and UTS namespace containing only the multicast-enabled loopback interface. Capture on loopback with AF_PACKET. This peer sends RTPS 2.4 with protocol version 2.3 inside SPDP. The advertised addresses are 127.0.0.1 and 239.255.0.1.
