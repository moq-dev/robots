// Publishes each value of values.json as XCDR2 with CycloneDDS, and prints what its reader received.
#include <dds/dds.h>
#include <dds/ddsi/ddsi_serdata.h>
#include <float.h>
#include <stdio.h>
#include <stdlib.h>

#include "types.h"

static dds_entity_t participant;

static void capture(const char *type, const dds_topic_descriptor_t *descriptor, const void *value) {
  char name[64];
  static int count = 0;
  snprintf(name, sizeof name, "capture_%d", count++);
  dds_qos_t *qos = dds_create_qos();
  dds_qset_reliability(qos, DDS_RELIABILITY_RELIABLE, DDS_SECS(5));
  dds_qset_durability(qos, DDS_DURABILITY_TRANSIENT_LOCAL);
  dds_qset_data_representation(qos, 1, (dds_data_representation_id_t[]){DDS_DATA_REPRESENTATION_XCDR2});
  dds_entity_t topic = dds_create_topic(participant, descriptor, name, NULL, NULL);
  dds_entity_t reader = dds_create_reader(participant, topic, qos, NULL);
  dds_entity_t writer = dds_create_writer(participant, topic, qos, NULL);
  if (topic < 0 || reader < 0 || writer < 0) { fprintf(stderr, "%s: can't create the entities\n", type); exit(1); }
  if (dds_write(writer, value) < 0) { fprintf(stderr, "%s: can't write\n", type); exit(1); }
  for (int attempt = 0; attempt < 500; attempt++) {
    struct ddsi_serdata *sample = NULL;
    dds_sample_info_t info;
    if (dds_takecdr(reader, &sample, 1, &info, DDS_ANY_STATE) == 1) {
      uint32_t size = ddsi_serdata_size(sample);
      unsigned char *bytes = malloc(size);
      ddsi_serdata_to_ser(sample, 0, size, bytes);
      printf("CycloneDDS %s ", type);
      for (uint32_t i = 0; i < size; i++) printf("%02x", bytes[i]);
      printf("\n");
      return;
    }
    dds_sleepfor(DDS_MSECS(10));
  }
  fprintf(stderr, "%s: nothing arrived\n", type);
  exit(1);
}

#define SEQUENCE(items) {._maximum = sizeof(items) / sizeof((items)[0]), ._length = sizeof(items) / sizeof((items)[0]), ._buffer = (items), ._release = false}

int main(void) {
  participant = dds_create_participant(DDS_DOMAIN_DEFAULT, NULL, NULL);

  std_msgs_msg_String text = {.data = "hello"};
  capture("std_msgs/msg/String", &std_msgs_msg_String_desc, &text);
  std_msgs_msg_Empty empty = {0};
  capture("std_msgs/msg/Empty", &std_msgs_msg_Empty_desc, &empty);
  geometry_msgs_msg_Twist twist = {{1.25, -2.5, 0.1}, {0.0, -0.0, 3.75}};
  capture("geometry_msgs/msg/Twist", &geometry_msgs_msg_Twist_desc, &twist);

  geometry_msgs_msg_TransformStamped transforms[] = {
      {{{-7, 999999999}, "map"}, "odom", {{1.5, 2.5, 3.5}, {0.0, 0.0, 0.6, 0.8}}},
      {{{1, 2}, "odom"}, "base_link", {{0.3, 0.0, -1.0}, {0.0, 0.0, 0.0, 1.0}}}};
  tf2_msgs_msg_TFMessage tf = {SEQUENCE(transforms)};
  capture("tf2_msgs/msg/TFMessage", &tf2_msgs_msg_TFMessage_desc, &tf);

  sensor_msgs_msg_PointField fields[] = {{"x", 0, 7, 1}, {"intensity", 4, 2, 3}};
  uint8_t points[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
  sensor_msgs_msg_PointCloud2 cloud = {{{1, 2}, "lidar"}, 1, 2, SEQUENCE(fields), false, 5, 10, SEQUENCE(points), true};
  capture("sensor_msgs/msg/PointCloud2", &sensor_msgs_msg_PointCloud2_desc, &cloud);

  builtin_interfaces_msg_Time times[] = {{5, 6}};
  char *labels[] = {"a", "", "h\xc3\xa9llo"};
  double numbers[] = {0.5, 5e-324, DBL_MAX};
  std_msgs_msg_Empty empties[3] = {{0}, {0}, {0}};
  uint8_t data[] = {255, 0, 1};
  example_msg_Everything all = {.flag = true, .wide = 1e300, .stamps = {{1, 2}, {-3, 4}}, .times = SEQUENCE(times),
      .small = 7, .labels = SEQUENCE(labels), .words = {"left", "right"}, .shorts = {-1, 0, 32767},
      .numbers = SEQUENCE(numbers), .empties = SEQUENCE(empties), .none = {0}, .data = SEQUENCE(data),
      .big = INT64_MIN, .header = {{8, 9}, "end"}, .narrow = 0.1f, .last = 200};
  capture("example/msg/Everything", &example_msg_Everything_desc, &all);
  return 0;
}
