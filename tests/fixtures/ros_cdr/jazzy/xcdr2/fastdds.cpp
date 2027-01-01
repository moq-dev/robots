// Publishes each value of values.json as XCDR2 with Fast DDS, and prints what its reader received.
// The types are serialized as Fast DDS-Gen's code does it. Compile with -DDELIMITED=1 for @appendable structs.
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include <fastcdr/Cdr.h>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/SampleInfo.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/topic/TopicDataType.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>

using namespace eprosima::fastdds::dds;
using eprosima::fastcdr::Cdr;
using eprosima::fastcdr::EncodingAlgorithmFlag;
using eprosima::fastcdr::FastBuffer;
using eprosima::fastcdr::MemberId;
using eprosima::fastrtps::rtps::InstanceHandle_t;
using eprosima::fastrtps::rtps::SerializedPayload_t;

struct Time { int32_t sec; uint32_t nanosec; };
struct Text { std::string data; };
struct Empty { uint8_t structure_needs_at_least_one_member; };
struct Header { Time stamp; std::string frame_id; };
struct Vector3 { double x, y, z; };
struct Quaternion { double x, y, z, w; };
struct Twist { Vector3 linear, angular; };
struct Transform { Vector3 translation; Quaternion rotation; };
struct TransformStamped { Header header; std::string child_frame_id; Transform transform; };
struct TFMessage { std::vector<TransformStamped> transforms; };
struct PointField { std::string name; uint32_t offset; uint8_t datatype; uint32_t count; };
struct PointCloud2 { Header header; uint32_t height, width; std::vector<PointField> fields; bool is_bigendian; uint32_t point_step, row_step; std::vector<uint8_t> data; bool is_dense; };
struct Everything {
  bool flag; double wide; std::array<Time, 2> stamps; std::vector<Time> times; uint8_t small; std::vector<std::string> labels;
  std::array<std::string, 2> words; std::array<int16_t, 3> shorts; std::vector<double> numbers; std::vector<Empty> empties;
  std::vector<Vector3> none; std::vector<uint8_t> data; int64_t big; Header header; float narrow; uint8_t last;
};

constexpr auto ENCODING = DELIMITED ? EncodingAlgorithmFlag::DELIMIT_CDR2 : EncodingAlgorithmFlag::PLAIN_CDR2;

template <class... Members> void members(Cdr &out, const Members &...values) {
  Cdr::state state(out);
  out.begin_serialize_type(state, ENCODING);
  uint32_t id = 0;
  ((out << MemberId(id++) << values), ...);
  out.end_serialize_type(state);
}

namespace eprosima { namespace fastcdr {
template <> void serialize(Cdr &out, const Time &v) { members(out, v.sec, v.nanosec); }
template <> void serialize(Cdr &out, const Text &v) { members(out, v.data); }
template <> void serialize(Cdr &out, const Empty &v) { members(out, v.structure_needs_at_least_one_member); }
template <> void serialize(Cdr &out, const Header &v) { members(out, v.stamp, v.frame_id); }
template <> void serialize(Cdr &out, const Vector3 &v) { members(out, v.x, v.y, v.z); }
template <> void serialize(Cdr &out, const Quaternion &v) { members(out, v.x, v.y, v.z, v.w); }
template <> void serialize(Cdr &out, const Twist &v) { members(out, v.linear, v.angular); }
template <> void serialize(Cdr &out, const Transform &v) { members(out, v.translation, v.rotation); }
template <> void serialize(Cdr &out, const TransformStamped &v) { members(out, v.header, v.child_frame_id, v.transform); }
template <> void serialize(Cdr &out, const TFMessage &v) { members(out, v.transforms); }
template <> void serialize(Cdr &out, const PointField &v) { members(out, v.name, v.offset, v.datatype, v.count); }
template <> void serialize(Cdr &out, const PointCloud2 &v) { members(out, v.header, v.height, v.width, v.fields, v.is_bigendian, v.point_step, v.row_step, v.data, v.is_dense); }
template <> void serialize(Cdr &out, const Everything &v) { members(out, v.flag, v.wide, v.stamps, v.times, v.small, v.labels, v.words, v.shorts, v.numbers, v.empties, v.none, v.data, v.big, v.header, v.narrow, v.last); }
} }

// The writer's side serializes a T, and the reader's keeps the payload as it came.
template <class T> struct Capture : TopicDataType {
  Cdr::Endianness order;
  Capture(const char *type, Cdr::Endianness order) : order(order) { setName(type); m_typeSize = 65536; m_isGetKeyDefined = false; }
  bool serialize(void *data, SerializedPayload_t *payload) override { return serialize(data, payload, XCDR2_DATA_REPRESENTATION); }
  bool serialize(void *data, SerializedPayload_t *payload, DataRepresentationId_t) override {
    FastBuffer buffer(reinterpret_cast<char *>(payload->data), payload->max_size);
    Cdr out(buffer, order, eprosima::fastcdr::CdrVersion::XCDRv2);
    payload->encapsulation = order == Cdr::LITTLE_ENDIANNESS ? CDR_LE : CDR_BE;
    out.set_encoding_flag(ENCODING);
    out.serialize_encapsulation();
    out << *static_cast<T *>(data);
    out.set_dds_cdr_options({0, 0});
    payload->length = static_cast<uint32_t>(out.get_serialized_data_length());
    return true;
  }
  bool deserialize(SerializedPayload_t *payload, void *data) override {
    static_cast<std::vector<uint8_t> *>(data)->assign(payload->data, payload->data + payload->length);
    return true;
  }
  std::function<uint32_t()> getSerializedSizeProvider(void *) override { return [] { return 65536u; }; }
  std::function<uint32_t()> getSerializedSizeProvider(void *, DataRepresentationId_t) override { return [] { return 65536u; }; }
  void *createData() override { return new std::vector<uint8_t>(); }
  void deleteData(void *data) override { delete static_cast<std::vector<uint8_t> *>(data); }
  bool getKey(void *, InstanceHandle_t *, bool) override { return false; }
};

template <class T> void capture(const char *type, T value, Cdr::Endianness order = Cdr::LITTLE_ENDIANNESS) {
  static int count = 0;
  std::string name = std::string("capture_") + std::to_string(count++) + (order == Cdr::LITTLE_ENDIANNESS ? "" : "_be") + "_" + typeid(T).name();
  auto *participant = DomainParticipantFactory::get_instance()->create_participant(0, PARTICIPANT_QOS_DEFAULT);
  TypeSupport support(new Capture<T>(type, order));
  support.register_type(participant);
  Topic *topic = participant->create_topic(name, type, TOPIC_QOS_DEFAULT);
  DataReaderQos reader_qos;
  reader_qos.reliability().kind = RELIABLE_RELIABILITY_QOS;
  reader_qos.durability().kind = TRANSIENT_LOCAL_DURABILITY_QOS;
  reader_qos.type_consistency().representation.m_value = {XCDR2_DATA_REPRESENTATION};
  DataWriterQos writer_qos;
  writer_qos.reliability().kind = RELIABLE_RELIABILITY_QOS;
  writer_qos.durability().kind = TRANSIENT_LOCAL_DURABILITY_QOS;
  writer_qos.representation().m_value = {XCDR2_DATA_REPRESENTATION};
  DataReader *reader = participant->create_subscriber(SUBSCRIBER_QOS_DEFAULT)->create_datareader(topic, reader_qos);
  DataWriter *writer = participant->create_publisher(PUBLISHER_QOS_DEFAULT)->create_datawriter(topic, writer_qos);
  if (!reader || !writer || !writer->write(&value)) { std::fprintf(stderr, "%s: can't write\n", type); std::exit(1); }
  std::vector<uint8_t> bytes;
  SampleInfo info;
  for (int attempt = 0; attempt < 500; attempt++) {
    if (reader->take_next_sample(&bytes, &info) == ReturnCode_t::RETCODE_OK && info.valid_data) {
      std::printf("FastDDS %s ", type);
      for (uint8_t byte : bytes) std::printf("%02x", byte);
      std::printf("\n");
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::fprintf(stderr, "%s: nothing arrived\n", type);
  std::exit(1);
}

int main() {
  capture("std_msgs/msg/String", Text{"hello"});
  capture("std_msgs/msg/Empty", Empty{0});
  capture("geometry_msgs/msg/Twist", Twist{{1.25, -2.5, 0.1}, {0.0, -0.0, 3.75}});
  capture("tf2_msgs/msg/TFMessage", TFMessage{{
      {{{-7, 999999999}, "map"}, "odom", {{1.5, 2.5, 3.5}, {0.0, 0.0, 0.6, 0.8}}},
      {{{1, 2}, "odom"}, "base_link", {{0.3, 0.0, -1.0}, {0.0, 0.0, 0.0, 1.0}}}}});
  capture("sensor_msgs/msg/PointCloud2", PointCloud2{{{1, 2}, "lidar"}, 1, 2, {{"x", 0, 7, 1}, {"intensity", 4, 2, 3}},
      false, 5, 10, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10}, true});
  Everything all{true, 1e300, {{{1, 2}, {-3, 4}}}, {{5, 6}}, 7, {"a", "", "h\xc3\xa9llo"}, {{"left", "right"}}, {{-1, 0, 32767}},
      {0.5, 5e-324, std::numeric_limits<double>::max()}, {{0}, {0}, {0}}, {}, {255, 0, 1},
      std::numeric_limits<int64_t>::min(), {{8, 9}, "end"}, 0.1f, 200};
  capture("example/msg/Everything", all);
  capture("example/msg/Everything", all, Cdr::BIG_ENDIANNESS);
  std::fflush(stdout);
  std::_Exit(0);
}
