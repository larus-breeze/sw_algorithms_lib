#ifndef PARQUET_LARUS_PARQUET_SCHEMA_H_
#define PARQUET_LARUS_PARQUET_SCHEMA_H_

// larus_parquet_schema.h
//
// Apache Parquet schemas for the Larus binary log formats, mirroring
// https://github.com/larus-breeze/sw_tools/blob/master/larus_data/larus_to_df.py
//
//   .f37  : raw sensor data (old, pre-v0.5.0 lib)
//   .f120 : processed data from lib v0.3.0
//   .f124 : processed data from lib v0.5.0  (current)
//
// Column order is identical to the numpy record dtype in the Python file, so a
// row of the binary file maps 1:1 onto a row of the Parquet file.
//
// numpy dtype -> Parquet mapping
//   f8 -> DOUBLE
//   f4 -> FLOAT
//   i4 -> INT32
//   i2 -> INT32  + logical Int(16, signed)
//   u1 -> INT32  + logical Int(8,  unsigned)
//   u2 -> INT32  + logical Int(16, unsigned)
//   u4 -> INT32  + logical Int(32, unsigned)
//
// All columns are REQUIRED (the binary format has no nulls).
// Parquet schema nodes have no "doc" field, so the per-column descriptions
// are exposed via MakeDescriptionMetadata() to be stored as file key/value
// metadata ("larus.description.<column>").
//
// Requires: Apache Arrow/Parquet C++ (libparquet), C++17.

#pragma once

#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include <arrow/util/key_value_metadata.h>
#include <parquet/schema.h>
#include <parquet/types.h>

namespace larus {

enum class DType { f8, f4, i4, i2, u1, u2, u4 };

struct FieldDef {
  const char* name;
  DType type;
  const char* description;
};

using FieldList = std::vector<FieldDef>;

inline FieldList operator+(FieldList a, const FieldList& b) {
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

// Size of one value in the packed binary record (numpy dtype itemsize).
inline std::size_t ByteSize(DType t) {
  switch (t) {
    case DType::f8: return 8;
    case DType::f4: case DType::i4: case DType::u4: return 4;
    case DType::i2: case DType::u2: return 2;
    case DType::u1: return 1;
  }
  return 0;
}

// Size of one binary record (equivalent of calculate_data_size()).
inline std::size_t RecordSize(const FieldList& fields) {
  std::size_t n = 0;
  for (const auto& f : fields) n += ByteSize(f.type);
  return n;
}

// ---------------------------------------------------------------------------
// Field groups (same names and order as larus_to_df.py)
// ---------------------------------------------------------------------------

inline const FieldList& DataMeasurementBase() {
  static const FieldList v = {
      {"acceleration_x", DType::f4, "acceleration body frame front"},
      {"acceleration_y", DType::f4, "acceleration body frame right"},
      {"acceleration_z", DType::f4, "acceleration body frame down"},
      {"rotation_x", DType::f4, "rotation body frame roll"},
      {"rotation_y", DType::f4, "rotation body frame pitch"},
      {"rotation_z", DType::f4, "rotation body frame yaw"},
      {"magnetic_x", DType::f4, "magnetic body frame front"},
      {"magnetic_y", DType::f4, "magnetic body frame right"},
      {"magnetic_z", DType::f4, "magnetic body frame down"},
      {"pitot", DType::f4, "pitot difference pressure"},
      {"static_pressure", DType::f4, "static absolute pressure"},
      {"temperature_pcb", DType::f4, "pcb sensor temperature"},
      {"voltage", DType::f4, "sensor supply voltage"},
  };
  return v;
}

inline const FieldList& DataMeasurementExternalInduction() {
  static const FieldList v = {
      {"magnetic_ext_x", DType::f4, "magnetic body frame front"},
      {"magnetic_ext_y", DType::f4, "magnetic body frame right"},
      {"magnetic_ext_z", DType::f4, "magnetic body frame down"},
  };
  return v;
}

inline const FieldList& DataMeasurementCoordinates() {
  static const FieldList v = {
      {"latitude", DType::f8, "GNSS latitude"},
      {"longitude", DType::f8, "GNSS longitude"},
      {"position_up", DType::f4, "GNSS MSL altitude"},
      {"velocity_north", DType::f4, "velocity world frame north"},
      {"velocity_east", DType::f4, "velocity world frame east"},
      {"velocity_down", DType::f4, "velocity world frame down"},
      {"speed_accuracy", DType::f4, "GNSS speed accuracy"},
      {"year", DType::u1, "GNSS timestamp"},
      {"month", DType::u1, "GNSS timestamp"},
      {"day", DType::u1, "GNSS timestamp"},
      {"hour", DType::u1, "GNSS timestamp"},
      {"minute", DType::u1, "GNSS timestamp"},
      {"second", DType::u1, "GNSS timestamp"},
      {"sat_count", DType::u1, "Number of currently used GNSS satellites"},
      {"sat_fix_type", DType::u1, "GNSS fix bits: bit 0 fix, bit 1 D-GNSS heading (0 none, 1 fix, 3 fix + heading)"},
      {"nanoseconds", DType::i4, "GNSS timestamp"},
      {"geo_separation", DType::i2, "GNSS geoid separation"},
      {"pos_dilution_of_recision", DType::u2, "dilution of precision 0.01 units"},
      {"relpos_north", DType::f4, "relative position of 2nd GNSS antenna north"},
      {"relpos_east", DType::f4, "relative position of 2nd GNSS antenna east"},
      {"relpos_down", DType::f4, "relative position of 2nd GNSS antenna down"},
      {"rel_heading", DType::f4, "relative heading between GNSS antennas"},
  };
  return v;
}

inline const FieldList& DataSystemState() {
  static const FieldList v = {
      {"system_state", DType::u4, "System status bits"},
  };
  return v;
}

inline const FieldList& DataSystemStateVector() {
  static const FieldList v = {
      {"ias", DType::f4, "indicated airspeed"},
      {"tas", DType::f4, "true airspeed"},
      {"speed_ground", DType::f4, "gnss based ground speed"},
      {"track_ground", DType::f4, "gnss based ground track"},
      {"vario", DType::f4, "speed compensated total energy variometer signal"},
      {"vario_average", DType::f4, "averaged mean vario signal"},
      {"wind_north", DType::f4, "instant wind in north direction"},
      {"wind_east", DType::f4, "instant wind in east direction"},
      {"wind_down", DType::f4, "instant wind in down direction"},
      {"wind_average_north", DType::f4, "average wind in north direction"},
      {"wind_average_east", DType::f4, "average wind in east direction"},
      {"wind_average_down", DType::f4, "average wind in down direction"},
      {"circle_mode", DType::f4, "sensors operating mode: ground, straight, transition, circling"},
      {"q0", DType::f4, "quaternion component 0"},
      {"q1", DType::f4, "quaternion component 1"},
      {"q2", DType::f4, "quaternion component 2"},
      {"q3", DType::f4, "quaternion component 3"},
      {"roll_angle", DType::f4, "roll angle"},
      {"pitch_angle", DType::f4, "pitch angle"},
      {"yaw_angle", DType::f4, "heading angle"},
      {"effective_acceleration_vertical", DType::f4, "vertical effective acceleration (gravitation removed)"},
      {"turn_rate", DType::f4, "turn yaw rotation rate"},
      {"slip_angle", DType::f4, "slip angle"},
      {"apparent_pitch_angle", DType::f4, "apparent pitch angle"},
      {"g_load", DType::f4, "total g load"},
      {"pressure_altitude", DType::f4, "pressure altitude above standard atmosphere"},
      {"air_density", DType::f4, "estimated air density"},
      {"magnetic_disturbance", DType::f4, "magnetic disturbance after applied calibration factors"},
      {"acceleration_north", DType::f4, "inertial acceleration world frame north"},
      {"acceleration_east", DType::f4, "inertial acceleration world frame east"},
      {"acceleration_down", DType::f4, "inertial acceleration world frame down"},
      {"magnetic_north", DType::f4, "magnetic induction in world frame north"},
      {"magnetic_east", DType::f4, "magnetic induction in world frame east"},
      {"magnetic_down", DType::f4, "magnetic induction in world frame down"},
      {"vario_pressure", DType::f4, "pneumatic variometer value"},
      {"speed_compensation_tas", DType::f4, "speed compensation true airspeed signal"},
      {"vario_uncompensated", DType::f4, "uncompensated variometer signal"},
      {"speed_compensation_ins", DType::f4, "speed compensation inertial navigation system signal"},
      {"dev_nav_correction_north", DType::f4, "development debug"},
      {"dev_nav_correction_east", DType::f4, "development debug"},
      {"dev_nav_correction_down", DType::f4, "development debug"},
      {"dev_gyro_correction_front", DType::f4, "development debug"},
      {"dev_gyro_correction_right", DType::f4, "development debug"},
      {"dev_gyro_correction_down", DType::f4, "development debug"},
      {"dev_gyro_correction_power", DType::f4, "development debug"},
      {"dev_cross_acc_correction", DType::f4, "development debug"},
      {"dev_acc_front", DType::f4, "development debug"},
      {"dev_acc_right", DType::f4, "development debug"},
      {"dev_acc_down", DType::f4, "development debug"},
      {"dev_gyro_front", DType::f4, "development debug"},
      {"dev_gyro_right", DType::f4, "development debug"},
      {"dev_gyro_down", DType::f4, "development debug"},
      {"dev_qff", DType::f4, "development debug"},
      {"dev_sat_fix_type_f", DType::f4, "development debug"},
      {"dev_inst_wind_north", DType::f4, "development debug"},
      {"dev_inst_wind_east", DType::f4, "development debug"},
      {"dev_inst_wind_down", DType::f4, "development debug"},
      {"dev_body_induction_x", DType::f4, "development debug"},
      {"dev_body_induction_y", DType::f4, "development debug"},
      {"dev_body_induction_z", DType::f4, "development debug"},
      {"dev_body_induction_error_x", DType::f4, "development debug"},
      {"dev_body_induction_error_y", DType::f4, "development debug"},
      {"dev_body_induction_error_z", DType::f4, "development debug"},
      {"dev_nav_ind_expected_north", DType::f4, "development debug"},
      {"dev_nav_ind_expected_east", DType::f4, "development debug"},
      {"dev_nav_ind_expected_down", DType::f4, "development debug"},
      {"dev_vario_wind_north", DType::f4, "development debug"},
      {"dev_vario_wind_east", DType::f4, "development debug"},
      {"dev_average_headwind", DType::f4, "development debug"},
      {"dev_average_crosswind", DType::f4, "development debug"},
      {"dev_inst_wind_corrected_north", DType::f4, "development debug"},
      {"dev_inst_wind_corrected_east", DType::f4, "development debug"},
      {"dev_q1_mag", DType::f4, "development debug"},
      {"dev_q2_mag", DType::f4, "development debug"},
      {"dev_q3_mag", DType::f4, "development debug"},
      {"dev_q4_mag", DType::f4, "development debug"},
      {"dev_roll_mag", DType::f4, "development debug"},
      {"dev_pitch_mag", DType::f4, "development debug"},
      {"dev_yaw_mag", DType::f4, "development debug"},
      {"dev_heading_difference", DType::f4, "development debug"},
      {"dev_nav_acc_mag_north", DType::f4, "development debug"},
      {"dev_nav_acc_mag_east", DType::f4, "development debug"},
      {"dev_nav_acc_mag_down", DType::f4, "development debug"},
      {"dev_nav_ind_mag_north", DType::f4, "development debug"},
      {"dev_nav_ind_mag_east", DType::f4, "development debug"},
      {"dev_nav_ind_mag_down", DType::f4, "development debug"},
      {"dev_speed_comp_1", DType::f4, "development debug"},
      {"dev_speed_comp_2", DType::f4, "development debug"},
      {"dev_speed_comp_3", DType::f4, "development debug"},
  };
  return v;
}

// Raw data sensor files without low-cost ins sensor
inline const FieldList& DataF37() {
  static const FieldList v = DataMeasurementBase() + FieldList{
      {"position_north", DType::f4, "position north"},
      {"position_east", DType::f4, "position east"},
      {"position_down", DType::f4, "position down"},
      {"velocity_north", DType::f4, "velocity world frame north"},
      {"velocity_east", DType::f4, "velocity world frame east"},
      {"velocity_down", DType::f4, "velocity world frame down"},
      {"acceleration_gnss_north", DType::f4, "gnss acceleration world frame north"},
      {"acceleration_gnss_east", DType::f4, "gnss acceleration world frame east"},
      {"acceleration_gnss_down", DType::f4, "not available always set to 0"},
      {"track_ground", DType::f4, "gnss based ground track"},
      {"speed_ground", DType::f4, "gnss based ground speed"},
      {"relpos_north", DType::f4, "relative position of 2nd GNSS antenna north"},
      {"relpos_east", DType::f4, "relative position of 2nd GNSS antenna east"},
      {"relpos_down", DType::f4, "relative position of 2nd GNSS antenna down"},
      {"rel_heading", DType::f4, "relative heading between GNSS antennas"},
      {"speed_accuracy", DType::f4, "GNSS speed accuracy"},
      {"latitude", DType::f8, "GNSS latitude"},
      {"longitude", DType::f8, "GNSS longitude"},
      {"year", DType::u1, "GNSS timestamp"},
      {"month", DType::u1, "GNSS timestamp"},
      {"day", DType::u1, "GNSS timestamp"},
      {"hour", DType::u1, "GNSS timestamp"},
      {"minute", DType::u1, "GNSS timestamp"},
      {"second", DType::u1, "GNSS timestamp"},
      {"sat_count", DType::u1, "Number of currently used GNSS satellites"},
      {"sat_fix_type", DType::u1, "GNSS fix bits: bit 0 fix, bit 1 D-GNSS heading (0 none, 1 fix, 3 fix + heading)"},
      {"nanoseconds", DType::i4, "GNSS timestamp"},
      {"geo_separation", DType::i2, "GNSS geoid separation"},
      {"dummy", DType::u2, "reserved"},
  };
  return v;
}

inline const FieldList& ProcessedDataCommon() {
  static const FieldList v = {
      {"ias", DType::f4, "indicated airspeed"},
      {"tas", DType::f4, "true airspeed"},
      {"vario_uncompensated", DType::f4, "uncompensated variometer signal"},
      {"vario", DType::f4, "speed compensated total energy variometer signal"},
      {"vario_pressure", DType::f4, "pneumatic variometer value"},
      {"speed_compensation_tas", DType::f4, "speed compensation true airspeed signal"},
      {"speed_compensation_ins", DType::f4, "speed compensation inertial navigation system signal"},
      {"vario_average", DType::f4, "averaged mean vario signal"},
      {"wind_north", DType::f4, "instant wind in north direction"},
      {"wind_east", DType::f4, "instant wind in east direction"},
      {"wind_down", DType::f4, "instant wind in down direction"},
      {"wind_average_north", DType::f4, "average wind in north direction"},
      {"wind_average_east", DType::f4, "average wind in east direction"},
      {"wind_average_down", DType::f4, "average wind in down direction"},
      {"circle_mode", DType::u4, "sensors operating mode: circling, straight or in between"},
      {"q0", DType::f4, "quaternion component 0"},
      {"q1", DType::f4, "quaternion component 1"},
      {"q2", DType::f4, "quaternion component 2"},
      {"q3", DType::f4, "quaternion component 3"},
      {"roll_angle", DType::f4, "roll angle"},
      {"pitch_angle", DType::f4, "pitch angle"},
      {"yaw_angle", DType::f4, "heading angle"},
      {"effective_acceleration_vertical", DType::f4, "vertical effective acceleration (gravitation removed)"},
      {"turn_rate", DType::f4, "turn yaw rotation rate"},
      {"slip_angle", DType::f4, "slip angle"},
      {"apparent_pitch_angle", DType::f4, "apparent pitch angle"},
      {"g_load", DType::f4, "total g load"},
      {"pressure_altitude", DType::f4, "pressure altitude above standard atmosphere"},
      {"air_density", DType::f4, "estimated air density"},
      {"magnetic_disturbance", DType::f4, "magnetic disturbance after applied calibration factors"},
      {"acceleration_north", DType::f4, "inertial acceleration world frame north"},
      {"acceleration_east", DType::f4, "inertial acceleration world frame east"},
      {"acceleration_down", DType::f4, "inertial acceleration world frame down"},
      {"magnetic_north", DType::f4, "magnetic induction in world frame north"},
      {"magnetic_east", DType::f4, "magnetic induction in world frame east"},
      {"magnetic_down", DType::f4, "magnetic induction in world frame down"},
      {"dev_nav_correction_north", DType::f4, "development debug"},
      {"dev_nav_correction_east", DType::f4, "development debug"},
      {"dev_nav_correction_down", DType::f4, "development debug"},
      {"dev_gyro_correction_front", DType::f4, "development debug"},
      {"dev_gyro_correction_right", DType::f4, "development debug"},
      {"dev_gyro_correction_down", DType::f4, "development debug"},
      {"dev_nav_acc_mag_north", DType::f4, "development debug"},
      {"dev_nav_acc_mag_east", DType::f4, "development debug"},
      {"dev_nav_acc_mag_down", DType::f4, "development debug"},
      {"dev_nav_ind_mag_north", DType::f4, "development debug"},
      {"dev_nav_ind_mag_east", DType::f4, "development debug"},
      {"dev_nav_ind_mag_down", DType::f4, "development debug"},
      {"dev_roll_mag", DType::f4, "development debug"},
      {"dev_pitch_mag", DType::f4, "development debug"},
      {"dev_yaw_mag", DType::f4, "development debug"},
      {"dev_q1_mag", DType::f4, "development debug"},
      {"dev_q2_mag", DType::f4, "development debug"},
      {"dev_q3_mag", DType::f4, "development debug"},
      {"dev_q4_mag", DType::f4, "development debug"},
      {"dev_acc_front", DType::f4, "development debug"},
      {"dev_acc_right", DType::f4, "development debug"},
      {"dev_acc_down", DType::f4, "development debug"},
      {"dev_gyro_front", DType::f4, "development debug"},
      {"dev_gyro_right", DType::f4, "development debug"},
      {"dev_gyro_down", DType::f4, "development debug"},
      {"dev_sat_ahrs_heading", DType::f4, "development debug"},
      {"dev_qff", DType::f4, "development debug"},
      {"dev_sat_fix_type_f", DType::f4, "development debug"},
      {"dev_inst_wind_north", DType::f4, "development debug"},
      {"dev_inst_wind_east", DType::f4, "development debug"},
      {"dev_average_headwind", DType::f4, "development debug"},
      {"dev_average_crosswind", DType::f4, "development debug"},
      {"dev_instance_wind_corrected_north", DType::f4, "development debug"},
      {"dev_instance_wind_corrected_east", DType::f4, "development debug"},
      {"dev_speed_comp_1", DType::f4, "development debug"},
      {"dev_speed_comp_2", DType::f4, "development debug"},
      {"dev_speed_comp_3", DType::f4, "development debug"},
  };
  return v;
}

// Format for old version v0.3.0 lib.
inline const FieldList& DataF120() {
  static const FieldList v = DataF37() + ProcessedDataCommon() + FieldList{
      {"dev_cross_acc_correction", DType::f4, "development debug"},
      {"dev_vario_wind_north", DType::f4, "development debug"},
      {"dev_vario_wind_east", DType::f4, "development debug"},
      {"dev_body_induction_x", DType::f4, "development debug"},
      {"dev_body_induction_y", DType::f4, "development debug"},
      {"dev_body_induction_z", DType::f4, "development debug"},
      {"dev_body_induction_error_x", DType::f4, "development debug"},
      {"dev_body_induction_error_y", DType::f4, "development debug"},
      {"dev_body_induction_error_z", DType::f4, "development debug"},
      {"dev_gyro_correction_power", DType::f4, "development debug"},
  };
  return v;
}

// Format for v0.5.0 lib.
inline const FieldList& DataF124() {
  static const FieldList v = DataMeasurementBase() + DataMeasurementExternalInduction() +
                             DataMeasurementCoordinates() + DataSystemState() +
                             DataSystemStateVector();
  return v;
}

// Field list without the named columns.
inline FieldList Without(const FieldList& fields, const std::unordered_set<std::string>& names) {
  FieldList v;
  for (const auto& f : fields)
    if (!names.count(f.name)) v.push_back(f);
  return v;
}

// Present state_vector_t (DEVELOPMENT_ADDITIONS): the v0.5.0 layout without the
// columns that are no longer filled, the circling-corrected wind replaced by the
// 100 Hz instant wind. DataF124() stays as it is for old .f124 files.
inline const FieldList& DataSystemStateVectorPresent() {
  static const FieldList v = [] {
    FieldList f = Without(DataSystemStateVector(),
        {"dev_cross_acc_correction", "dev_qff", "dev_sat_fix_type_f", "dev_heading_difference"});
    for (auto& field : f) {
      if (std::string(field.name) == "dev_inst_wind_corrected_north")
        field = {"dev_instant_wind_100hz_north", DType::f4, "instant wind @ 100 Hz: GNSS velocity - heading * TAS, north"};
      else if (std::string(field.name) == "dev_inst_wind_corrected_east")
        field = {"dev_instant_wind_100hz_east", DType::f4, "instant wind @ 100 Hz: GNSS velocity - heading * TAS, east"};
    }
    return f;
  }();
  return v;
}

// Records of the sensor_data_analyzer (before its own appended columns).
inline const FieldList& DataAnalyzer() {
  static const FieldList v = DataMeasurementBase() + DataMeasurementExternalInduction() +
                             DataMeasurementCoordinates() + DataSystemState() +
                             DataSystemStateVectorPresent();
  return v;
}

// ---------------------------------------------------------------------------
// Parquet schema construction
// ---------------------------------------------------------------------------

inline parquet::schema::NodePtr MakeColumn(const FieldDef& f) {
  using parquet::LogicalType;
  using parquet::Repetition;
  using parquet::Type;
  using parquet::schema::PrimitiveNode;

  switch (f.type) {
    case DType::f8:
      return PrimitiveNode::Make(f.name, Repetition::REQUIRED, Type::DOUBLE);
    case DType::f4:
      return PrimitiveNode::Make(f.name, Repetition::REQUIRED, Type::FLOAT);
    case DType::i4:
      return PrimitiveNode::Make(f.name, Repetition::REQUIRED, LogicalType::Int(32, true),
                                 Type::INT32);
    case DType::i2:
      return PrimitiveNode::Make(f.name, Repetition::REQUIRED, LogicalType::Int(16, true),
                                 Type::INT32);
    case DType::u1:
      return PrimitiveNode::Make(f.name, Repetition::REQUIRED, LogicalType::Int(8, false),
                                 Type::INT32);
    case DType::u2:
      return PrimitiveNode::Make(f.name, Repetition::REQUIRED, LogicalType::Int(16, false),
                                 Type::INT32);
    case DType::u4:
      return PrimitiveNode::Make(f.name, Repetition::REQUIRED, LogicalType::Int(32, false),
                                 Type::INT32);
  }
  throw std::invalid_argument("unknown larus dtype");
}

// Build the root GroupNode ("schema") for a field list.
inline std::shared_ptr<parquet::schema::GroupNode> MakeSchema(const FieldList& fields,
                                                              const std::string& root = "schema") {
  parquet::schema::NodeVector nodes;
  nodes.reserve(fields.size());
  std::unordered_set<std::string> seen;
  for (const auto& f : fields) {
    if (!seen.insert(f.name).second)
      throw std::invalid_argument(std::string("duplicate larus column: ") + f.name);
    nodes.push_back(MakeColumn(f));
  }
  return std::static_pointer_cast<parquet::schema::GroupNode>(
      parquet::schema::GroupNode::Make(root, parquet::Repetition::REQUIRED, nodes));
}

inline std::shared_ptr<parquet::schema::GroupNode> MakeF37Schema() { return MakeSchema(DataF37()); }
inline std::shared_ptr<parquet::schema::GroupNode> MakeF120Schema() { return MakeSchema(DataF120()); }
inline std::shared_ptr<parquet::schema::GroupNode> MakeF124Schema() { return MakeSchema(DataF124()); }

// Pick the field list from a file extension (".f37", ".f120", ".f124").
// ".lrsx" is a raw format with no fixed layout in the Python code: it is
// converted by the analyzer lib into ".f124" (v0.5.0) or ".f120" (v0.3.0).
inline const FieldList& FieldsForExtension(const std::string& ext) {
  if (ext == ".f37") return DataF37();
  if (ext == ".f120") return DataF120();
  if (ext == ".f124") return DataF124();
  throw std::invalid_argument("unsupported larus format: " + ext);
}

// Per-column descriptions + format name, for
// parquet::ParquetFileWriter::Open(sink, schema, props, metadata).
inline std::shared_ptr<const arrow::KeyValueMetadata> MakeDescriptionMetadata(
    const FieldList& fields, const std::string& format_name) {
  auto md = std::make_shared<arrow::KeyValueMetadata>();
  md->Append("larus.format", format_name);
  md->Append("larus.record_size", std::to_string(RecordSize(fields)));
  for (const auto& f : fields)
    md->Append(std::string("larus.description.") + f.name, f.description);
  return md;
}

}  // namespace larus




#endif /* PARQUET_LARUS_PARQUET_SCHEMA_H_ */
