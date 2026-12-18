// larus_to_parquet.cpp
//
// Example: convert a Larus binary log (.f37 / .f120 / .f124) to Parquet
// using the schema from larus_parquet_schema.h.
//
//   usage: larus_to_parquet <input.f124> <output.parquet>
//
// The binary file is a packed array of records (no padding), exactly like
// np.fromfile(file, dtype=np.dtype([...])) in larus_to_df.py, little-endian.

#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <vector>

#include <arrow/io/file.h>
#include <parquet/api/writer.h>

#include "larus_parquet_schema.h"

namespace {

template <typename T>
T Load(const uint8_t* p) {
  T v;
  std::memcpy(&v, p, sizeof(T));
  return v;
}

std::string Extension(const std::string& path) {
  auto pos = path.rfind('.');
  return pos == std::string::npos ? "" : path.substr(pos);
}

}  // namespace

int mach(int argc, char** argv)
{
  if (argc != 3) {
    std::cerr << "usage: " << argv[0] << " <input.f37|.f120|.f124> <output.parquet>\n";
    return 2;
  }
  const std::string in_path = argv[1], out_path = argv[2];
  const std::string ext = Extension(in_path);

  try {
    const larus::FieldList& fields = larus::FieldsForExtension(ext);
    const std::size_t rec = larus::RecordSize(fields);

    std::ifstream in(in_path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open " + in_path);
    std::vector<uint8_t> buf((std::istreambuf_iterator<char>(in)), {});
    const std::size_t rows = buf.size() / rec;
    if (buf.size() % rec != 0)
      std::cerr << "warning: " << buf.size() % rec << " trailing bytes ignored\n";

    // Byte offset of each column inside one record.
    std::vector<std::size_t> offset(fields.size());
    for (std::size_t i = 0, o = 0; i < fields.size(); ++i) {
      offset[i] = o;
      o += larus::ByteSize(fields[i].type);
    }

    auto schema = larus::MakeSchema(fields);
    auto props = parquet::WriterProperties::Builder().compression(parquet::Compression::SNAPPY)->build();
    auto metadata = larus::MakeDescriptionMetadata(fields, ext);

    std::shared_ptr<arrow::io::FileOutputStream> sink;
    PARQUET_ASSIGN_OR_THROW(sink, arrow::io::FileOutputStream::Open(out_path));
    auto writer = parquet::ParquetFileWriter::Open(sink, schema, props, metadata);

    constexpr std::size_t kRowGroup = 256 * 1024;
    std::vector<float> f4;
    std::vector<double> f8;
    std::vector<int32_t> i32;

    for (std::size_t start = 0; start < rows; start += kRowGroup) {
      const std::size_t n = std::min(kRowGroup, rows - start);
      parquet::RowGroupWriter* rg = writer->AppendRowGroup();

      for (std::size_t c = 0; c < fields.size(); ++c) {
        const uint8_t* base = buf.data() + start * rec + offset[c];
        auto* col = rg->NextColumn();

        switch (fields[c].type) {
          case larus::DType::f4:
            f4.resize(n);
            for (std::size_t r = 0; r < n; ++r) f4[r] = Load<float>(base + r * rec);
            static_cast<parquet::FloatWriter*>(col)->WriteBatch(n, nullptr, nullptr, f4.data());
            break;
          case larus::DType::f8:
            f8.resize(n);
            for (std::size_t r = 0; r < n; ++r) f8[r] = Load<double>(base + r * rec);
            static_cast<parquet::DoubleWriter*>(col)->WriteBatch(n, nullptr, nullptr, f8.data());
            break;
          default:  // all integer types are stored as INT32
            i32.resize(n);
            for (std::size_t r = 0; r < n; ++r) {
              const uint8_t* p = base + r * rec;
              switch (fields[c].type) {
                case larus::DType::u1: i32[r] = Load<uint8_t>(p); break;
                case larus::DType::u2: i32[r] = Load<uint16_t>(p); break;
                case larus::DType::i2: i32[r] = Load<int16_t>(p); break;
                case larus::DType::i4: i32[r] = Load<int32_t>(p); break;
                // UINT32 is stored as the same 32 bits in an INT32 column.
                case larus::DType::u4: i32[r] = static_cast<int32_t>(Load<uint32_t>(p)); break;
                default: break;
              }
            }
            static_cast<parquet::Int32Writer*>(col)->WriteBatch(n, nullptr, nullptr, i32.data());
            break;
        }
      }
    }
    writer->Close();
    PARQUET_THROW_NOT_OK(sink->Close());

    std::cout << "wrote " << rows << " rows x " << fields.size() << " columns to " << out_path << "\n";
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
