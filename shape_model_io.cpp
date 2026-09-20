// Shape model 的自定义二进制格式。
//
// WriteShapeModel / ReadShapeModel（文件）与 SerializeShapeModel /
// DeserializeShapeModel（内存）共用同一份字节流实现，所以两者可以互相替换：
// 写出的文件内容与 SerializeShapeModel 得到的内存字节完全一致。
//
// 与仓库原有的 cv::FileStorage 方案相比，这个格式把三样东西显式存了下来：
//   - 每个特征点的 theta（gradient orientation），Feature::write 是丢掉的
//   - 每个模板的相对角度（角度表），原来单独存在另一个 YAML 里，容易不同步
//   - weak / strong / num_features 训练参数，Detector::read 不会回读它们
// 于是模型文件是自包含的：拷一个 .sbm 到别的机器也能直接 FindShapeModel。
//
// 字节序：小端（x86/ARM 均为小端），float 按 IEEE754 逐字节写。

#include "shape_model_internal.h"

#include <cstdint>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace shape_based_matching {
namespace detail {

namespace {

const char kMagic[8] = { 'S', 'B', 'M', 'S', 'H', 'A', 'P', '\0' };
const uint16_t kVersionMajor = 1;
const uint16_t kVersionMinor = 0;
const uint32_t kHeaderSize = 64;
const uint32_t kFlagCrc32 = 0x1;

const int kMaxLevelsOnRead = 8;
const int kMaxTemplatesOnRead = 1000000;
const int kMaxFeaturesOnRead = 10000000;
const int kMaxNameLenOnRead = 256;

// ---------------------------------------------------------------- CRC32

uint32_t crc32(const uint8_t* data, size_t size)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < size; ++i)
    {
        crc ^= data[i];
        for (int k = 0; k < 8; ++k)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return crc ^ 0xFFFFFFFFu;
}

// ---------------------------------------------------------------- 写入

class ByteWriter
{
public:
    explicit ByteWriter(std::string& out) : out_(out) {}

    void u8(uint8_t v) { out_.push_back(static_cast<char>(v)); }
    void u16(uint16_t v) { raw(&v, 2); }
    void u32(uint32_t v) { raw(&v, 4); }
    void i32(int32_t v) { raw(&v, 4); }
    void f32(float v) { raw(&v, 4); }
    void raw(const void* p, size_t n) { out_.append(static_cast<const char*>(p), n); }
    size_t size() const { return out_.size(); }

private:
    std::string& out_;
};

// ---------------------------------------------------------------- 读取

class ByteReader
{
public:
    ByteReader(const char* data, size_t size) : start_(data), p_(data), end_(data + size) {}

    bool has(size_t n) const { return static_cast<size_t>(end_ - p_) >= n; }
    size_t offset() const { return static_cast<size_t>(p_ - start_); }

    uint8_t u8()
    {
        need(1);
        return static_cast<uint8_t>(*p_++);
    }
    uint16_t u16()
    {
        need(2);
        uint16_t v;
        std::memcpy(&v, p_, 2);
        p_ += 2;
        return v;
    }
    uint32_t u32()
    {
        need(4);
        uint32_t v;
        std::memcpy(&v, p_, 4);
        p_ += 4;
        return v;
    }
    int32_t i32() { return static_cast<int32_t>(u32()); }
    float f32()
    {
        need(4);
        float v;
        std::memcpy(&v, p_, 4);
        p_ += 4;
        return v;
    }
    void raw(void* dst, size_t n)
    {
        need(n);
        std::memcpy(dst, p_, n);
        p_ += n;
    }

    const char* cur() const { return p_; }
    void skip(size_t n) { need(n); p_ += n; }

private:
    void need(size_t n) const
    {
        if (static_cast<size_t>(end_ - p_) < n)
            throw std::runtime_error("shape_model: model file is truncated");
    }

    const char* start_ = nullptr;
    const char* p_ = nullptr;
    const char* end_ = nullptr;
};

} // namespace

// ---------------------------------------------------------------- 写出

void writeModelBytes(const Model& model, std::string& out)
{
    if (model.detector == NULL)
        throw std::runtime_error("shape_model: model has no detector");

    std::string payload;
    ByteWriter pw(payload);

    pw.i32(static_cast<int32_t>(model.class_id.size()));
    pw.raw(model.class_id.data(), model.class_id.size());

    pw.i32(static_cast<int32_t>(model.T.size()));
    for (size_t i = 0; i < model.T.size(); ++i)
        pw.i32(model.T[i]);

    for (size_t t = 0; t < model.angles_deg.size(); ++t)
    {
        const std::vector<line2Dup::Template>& tp =
            model.detector->getTemplates(model.class_id, static_cast<int>(t));

        pw.i32(static_cast<int32_t>(t));
        pw.f32(model.angles_deg[t]);
        pw.i32(static_cast<int32_t>(tp.size()));
        for (size_t l = 0; l < tp.size(); ++l)
        {
            const line2Dup::Template& templ = tp[l];
            pw.i32(templ.width);
            pw.i32(templ.height);
            pw.i32(templ.tl_x);
            pw.i32(templ.tl_y);
            pw.i32(templ.pyramid_level);
            pw.i32(static_cast<int32_t>(templ.features.size()));
            for (size_t f = 0; f < templ.features.size(); ++f)
            {
                const line2Dup::Feature& feat = templ.features[f];
                pw.i32(feat.x);
                pw.i32(feat.y);
                pw.i32(feat.label);
                pw.f32(feat.theta);
            }
        }
    }

    const uint32_t crc = crc32(reinterpret_cast<const uint8_t*>(payload.data()), payload.size());

    out.clear();
    out.reserve(kHeaderSize + payload.size() + 4);
    ByteWriter w(out);

    w.raw(kMagic, sizeof(kMagic));
    w.u16(kVersionMajor);
    w.u16(kVersionMinor);
    w.u32(kFlagCrc32);
    w.u32(kHeaderSize);
    w.i32(model.pyramid_levels);
    w.f32(model.weak);
    w.f32(model.strong);
    w.i32(model.num_features);
    w.f32(static_cast<float>(model.angle_step_deg));
    w.i32(static_cast<int32_t>(model.angles_deg.size()));
    w.i32(model.train_width);
    w.i32(model.train_height);
    w.u32(crc);
    w.u32(static_cast<uint32_t>(payload.size()));
    w.u32(0);   // reserved

    if (w.size() != kHeaderSize)
        throw std::runtime_error("shape_model: internal error, header size mismatch");

    w.raw(payload.data(), payload.size());
    w.u32(crc);
}

// ---------------------------------------------------------------- 读入

std::shared_ptr<Model> readModelBytes(const char* data, size_t size)
{
    if (data == NULL || size < kHeaderSize)
        throw std::runtime_error("shape_model: model stream is too short");

    ByteReader r(data, size);

    char magic[8];
    r.raw(magic, sizeof(magic));
    if (std::memcmp(magic, kMagic, sizeof(kMagic)) != 0)
        throw std::runtime_error("shape_model: bad magic, not a shape model file");

    const uint16_t version_major = r.u16();
    r.u16();   // minor，向上兼容，忽略
    if (version_major != kVersionMajor)
        throw std::runtime_error("shape_model: unsupported model version " +
                                 std::to_string(version_major));

    const uint32_t flags = r.u32();
    const uint32_t header_size = r.u32();
    if (header_size != kHeaderSize)
        throw std::runtime_error("shape_model: unexpected header size");

    std::shared_ptr<Model> model(new Model);
    model->pyramid_levels = r.i32();
    model->weak = r.f32();
    model->strong = r.f32();
    model->num_features = r.i32();
    model->angle_step_deg = r.f32();
    const int32_t num_templates = r.i32();
    model->train_width = r.i32();
    model->train_height = r.i32();
    const uint32_t crc_stored = r.u32();
    const uint32_t payload_size = r.u32();
    r.u32();   // reserved

    if (model->pyramid_levels < 1 || model->pyramid_levels > kMaxLevelsOnRead)
        throw std::runtime_error("shape_model: invalid pyramid level count");
    if (model->num_features < 1 || model->num_features > 8191)
        throw std::runtime_error("shape_model: invalid feature count per level");
    if (model->train_width <= 0 || model->train_height <= 0)
        throw std::runtime_error("shape_model: invalid training image size");
    if (num_templates < 1 || num_templates > kMaxTemplatesOnRead)
        throw std::runtime_error("shape_model: invalid template count");
    if (!r.has(payload_size) || r.offset() + payload_size > size)
        throw std::runtime_error("shape_model: model stream is truncated");

    const char* payload = r.cur();
    if ((flags & kFlagCrc32) != 0)
    {
        if (!r.has(payload_size + 4))
            throw std::runtime_error("shape_model: model stream is truncated");
        const uint32_t crc = crc32(reinterpret_cast<const uint8_t*>(payload), payload_size);
        if (crc != crc_stored)
            throw std::runtime_error("shape_model: checksum mismatch, model stream is corrupted");
    }

    ByteReader p(payload, payload_size);

    const int32_t name_len = p.i32();
    if (name_len < 0 || name_len > kMaxNameLenOnRead)
        throw std::runtime_error("shape_model: invalid class name length");
    std::string name(static_cast<size_t>(name_len), '\0');
    if (name_len > 0)
        p.raw(&name[0], static_cast<size_t>(name_len));
    model->class_id = name.empty() ? "shape_model" : name;

    const int32_t T_size = p.i32();
    if (T_size != model->pyramid_levels)
        throw std::runtime_error("shape_model: T table size does not match level count");
    model->T.resize(static_cast<size_t>(T_size));
    for (int32_t i = 0; i < T_size; ++i)
    {
        model->T[i] = p.i32();
        if (model->T[i] <= 0)
            throw std::runtime_error("shape_model: invalid pyramid stride");
    }

    model->detector = std::make_shared<line2Dup::Detector>(
        model->num_features, model->T, model->weak, model->strong);

    model->angles_deg.reserve(static_cast<size_t>(num_templates));
    for (int32_t t = 0; t < num_templates; ++t)
    {
        const int32_t template_id = p.i32();
        if (template_id != t)
            throw std::runtime_error("shape_model: template ids are not consecutive");
        model->angles_deg.push_back(p.f32());

        const int32_t level_count = p.i32();
        if (level_count != model->pyramid_levels)
            throw std::runtime_error("shape_model: template level count mismatch");

        std::vector<line2Dup::Template> levels(static_cast<size_t>(level_count));
        for (int32_t l = 0; l < level_count; ++l)
        {
            line2Dup::Template& templ = levels[static_cast<size_t>(l)];
            templ.width = p.i32();
            templ.height = p.i32();
            templ.tl_x = p.i32();
            templ.tl_y = p.i32();
            templ.pyramid_level = p.i32();

            const int32_t feature_count = p.i32();
            if (feature_count < 0 || feature_count > kMaxFeaturesOnRead)
                throw std::runtime_error("shape_model: invalid feature count");

            templ.features.resize(static_cast<size_t>(feature_count));
            for (int32_t f = 0; f < feature_count; ++f)
            {
                line2Dup::Feature& feat = templ.features[static_cast<size_t>(f)];
                feat.x = p.i32();
                feat.y = p.i32();
                feat.label = p.i32();
                feat.theta = p.f32();
            }
        }

        model->detector->importTemplate(model->class_id, std::move(levels));
    }

    return model;
}

} // namespace detail

// ---------------------------------------------------------------- 公开接口

void WriteShapeModel(ShapeModelID ModelID, const std::string& FileName)
{
    if (FileName.empty())
        throw std::invalid_argument("WriteShapeModel: FileName must not be empty");

    const std::shared_ptr<detail::Model> model = detail::findModel(ModelID);

    std::string bytes;
    detail::writeModelBytes(*model, bytes);

    std::ofstream out(FileName.c_str(), std::ios::binary | std::ios::trunc);
    if (!out)
        throw std::runtime_error("WriteShapeModel: cannot open file for writing: " + FileName);
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    if (!out)
        throw std::runtime_error("WriteShapeModel: failed to write file: " + FileName);
}

void ReadShapeModel(const std::string& FileName, ShapeModelID* ModelID)
{
    if (ModelID == NULL)
        throw std::invalid_argument("ReadShapeModel: ModelID must not be null");
    *ModelID = kInvalidModelID;
    if (FileName.empty())
        throw std::invalid_argument("ReadShapeModel: FileName must not be empty");

    std::ifstream in(FileName.c_str(), std::ios::binary);
    if (!in)
        throw std::runtime_error("ReadShapeModel: cannot open file: " + FileName);

    std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (!in.good() && !in.eof())
        throw std::runtime_error("ReadShapeModel: failed to read file: " + FileName);

    const std::shared_ptr<detail::Model> model = detail::readModelBytes(bytes.data(), bytes.size());
    *ModelID = detail::registerModel(model);
}

void SerializeShapeModel(ShapeModelID ModelID, std::string* SerializedItem)
{
    if (SerializedItem == NULL)
        throw std::invalid_argument("SerializeShapeModel: SerializedItem must not be null");
    SerializedItem->clear();

    const std::shared_ptr<detail::Model> model = detail::findModel(ModelID);
    detail::writeModelBytes(*model, *SerializedItem);
}

void DeserializeShapeModel(const std::string& SerializedItem, ShapeModelID* ModelID)
{
    if (ModelID == NULL)
        throw std::invalid_argument("DeserializeShapeModel: ModelID must not be null");
    *ModelID = kInvalidModelID;

    const std::shared_ptr<detail::Model> model =
        detail::readModelBytes(SerializedItem.data(), SerializedItem.size());
    *ModelID = detail::registerModel(model);
}

} // namespace shape_based_matching
