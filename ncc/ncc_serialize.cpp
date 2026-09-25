// ncc_serialize.cpp — 模型文件的读写（自研二进制格式，显式小端 + CRC32）
//
// 文件布局：
//   头 64 字节：magic(8) + formatVersion(4) + headerSize(4) + endianTag(4) + flags(4)
//               + chunkCount(4) + 预留(36)
//   随后是 chunk 序列，每个 chunk：chunkId(4) + chunkSize(4) + index(4) + crc32(4) + payload
//   chunk 类型：META(1) ANGL(1) PYRL(每层 1) STAT(每层 1) END!(1)
//
// 设计约束：
//   * 所有多字节字段显式按小端编码，与主机端序无关；
//   * 读端按 chunkSize 跳过未知 chunk，便于将来加字段；
//   * 逐项校验（层数、层号、尺寸、字节数、CRC），任何不符都抛 SerializeFormat。
#include "ncc_template.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace match {
namespace ncc {

namespace {

const char kMagic[8] = { 'F', 'N', 'C', 'C', 'N', 'C', 'M', '\x1A' };
const uint32_t kFormatVersion = 1u;
const uint32_t kHeaderSize = 64u;
const uint32_t kEndianTag = 0x01020304u;
const uint32_t kFlagScalarBinary64 = 0x1u;

const uint32_t kChunkMeta = 0x4D455441u;   // 'META'
const uint32_t kChunkAngl = 0x414E474Cu;   // 'ANGL'
const uint32_t kChunkPyrl = 0x5059524Cu;   // 'PYRL'
const uint32_t kChunkStat = 0x53544154u;   // 'STAT'
const uint32_t kChunkEnd = 0x454E4421u;    // 'END!'

const uint32_t kStatPayloadSize = 56u;

// ---------------- CRC32（IEEE 802.3） ----------------
uint32_t Crc32 (const void* pData, size_t nBytes, uint32_t uInit = 0xFFFFFFFFu)
{
	static uint32_t s_uTable[256];
	static bool s_bInit = false;
	if (!s_bInit)
	{
		for (uint32_t i = 0; i < 256; i++)
		{
			uint32_t c = i;
			for (int k = 0; k < 8; k++)
				c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
			s_uTable[i] = c;
		}
		s_bInit = true;
	}
	const unsigned char* p = (const unsigned char*)pData;
	uint32_t uCrc = uInit;
	for (size_t i = 0; i < nBytes; i++)
		uCrc = s_uTable[(uCrc ^ p[i]) & 0xFFu] ^ (uCrc >> 8);
	return uCrc;
}

// ---------------- 小端写入 ----------------
class CWriter
{
public:
	explicit CWriter (std::vector<unsigned char>& buf) : m_buf (buf) {}

	void U8 (unsigned char v) { m_buf.push_back (v); }
	void U32 (uint32_t v)
	{
		m_buf.push_back ((unsigned char)(v & 0xFFu));
		m_buf.push_back ((unsigned char)((v >> 8) & 0xFFu));
		m_buf.push_back ((unsigned char)((v >> 16) & 0xFFu));
		m_buf.push_back ((unsigned char)((v >> 24) & 0xFFu));
	}
	void I32 (int32_t v) { U32 ((uint32_t)v); }
	void F64 (double v)
	{
		uint64_t u = 0;
		memcpy (&u, &v, sizeof (u));
		U32 ((uint32_t)(u & 0xFFFFFFFFull));
		U32 ((uint32_t)(u >> 32));
	}
	void Bytes (const void* pData, size_t nBytes)
	{
		const unsigned char* p = (const unsigned char*)pData;
		m_buf.insert (m_buf.end (), p, p + nBytes);
	}
	size_t Size () const { return m_buf.size (); }

private:
	std::vector<unsigned char>& m_buf;
};

// ---------------- 小端读取 ----------------
class CReader
{
public:
	CReader (const std::vector<unsigned char>& buf) : m_buf (buf) {}

	bool Ensure (size_t nBytes) const { return m_uPos + nBytes <= m_buf.size (); }
	void Skip (size_t nBytes) { m_uPos += nBytes; }
	size_t Pos () const { return m_uPos; }

	unsigned char U8 ()
	{
		if (!Ensure (1)) throw NccException (ErrorCode::SerializeFormat, "model file truncated");
		return m_buf[m_uPos++];
	}
	uint32_t U32 ()
	{
		if (!Ensure (4)) throw NccException (ErrorCode::SerializeFormat, "model file truncated");
		uint32_t v = (uint32_t)m_buf[m_uPos] | ((uint32_t)m_buf[m_uPos + 1] << 8) |
			((uint32_t)m_buf[m_uPos + 2] << 16) | ((uint32_t)m_buf[m_uPos + 3] << 24);
		m_uPos += 4;
		return v;
	}
	int32_t I32 () { return (int32_t)U32 (); }
	double F64 ()
	{
		uint64_t lo = U32 (), hi = U32 ();
		uint64_t u = lo | (hi << 32);
		double v = 0;
		memcpy (&v, &u, sizeof (v));
		return v;
	}
	void Bytes (void* pDst, size_t nBytes)
	{
		if (!Ensure (nBytes)) throw NccException (ErrorCode::SerializeFormat, "model file truncated");
		memcpy (pDst, &m_buf[m_uPos], nBytes);
		m_uPos += nBytes;
	}

private:
	const std::vector<unsigned char>& m_buf;
	size_t m_uPos = 0;
};

uint32_t LoadU32 (const std::vector<unsigned char>& buf, size_t uOffset)
{
	if (uOffset + 4 > buf.size ())
		throw NccException (ErrorCode::SerializeFormat, "model file truncated (header)");
	return (uint32_t)buf[uOffset] | ((uint32_t)buf[uOffset + 1] << 8) |
		((uint32_t)buf[uOffset + 2] << 16) | ((uint32_t)buf[uOffset + 3] << 24);
}

bool ReadWholeFile (const std::string& strFileName, std::vector<unsigned char>* pbuf)
{
	FILE* pFile = nullptr;
#ifdef _MSC_VER
	if (fopen_s (&pFile, strFileName.c_str (), "rb") != 0)
		pFile = nullptr;
#else
	pFile = fopen (strFileName.c_str (), "rb");
#endif
	if (!pFile)
		return false;
	fseek (pFile, 0, SEEK_END);
	const long lSize = ftell (pFile);
	fseek (pFile, 0, SEEK_SET);
	if (lSize < 0)
	{
		fclose (pFile);
		return false;
	}
	pbuf->resize ((size_t)lSize);
	const size_t uRead = pbuf->empty () ? 0 : fread (pbuf->data (), 1, pbuf->size (), pFile);
	fclose (pFile);
	return uRead == pbuf->size ();
}

bool WriteWholeFile (const std::string& strFileName, const std::vector<unsigned char>& buf)
{
	FILE* pFile = nullptr;
#ifdef _MSC_VER
	if (fopen_s (&pFile, strFileName.c_str (), "wb") != 0)
		pFile = nullptr;
#else
	pFile = fopen (strFileName.c_str (), "wb");
#endif
	if (!pFile)
		return false;
	const size_t uWritten = buf.empty () ? 0 : fwrite (buf.data (), 1, buf.size (), pFile);
	fclose (pFile);
	return uWritten == buf.size ();
}

// ---------------- STAT chunk 的字节布局 ----------------
void WriteStatPayload (CWriter& w, const TemplateLevel& level)
{
	w.F64 (level.mean[0]); w.F64 (level.mean[1]); w.F64 (level.mean[2]); w.F64 (level.mean[3]);
	w.F64 (level.dNorm);
	w.F64 (level.dInvArea);
	w.U8 (level.bEqual1 ? 1u : 0u);
	for (int i = 0; i < 7; i++)
		w.U8 (0u);
}

void ReadStatPayload (CReader& r, TemplateLevel* pLevel)
{
	pLevel->mean[0] = r.F64 (); pLevel->mean[1] = r.F64 ();
	pLevel->mean[2] = r.F64 (); pLevel->mean[3] = r.F64 ();
	pLevel->dNorm = r.F64 ();
	pLevel->dInvArea = r.F64 ();
	pLevel->bEqual1 = (r.U8 () != 0);
	for (int i = 0; i < 7; i++)
		r.U8 ();
}

} // anonymous namespace

void TemplateModel::Save (const std::string& strFileName) const
{
	if (!m_bLearned || m_vecLevel.empty ())
		throw NccException (ErrorCode::NotLearned, "Save: model is not learned");

	std::vector<unsigned char> buf;
	buf.reserve (64 + m_vecLevel.size () * 1024);
	CWriter w (buf);

	// ---- 文件头（预留 36 字节，直接放好再回填 chunkCount） ----
	w.Bytes (kMagic, sizeof (kMagic));
	w.U32 (kFormatVersion);
	w.U32 (kHeaderSize);
	w.U32 (kEndianTag);
	w.U32 (kFlagScalarBinary64);
	const size_t uChunkCountPos = w.Size ();
	w.U32 (0u);
	for (int i = 0; i < 36; i++)
		w.U8 (0u);
	if (w.Size () != kHeaderSize)
		throw NccException (ErrorCode::Internal, "Save: header size mismatch");

	uint32_t uChunkCount = 0;

	// ---- META ----
	{
		std::vector<unsigned char> payload;
		CWriter pw (payload);
		pw.I32 (m_params.iMinReduceArea);
		pw.I32 (m_params.iNumLevels);
		pw.I32 (m_iBorderColor);
		pw.U32 ((uint32_t)m_vecLevel.size ());   // 实际层数（iNumLevels 为 -1(自动) 时据此校验）
		pw.U32 ((uint32_t)m_params.metric);
		pw.U32 ((uint32_t)Level0Size ().width);
		pw.U32 ((uint32_t)Level0Size ().height);
		pw.U32 (0u);   // originRow（模板域被裁剪时使用，当前恒为 0）
		pw.U32 (0u);   // originCol
		pw.F64 (m_params.dAngleStepDeg);
		pw.F64 (m_params.dAngleStartDeg);
		pw.F64 (m_params.dAngleExtentDeg);

		const size_t uChunkStart = w.Size ();
		w.U32 (kChunkMeta);
		w.U32 ((uint32_t)payload.size ());
		w.U32 (0u);
		w.U32 (0u);                          // 占位，回填 CRC
		w.Bytes (payload.data (), payload.size ());
		const uint32_t uCrc = Crc32 (payload.data (), payload.size ());
		const size_t uBack = uChunkStart + 12;
		buf[uBack] = (unsigned char)(uCrc & 0xFFu);
		buf[uBack + 1] = (unsigned char)((uCrc >> 8) & 0xFFu);
		buf[uBack + 2] = (unsigned char)((uCrc >> 16) & 0xFFu);
		buf[uBack + 3] = (unsigned char)((uCrc >> 24) & 0xFFu);
		uChunkCount++;
	}

	// ---- ANGL（角度栅格：当前只持久化训练参数，不存放预旋转模板） ----
	{
		std::vector<unsigned char> payload;
		CWriter pw (payload);
		pw.I32 (0);                          // count = 0：本项目在搜索时旋转搜索图，无需预存栅格
		const size_t uChunkStart = w.Size ();
		w.U32 (kChunkAngl);
		w.U32 ((uint32_t)payload.size ());
		w.U32 (0u);
		w.U32 (0u);
		w.Bytes (payload.data (), payload.size ());
		const uint32_t uCrc = Crc32 (payload.data (), payload.size ());
		const size_t uBack = uChunkStart + 12;
		buf[uBack] = (unsigned char)(uCrc & 0xFFu);
		buf[uBack + 1] = (unsigned char)((uCrc >> 8) & 0xFFu);
		buf[uBack + 2] = (unsigned char)((uCrc >> 16) & 0xFFu);
		buf[uBack + 3] = (unsigned char)((uCrc >> 24) & 0xFFu);
		uChunkCount++;
	}

	// ---- PYRL / STAT（逐层） ----
	for (int i = 0; i < (int)m_vecLevel.size (); i++)
	{
		const TemplateLevel& level = m_vecLevel[i];
		if (level.matPyr.empty ())
			throw NccException (ErrorCode::NotLearned, "Save: empty pyramid level");

		cv::Mat matCont = level.matPyr.isContinuous () ? level.matPyr : level.matPyr.clone ();

		std::vector<unsigned char> payload;
		CWriter pw (payload);
		pw.U32 ((uint32_t)matCont.rows);
		pw.U32 ((uint32_t)matCont.cols);
		pw.U32 ((uint32_t)matCont.type ());
		pw.U32 ((uint32_t)(matCont.cols * matCont.elemSize1 () * matCont.channels ()));
		pw.Bytes (matCont.data, (size_t)matCont.rows * matCont.cols * matCont.elemSize1 () * matCont.channels ());

		const size_t uChunkStart = w.Size ();
		w.U32 (kChunkPyrl);
		w.U32 ((uint32_t)payload.size ());
		w.U32 ((uint32_t)i);
		w.U32 (0u);
		w.Bytes (payload.data (), payload.size ());
		const uint32_t uCrc = Crc32 (payload.data (), payload.size ());
		const size_t uBack = uChunkStart + 12;
		buf[uBack] = (unsigned char)(uCrc & 0xFFu);
		buf[uBack + 1] = (unsigned char)((uCrc >> 8) & 0xFFu);
		buf[uBack + 2] = (unsigned char)((uCrc >> 16) & 0xFFu);
		buf[uBack + 3] = (unsigned char)((uCrc >> 24) & 0xFFu);
		uChunkCount++;

		// STAT
		std::vector<unsigned char> statPayload;
		CWriter sw (statPayload);
		WriteStatPayload (sw, level);
		const size_t uStatStart = w.Size ();
		w.U32 (kChunkStat);
		w.U32 ((uint32_t)statPayload.size ());
		w.U32 ((uint32_t)i);
		w.U32 (0u);
		w.Bytes (statPayload.data (), statPayload.size ());
		const uint32_t uStatCrc = Crc32 (statPayload.data (), statPayload.size ());
		const size_t uStatBack = uStatStart + 12;
		buf[uStatBack] = (unsigned char)(uStatCrc & 0xFFu);
		buf[uStatBack + 1] = (unsigned char)((uStatCrc >> 8) & 0xFFu);
		buf[uStatBack + 2] = (unsigned char)((uStatCrc >> 16) & 0xFFu);
		buf[uStatBack + 3] = (unsigned char)((uStatCrc >> 24) & 0xFFu);
		uChunkCount++;
	}

	// 回填文件头的 chunkCount（必须在计算文件 CRC 之前完成，
	// 否则 CRC 覆盖的字节与最终文件不一致）
	{
		const uint32_t uTotal = (uint32_t)(m_vecLevel.size () * 2 + 3);
		buf[uChunkCountPos] = (unsigned char)(uTotal & 0xFFu);
		buf[uChunkCountPos + 1] = (unsigned char)((uTotal >> 8) & 0xFFu);
		buf[uChunkCountPos + 2] = (unsigned char)((uTotal >> 16) & 0xFFu);
		buf[uChunkCountPos + 3] = (unsigned char)((uTotal >> 24) & 0xFFu);
	}

	// ---- END!（chunk 总数 + 到此为止的文件 CRC） ----
	const uint32_t uFileCrc = Crc32 (buf.data (), buf.size ());
	{
		std::vector<unsigned char> payload;
		CWriter pw (payload);
		pw.U32 (uChunkCount + 1);
		pw.U32 (uFileCrc);
		const size_t uChunkStart = w.Size ();
		w.U32 (kChunkEnd);
		w.U32 ((uint32_t)payload.size ());
		w.U32 (0u);
		w.U32 (0u);
		w.Bytes (payload.data (), payload.size ());
		const uint32_t uCrc = Crc32 (payload.data (), payload.size ());
		const size_t uBack = uChunkStart + 12;
		buf[uBack] = (unsigned char)(uCrc & 0xFFu);
		buf[uBack + 1] = (unsigned char)((uCrc >> 8) & 0xFFu);
		buf[uBack + 2] = (unsigned char)((uCrc >> 16) & 0xFFu);
		buf[uBack + 3] = (unsigned char)((uCrc >> 24) & 0xFFu);
	}

	if (!WriteWholeFile (strFileName, buf))
		throw NccException (ErrorCode::IoError, "Save: cannot write file: " + strFileName);
}

void TemplateModel::Load (const std::string& strFileName)
{
	std::vector<unsigned char> buf;
	if (!ReadWholeFile (strFileName, &buf))
		throw NccException (ErrorCode::IoError, "Load: cannot read file: " + strFileName);
	if (buf.size () < kHeaderSize)
		throw NccException (ErrorCode::SerializeFormat, "Load: file too small: " + strFileName);

	if (memcmp (buf.data (), kMagic, sizeof (kMagic)) != 0)
		throw NccException (ErrorCode::SerializeFormat, "Load: bad magic (not an ncc model file): " + strFileName);

	CReader r (buf);
	r.Skip (sizeof (kMagic));
	const uint32_t uVersion = r.U32 ();
	const uint32_t uHeaderSize = r.U32 ();
	const uint32_t uEndian = r.U32 ();
	const uint32_t uFlags = r.U32 ();
	const uint32_t uChunkCount = r.U32 ();

	if (uVersion > kFormatVersion)
		throw NccException (ErrorCode::SerializeVersion,
			"Load: file version " + std::to_string (uVersion) + " is newer than supported " +
			std::to_string (kFormatVersion));
	if (uEndian != kEndianTag)
		throw NccException (ErrorCode::SerializeFormat, "Load: endian tag mismatch");
	if (uHeaderSize < kHeaderSize || uHeaderSize > buf.size ())
		throw NccException (ErrorCode::SerializeFormat, "Load: bad header size");
	(void)uFlags;
	(void)uChunkCount;

	r.Skip (uHeaderSize - r.Pos ());   // 跳过预留字段，定位到第一个 chunk

	// 先解析到临时对象，全部成功后再替换当前模型（避免半成品状态）
	std::vector<TemplateLevel> vecLevel;
	LearnParams params;
	int iBorderColor = 0;
	int iTemplW = 0, iTemplH = 0;
	int iLevelCount = 0;
	uint32_t uSeenChunks = 0;
	bool bSeenMeta = false, bSeenEnd = false;

	while (true)
	{
		if (!r.Ensure (16))
			throw NccException (ErrorCode::SerializeFormat, "Load: chunk stream ended unexpectedly");

		const uint32_t uChunkId = r.U32 ();
		const uint32_t uChunkSize = r.U32 ();
		const uint32_t uIndex = r.U32 ();
		const uint32_t uCrc = r.U32 ();
		if (!r.Ensure (uChunkSize))
			throw NccException (ErrorCode::SerializeFormat, "Load: chunk payload truncated");

		const size_t uPayloadPos = r.Pos ();
		if (Crc32 (&buf[uPayloadPos], uChunkSize) != uCrc)
			throw NccException (ErrorCode::SerializeFormat, "Load: chunk CRC mismatch");

		uSeenChunks++;

		if (uChunkId == kChunkMeta)
		{
			params.iMinReduceArea = r.I32 ();
			params.iNumLevels = r.I32 ();
			iBorderColor = r.I32 ();
			iLevelCount = (int)r.U32 ();
			params.metric = (Polarity)r.U32 ();
			iTemplW = (int)r.U32 ();
			iTemplH = (int)r.U32 ();
			r.U32 ();   // originRow
			r.U32 ();   // originCol
			params.dAngleStepDeg = r.F64 ();
			params.dAngleStartDeg = r.F64 ();
			params.dAngleExtentDeg = r.F64 ();
			bSeenMeta = true;
		}
		else if (uChunkId == kChunkAngl)
		{
			const int iCount = r.I32 ();
			for (int i = 0; i < iCount; i++)
				r.F64 ();
		}
		else if (uChunkId == kChunkPyrl)
		{
			const uint32_t uRows = r.U32 ();
			const uint32_t uCols = r.U32 ();
			const uint32_t uType = r.U32 ();
			const uint32_t uRowBytes = r.U32 ();
			if (uIndex != vecLevel.size ())
				throw NccException (ErrorCode::SerializeFormat, "Load: pyramid level index out of order");
			if (uType != (uint32_t)CV_8UC1)
				throw NccException (ErrorCode::SerializeFormat, "Load: unsupported pyramid pixel type");
			if (uRows == 0 || uCols == 0 || uRowBytes != uCols)
				throw NccException (ErrorCode::SerializeFormat, "Load: invalid pyramid level geometry");

			TemplateLevel level;
			level.matPyr.create ((int)uRows, (int)uCols, CV_8UC1);
			r.Bytes (level.matPyr.data, (size_t)uRows * uRowBytes);
			vecLevel.push_back (level);
		}
		else if (uChunkId == kChunkStat)
		{
			if (uIndex >= vecLevel.size ())
				throw NccException (ErrorCode::SerializeFormat, "Load: STAT before its PYRL chunk");
			if (uChunkSize != kStatPayloadSize)
				throw NccException (ErrorCode::SerializeFormat, "Load: unexpected STAT chunk size");
			ReadStatPayload (r, &vecLevel[uIndex]);
		}
		else if (uChunkId == kChunkEnd)
		{
			const uint32_t uChunks = r.U32 ();
			const uint32_t uFileCrc = r.U32 ();
			if (uChunks != uSeenChunks)
				throw NccException (ErrorCode::SerializeFormat, "Load: chunk count mismatch");
			if (Crc32 (buf.data (), uPayloadPos - 16) != uFileCrc)
				throw NccException (ErrorCode::SerializeFormat, "Load: file CRC mismatch");
			bSeenEnd = true;
			break;
		}
		else
		{
			r.Skip (uChunkSize);   // 未知 chunk：跳过（向后兼容）
		}

		// 非 END 分支：跳过 payload 剩余部分
		if (uChunkId != kChunkEnd)
			r.Skip (uChunkSize - (r.Pos () - uPayloadPos));
	}

	if (!bSeenMeta)
		throw NccException (ErrorCode::SerializeFormat, "Load: missing META chunk");
	if (!bSeenEnd)
		throw NccException (ErrorCode::SerializeFormat, "Load: missing END chunk");
	if (vecLevel.empty ())
		throw NccException (ErrorCode::SerializeFormat, "Load: no pyramid levels");
	if (iLevelCount <= 0 || (int)vecLevel.size () != iLevelCount)
		throw NccException (ErrorCode::SerializeFormat, "Load: pyramid level count != META level count");
	if ((int)vecLevel[0].matPyr.cols != iTemplW || (int)vecLevel[0].matPyr.rows != iTemplH)
		throw NccException (ErrorCode::SerializeFormat, "Load: level 0 size != META template size");

	// 通过校验，替换当前模型
	m_vecLevel = std::move (vecLevel);
	m_params = params;
	m_iBorderColor = iBorderColor;
	m_bLearned = true;
}

} // namespace ncc
} // namespace match
