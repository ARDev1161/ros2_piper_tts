#include "ros2_piper_tts/wav_writer.hpp"

#include <filesystem>

namespace ros2_piper_tts {

namespace {

void WriteLE16(std::fstream& stream, uint16_t value) {
  char bytes[2];
  bytes[0] = static_cast<char>(value & 0xFF);
  bytes[1] = static_cast<char>((value >> 8) & 0xFF);
  stream.write(bytes, sizeof(bytes));
}

void WriteLE32(std::fstream& stream, uint32_t value) {
  char bytes[4];
  bytes[0] = static_cast<char>(value & 0xFF);
  bytes[1] = static_cast<char>((value >> 8) & 0xFF);
  bytes[2] = static_cast<char>((value >> 16) & 0xFF);
  bytes[3] = static_cast<char>((value >> 24) & 0xFF);
  stream.write(bytes, sizeof(bytes));
}

}  // namespace

WavWriter::~WavWriter() {
  std::string error;
  Close(&error);
}

bool WavWriter::Open(const std::string& path,
                     uint32_t sample_rate,
                     AudioFormat format,
                     std::string* error) {
  if (stream_.is_open()) {
    if (error) {
      *error = "WAV writer already open";
    }
    return false;
  }

  std::filesystem::path file_path(path);
  if (file_path.has_parent_path()) {
    std::filesystem::create_directories(file_path.parent_path());
  }

  stream_.open(path, std::ios::binary | std::ios::in | std::ios::out | std::ios::trunc);
  if (!stream_.is_open()) {
    if (error) {
      *error = "Failed to open WAV file: " + path;
    }
    return false;
  }

  sample_rate_ = sample_rate;
  format_ = format;
  total_samples_ = 0;
  data_bytes_ = 0;

  return WriteHeaderPlaceholder(error);
}

bool WavWriter::Write(const SerializedAudio& audio, std::string* error) {
  if (!stream_.is_open()) {
    if (error) {
      *error = "WAV writer not open";
    }
    return false;
  }

  if (audio.format != format_) {
    if (error) {
      *error = "Audio format mismatch for WAV writer";
    }
    return false;
  }

  if (audio.data.empty()) {
    return true;
  }

  stream_.write(reinterpret_cast<const char*>(audio.data.data()),
                static_cast<std::streamsize>(audio.data.size()));
  if (!stream_) {
    if (error) {
      *error = "Failed to write WAV samples";
    }
    return false;
  }

  const uint32_t bytes_per_sample = BitsPerSample(format_) / 8;
  total_samples_ += static_cast<uint32_t>(audio.data.size() / bytes_per_sample);
  data_bytes_ += static_cast<uint32_t>(audio.data.size());
  return true;
}

bool WavWriter::Close(std::string* error) {
  if (!stream_.is_open()) {
    return true;
  }

  if (!FinalizeHeader(error)) {
    stream_.close();
    return false;
  }

  stream_.close();
  return true;
}

bool WavWriter::WriteHeaderPlaceholder(std::string* error) {
  if (!stream_.is_open()) {
    if (error) {
      *error = "WAV stream not open";
    }
    return false;
  }

  stream_.seekp(0, std::ios::beg);

  stream_.write("RIFF", 4);
  WriteLE32(stream_, 0);
  stream_.write("WAVE", 4);

  stream_.write("fmt ", 4);
  WriteLE32(stream_, 16);
  WriteLE16(stream_, FormatCode(format_));
  WriteLE16(stream_, 1);
  WriteLE32(stream_, sample_rate_);

  const uint16_t bits_per_sample = BitsPerSample(format_);
  const uint16_t block_align = bits_per_sample / 8;
  const uint32_t byte_rate = sample_rate_ * block_align;

  WriteLE32(stream_, byte_rate);
  WriteLE16(stream_, block_align);
  WriteLE16(stream_, bits_per_sample);

  stream_.write("data", 4);
  WriteLE32(stream_, 0);

  if (!stream_) {
    if (error) {
      *error = "Failed to write WAV header";
    }
    return false;
  }

  return true;
}

bool WavWriter::FinalizeHeader(std::string* error) {
  if (!stream_.is_open()) {
    if (error) {
      *error = "WAV stream not open";
    }
    return false;
  }

  stream_.seekp(4, std::ios::beg);
  WriteLE32(stream_, 36 + data_bytes_);

  stream_.seekp(40, std::ios::beg);
  WriteLE32(stream_, data_bytes_);

  if (!stream_) {
    if (error) {
      *error = "Failed to finalize WAV header";
    }
    return false;
  }

  return true;
}

uint16_t WavWriter::FormatCode(AudioFormat format) {
  return format == AudioFormat::kFloat32 ? 3 : 1;
}

uint16_t WavWriter::BitsPerSample(AudioFormat format) {
  return format == AudioFormat::kFloat32 ? 32 : 16;
}

}  // namespace ros2_piper_tts
