#pragma once

#include <cstdint>
#include <fstream>
#include <string>

#include "ros2_piper_tts/audio_serializer.hpp"

namespace ros2_piper_tts {

class WavWriter {
 public:
  WavWriter() = default;
  ~WavWriter();

  WavWriter(const WavWriter&) = delete;
  WavWriter& operator=(const WavWriter&) = delete;

  bool Open(const std::string& path,
            uint32_t sample_rate,
            AudioFormat format,
            std::string* error);
  bool Write(const SerializedAudio& audio, std::string* error);
  bool Close(std::string* error);

  uint32_t total_samples() const { return total_samples_; }
  bool IsOpen() const { return stream_.is_open(); }

 private:
  bool WriteHeaderPlaceholder(std::string* error);
  bool FinalizeHeader(std::string* error);

  static uint16_t FormatCode(AudioFormat format);
  static uint16_t BitsPerSample(AudioFormat format);

  std::fstream stream_;
  uint32_t sample_rate_ = 0;
  AudioFormat format_ = AudioFormat::kFloat32;
  uint32_t total_samples_ = 0;
  uint32_t data_bytes_ = 0;
};

}  // namespace ros2_piper_tts
