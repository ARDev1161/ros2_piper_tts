#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "piper.h"

namespace ros2_piper_tts {

enum class AudioFormat : uint8_t {
  kFloat32 = 0,
  kInt16 = 1,
};

struct SerializedAudio {
  AudioFormat format = AudioFormat::kFloat32;
  std::vector<uint8_t> data;
};

bool SerializeAudio(const piper_audio_chunk& chunk,
                    AudioFormat format,
                    SerializedAudio* out,
                    std::string* error);

}  // namespace ros2_piper_tts
