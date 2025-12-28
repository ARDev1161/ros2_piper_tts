#include "ros2_piper_tts/audio_serializer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace ros2_piper_tts {

namespace {

int16_t FloatToInt16(float value) {
  float clamped = std::max(-1.0f, std::min(1.0f, value));
  return static_cast<int16_t>(std::lrint(clamped * 32767.0f));
}

}  // namespace

bool SerializeAudio(const piper_audio_chunk& chunk,
                    AudioFormat format,
                    SerializedAudio* out,
                    std::string* error) {
  if (!out) {
    return false;
  }

  if (chunk.num_samples == 0 || !chunk.samples) {
    out->format = format;
    out->data.clear();
    return true;
  }

  if (format == AudioFormat::kFloat32) {
    out->format = format;
    out->data.resize(chunk.num_samples * sizeof(float));
    std::memcpy(out->data.data(), chunk.samples, out->data.size());
    return true;
  }

  if (format == AudioFormat::kInt16) {
    out->format = format;
    out->data.resize(chunk.num_samples * sizeof(int16_t));
    auto* dst = reinterpret_cast<int16_t*>(out->data.data());
    for (size_t i = 0; i < chunk.num_samples; ++i) {
      dst[i] = FloatToInt16(chunk.samples[i]);
    }
    return true;
  }

  if (error) {
    *error = "Unsupported audio format";
  }
  return false;
}

}  // namespace ros2_piper_tts
