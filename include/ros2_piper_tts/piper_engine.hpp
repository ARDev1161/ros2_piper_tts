#pragma once

#include <memory>
#include <optional>
#include <string>

extern "C" {
#include "piper.h"
}

namespace ros2_piper_tts {

struct VoiceConfig {
  std::string model_path;
  std::string config_path;
  std::string espeak_data_path;
};

struct VoiceInfo {
  std::string model_path;
  std::string config_path;
  std::string espeak_data_path;
  std::string espeak_voice;
  int sample_rate = 0;
  int num_speakers = 0;
};

class PiperEngine {
 public:
  PiperEngine();
  ~PiperEngine();

  PiperEngine(const PiperEngine&) = delete;
  PiperEngine& operator=(const PiperEngine&) = delete;

  bool LoadVoice(const VoiceConfig& config, std::string* error);
  void UnloadVoice();

  bool IsLoaded() const;
  std::optional<VoiceInfo> GetVoiceInfo() const;

  piper_synthesize_options DefaultOptions() const;

  int StartSynthesis(const std::string& text,
                     const piper_synthesize_options* options,
                     std::string* error);
  int NextChunk(piper_audio_chunk* chunk, std::string* error);

 private:
  piper_synthesizer* synth_ = nullptr;
  std::optional<VoiceInfo> voice_info_;
};

}  // namespace ros2_piper_tts
