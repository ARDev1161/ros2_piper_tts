#include "ros2_piper_tts/piper_engine.hpp"

#include "json.hpp"

#include <fstream>
#include <utility>

namespace ros2_piper_tts {

namespace {

bool ReadVoiceInfo(const std::string& model_path,
                   const std::string& config_path,
                   const std::string& espeak_data_path,
                   VoiceInfo* info,
                   std::string* error) {
  if (!info) {
    return false;
  }

  VoiceInfo out;
  out.model_path = model_path;
  out.config_path = config_path;
  out.espeak_data_path = espeak_data_path;

  std::ifstream config_stream(config_path);
  if (!config_stream.is_open()) {
    if (error) {
      *error = "Failed to open config file: " + config_path;
    }
    return false;
  }

  nlohmann::json config_json;
  try {
    config_stream >> config_json;
  } catch (const std::exception& ex) {
    if (error) {
      *error = std::string("Failed to parse config JSON: ") + ex.what();
    }
    return false;
  }

  if (config_json.contains("espeak") && config_json["espeak"].is_object()) {
    auto& espeak_obj = config_json["espeak"];
    if (espeak_obj.contains("voice")) {
      out.espeak_voice = espeak_obj["voice"].get<std::string>();
    }
  }

  if (config_json.contains("audio") && config_json["audio"].is_object()) {
    auto& audio_obj = config_json["audio"];
    if (audio_obj.contains("sample_rate")) {
      out.sample_rate = audio_obj["sample_rate"].get<int>();
    }
  }

  if (config_json.contains("num_speakers")) {
    out.num_speakers = config_json["num_speakers"].get<int>();
  }

  *info = std::move(out);
  return true;
}

}  // namespace

PiperEngine::PiperEngine() = default;

PiperEngine::~PiperEngine() {
  UnloadVoice();
}

bool PiperEngine::LoadVoice(const VoiceConfig& config, std::string* error) {
  UnloadVoice();

  const char* model_path = config.model_path.c_str();
  const char* config_path = nullptr;
  const char* espeak_path = nullptr;

  if (!config.config_path.empty()) {
    config_path = config.config_path.c_str();
  }

  if (!config.espeak_data_path.empty()) {
    espeak_path = config.espeak_data_path.c_str();
  }

  synth_ = piper_create(model_path, config_path, espeak_path);
  if (!synth_) {
    if (error) {
      *error = "Failed to create Piper synthesizer";
    }
    return false;
  }

  std::string resolved_config_path = config.config_path;
  if (resolved_config_path.empty()) {
    resolved_config_path = config.model_path + ".json";
  }

  VoiceInfo info;
  std::string info_error;
  if (!ReadVoiceInfo(config.model_path, resolved_config_path,
                     config.espeak_data_path, &info, &info_error)) {
    if (error) {
      *error = info_error;
    }
    piper_free(synth_);
    synth_ = nullptr;
    return false;
  }

  voice_info_ = std::move(info);
  return true;
}

void PiperEngine::UnloadVoice() {
  if (synth_) {
    piper_free(synth_);
    synth_ = nullptr;
  }
  voice_info_.reset();
}

bool PiperEngine::IsLoaded() const {
  return synth_ != nullptr;
}

std::optional<VoiceInfo> PiperEngine::GetVoiceInfo() const {
  return voice_info_;
}

piper_synthesize_options PiperEngine::DefaultOptions() const {
  if (!synth_) {
    return piper_synthesize_options{0, 1.0f, 0.667f, 0.8f};
  }
  return piper_default_synthesize_options(synth_);
}

int PiperEngine::StartSynthesis(const std::string& text,
                                const piper_synthesize_options* options,
                                std::string* error) {
  if (!synth_) {
    if (error) {
      *error = "No voice loaded";
    }
    return PIPER_ERR_GENERIC;
  }

  int rc = piper_synthesize_start(synth_, text.c_str(), options);
  if (rc != PIPER_OK && error) {
    *error = "Failed to start synthesis";
  }
  return rc;
}

int PiperEngine::NextChunk(piper_audio_chunk* chunk, std::string* error) {
  if (!synth_) {
    if (error) {
      *error = "No voice loaded";
    }
    return PIPER_ERR_GENERIC;
  }

  int rc = piper_synthesize_next(synth_, chunk);
  if (rc == PIPER_ERR_GENERIC && error) {
    *error = "Failed to synthesize next chunk";
  }
  return rc;
}

}  // namespace ros2_piper_tts
