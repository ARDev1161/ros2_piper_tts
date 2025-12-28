#include "ros2_piper_tts/audio_serializer.hpp"
#include "ros2_piper_tts/piper_engine.hpp"
#include "ros2_piper_tts/wav_writer.hpp"

#include "json.hpp"

#include "ros2_piper_tts/action/synthesize.hpp"
#include "ros2_piper_tts/msg/piper_audio_chunk.hpp"
#include "ros2_piper_tts/msg/piper_synthesis_options.hpp"
#include "ros2_piper_tts/msg/piper_voice_info.hpp"
#include "ros2_piper_tts/srv/get_default_synthesis_options.hpp"
#include "ros2_piper_tts/srv/get_voice.hpp"
#include "ros2_piper_tts/srv/list_voices.hpp"
#include "ros2_piper_tts/srv/load_voice.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <thread>
#include <atomic>
#include <cstdlib>

namespace ros2_piper_tts {

namespace {

constexpr uint8_t kFormatFloat32 =
    ros2_piper_tts::msg::PiperAudioChunk::FORMAT_FLOAT32;
constexpr uint8_t kFormatInt16 =
    ros2_piper_tts::msg::PiperAudioChunk::FORMAT_INT16;

AudioFormat ToAudioFormat(uint8_t format) {
  if (format == kFormatInt16) {
    return AudioFormat::kInt16;
  }
  return AudioFormat::kFloat32;
}

ros2_piper_tts::msg::PiperSynthesisOptions ToOptionsMsg(
    const piper_synthesize_options& options) {
  ros2_piper_tts::msg::PiperSynthesisOptions msg;
  msg.speaker_id = options.speaker_id;
  msg.length_scale = options.length_scale;
  msg.noise_scale = options.noise_scale;
  msg.noise_w_scale = options.noise_w_scale;
  return msg;
}

piper_synthesize_options ToOptionsStruct(
    const ros2_piper_tts::msg::PiperSynthesisOptions& msg) {
  piper_synthesize_options options;
  options.speaker_id = msg.speaker_id;
  options.length_scale = msg.length_scale;
  options.noise_scale = msg.noise_scale;
  options.noise_w_scale = msg.noise_w_scale;
  return options;
}

std::string GetCacheDir() {
  const char* ros_home = std::getenv("ROS_HOME");
  if (ros_home && ros_home[0] != '\0') {
    return std::string(ros_home) + "/piper_cache";
  }

  const char* home = std::getenv("HOME");
  if (home && home[0] != '\0') {
    return std::string(home) + "/.ros/piper_cache";
  }

  return std::string("/tmp/piper_cache");
}

bool WriteConfigJson(const std::string& cache_dir,
                     const std::string& json_text,
                     std::string* out_path,
                     std::string* error) {
  if (json_text.empty()) {
    if (error) {
      *error = "Config JSON is empty";
    }
    return false;
  }

  std::error_code ec;
  std::filesystem::create_directories(cache_dir, ec);
  if (ec) {
    if (error) {
      *error = "Failed to create cache directory: " + cache_dir;
    }
    return false;
  }
  const std::size_t hash = std::hash<std::string>{}(json_text);
  std::filesystem::path file_path = std::filesystem::path(cache_dir) /
                                    ("voice_config_" + std::to_string(hash) +
                                     ".json");

  std::ofstream out(file_path, std::ios::binary | std::ios::trunc);
  if (!out.is_open()) {
    if (error) {
      *error = "Failed to write config JSON to: " + file_path.string();
    }
    return false;
  }

  out << json_text;
  if (!out.good()) {
    if (error) {
      *error = "Failed to write config JSON to: " + file_path.string();
    }
    return false;
  }

  *out_path = file_path.string();
  return true;
}

ros2_piper_tts::msg::PiperVoiceInfo ToVoiceInfoMsg(const VoiceInfo& info) {
  ros2_piper_tts::msg::PiperVoiceInfo msg;
  msg.model_path = info.model_path;
  msg.config_path = info.config_path;
  msg.espeak_data_path = info.espeak_data_path;
  msg.espeak_voice = info.espeak_voice;
  msg.sample_rate = info.sample_rate;
  msg.num_speakers = info.num_speakers;
  return msg;
}

bool ReadVoiceInfoFromConfig(const std::string& model_path,
                             const std::string& config_path,
                             const std::string& espeak_data_path,
                             VoiceInfo* info) {
  if (!info) {
    return false;
  }

  std::ifstream config_stream(config_path);
  if (!config_stream.is_open()) {
    return false;
  }

  nlohmann::json config_json;
  try {
    config_stream >> config_json;
  } catch (const std::exception&) {
    return false;
  }

  VoiceInfo out;
  out.model_path = model_path;
  out.config_path = config_path;
  out.espeak_data_path = espeak_data_path;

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

bool FillAudioChunkMsg(const piper_audio_chunk& chunk,
                       const SerializedAudio& audio,
                       rclcpp::Time stamp,
                       ros2_piper_tts::msg::PiperAudioChunk* msg) {
  if (!msg) {
    return false;
  }

  msg->header.stamp = stamp;
  msg->sample_rate = static_cast<uint32_t>(chunk.sample_rate);
  msg->is_last = chunk.is_last;
  msg->format = static_cast<uint8_t>(audio.format);
  msg->data = audio.data;

  msg->phonemes.clear();
  msg->phoneme_ids.clear();
  msg->alignments.clear();

  if (chunk.phonemes && chunk.num_phonemes > 0) {
    msg->phonemes.reserve(chunk.num_phonemes);
    for (size_t i = 0; i < chunk.num_phonemes; ++i) {
      msg->phonemes.push_back(static_cast<uint32_t>(chunk.phonemes[i]));
    }
  }

  if (chunk.phoneme_ids && chunk.num_phoneme_ids > 0) {
    msg->phoneme_ids.reserve(chunk.num_phoneme_ids);
    for (size_t i = 0; i < chunk.num_phoneme_ids; ++i) {
      msg->phoneme_ids.push_back(chunk.phoneme_ids[i]);
    }
  }

  if (chunk.alignments && chunk.num_alignments > 0) {
    msg->alignments.reserve(chunk.num_alignments);
    for (size_t i = 0; i < chunk.num_alignments; ++i) {
      msg->alignments.push_back(chunk.alignments[i]);
    }
  }

  return true;
}

}  // namespace

class PiperNode : public rclcpp::Node {
 public:
  using Synthesize = ros2_piper_tts::action::Synthesize;
  using GoalHandleSynthesize = rclcpp_action::ServerGoalHandle<Synthesize>;

  PiperNode() : rclcpp::Node("ros2_piper_tts") {
    declare_parameter<std::string>("model_path", "");
    declare_parameter<std::string>("config_path", "");
    declare_parameter<std::string>("config_json", "");
    declare_parameter<std::string>("espeak_data_path", "");
    declare_parameter<bool>("auto_load", true);
    declare_parameter<int>("default_output_format", kFormatFloat32);

    audio_pub_ = create_publisher<ros2_piper_tts::msg::PiperAudioChunk>(
        "audio", rclcpp::SystemDefaultsQoS());

    load_voice_srv_ = create_service<ros2_piper_tts::srv::LoadVoice>(
        "load_voice",
        [this](const std::shared_ptr<ros2_piper_tts::srv::LoadVoice::Request> request,
               std::shared_ptr<ros2_piper_tts::srv::LoadVoice::Response> response) {
          HandleLoadVoice(request, response);
        });

    get_voice_srv_ = create_service<ros2_piper_tts::srv::GetVoice>(
        "get_voice",
        [this](const std::shared_ptr<ros2_piper_tts::srv::GetVoice::Request>,
               std::shared_ptr<ros2_piper_tts::srv::GetVoice::Response> response) {
          HandleGetVoice(response);
        });

    list_voices_srv_ = create_service<ros2_piper_tts::srv::ListVoices>(
        "list_voices",
        [this](const std::shared_ptr<ros2_piper_tts::srv::ListVoices::Request> request,
               std::shared_ptr<ros2_piper_tts::srv::ListVoices::Response> response) {
          HandleListVoices(request, response);
        });

    default_opts_srv_ = create_service<ros2_piper_tts::srv::GetDefaultSynthesisOptions>(
        "get_default_synthesis_options",
        [this](
            const std::shared_ptr<ros2_piper_tts::srv::GetDefaultSynthesisOptions::Request>,
            std::shared_ptr<ros2_piper_tts::srv::GetDefaultSynthesisOptions::Response>
                response) { HandleDefaultOptions(response); });

    action_server_ = rclcpp_action::create_server<Synthesize>(
        this, "synthesize",
        [this](const rclcpp_action::GoalUUID&,
               std::shared_ptr<const Synthesize::Goal> goal) {
          return HandleGoal(goal);
        },
        [this](const std::shared_ptr<GoalHandleSynthesize> goal_handle) {
          return HandleCancel(goal_handle);
        },
        [this](const std::shared_ptr<GoalHandleSynthesize> goal_handle) {
          std::thread{[this, goal_handle]() { Execute(goal_handle); }}.detach();
        });

    if (get_parameter("auto_load").as_bool()) {
      LoadFromParameters();
    }
  }

 private:
  rclcpp_action::GoalResponse HandleGoal(
      const std::shared_ptr<const Synthesize::Goal> goal) {
    if (!engine_.IsLoaded()) {
      RCLCPP_WARN(get_logger(), "Rejecting goal: no voice loaded");
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->text.empty()) {
      RCLCPP_WARN(get_logger(), "Rejecting goal: text is empty");
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (busy_.load()) {
      RCLCPP_WARN(get_logger(), "Rejecting goal: synthesis in progress");
      return rclcpp_action::GoalResponse::REJECT;
    }

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse HandleCancel(
      const std::shared_ptr<GoalHandleSynthesize>) {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void Execute(const std::shared_ptr<GoalHandleSynthesize> goal_handle) {
    busy_.store(true);
    auto guard = std::unique_ptr<void, std::function<void(void*)>>(
        reinterpret_cast<void*>(1),
        [this](void*) { busy_.store(false); });

    const auto goal = goal_handle->get_goal();

    const int default_format_param =
        get_parameter("default_output_format").as_int();
    uint8_t output_format = goal->output_format;
    if (output_format != kFormatFloat32 && output_format != kFormatInt16) {
      output_format = static_cast<uint8_t>(default_format_param);
    }

    AudioFormat format = ToAudioFormat(output_format);

    piper_synthesize_options options;
    if (goal->use_default_options) {
      options = engine_.DefaultOptions();
    } else {
      options = ToOptionsStruct(goal->options);
    }

    std::string error;
    std::lock_guard<std::mutex> lock(synth_mutex_);
    if (engine_.StartSynthesis(goal->text, &options, &error) != PIPER_OK) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
      auto result = std::make_shared<Synthesize::Result>();
      result->success = false;
      result->message = error;
      goal_handle->abort(result);
      return;
    }

    WavWriter wav_writer;
    if (!goal->output_wav_path.empty()) {
      uint32_t sample_rate = 0;
      auto voice_info = engine_.GetVoiceInfo();
      if (voice_info && voice_info->sample_rate > 0) {
        sample_rate = static_cast<uint32_t>(voice_info->sample_rate);
      }
      if (sample_rate == 0) {
        RCLCPP_ERROR(get_logger(),
                     "Sample rate unavailable, cannot write WAV");
      } else if (!wav_writer.Open(goal->output_wav_path, sample_rate, format,
                                  &error)) {
        RCLCPP_ERROR(get_logger(), "%s", error.c_str());
      }
    }

    uint32_t total_samples = 0;
    piper_audio_chunk chunk;

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        auto result = std::make_shared<Synthesize::Result>();
        result->success = false;
        result->message = "Synthesis canceled";
        result->total_samples = total_samples;
        result->duration_sec = 0.0f;
        goal_handle->canceled(result);
        return;
      }

      int rc = engine_.NextChunk(&chunk, &error);
      if (rc == PIPER_ERR_GENERIC) {
        auto result = std::make_shared<Synthesize::Result>();
        result->success = false;
        result->message = error;
        goal_handle->abort(result);
        return;
      }

      if (rc == PIPER_DONE) {
        break;
      }

      SerializedAudio audio;
      if (!SerializeAudio(chunk, format, &audio, &error)) {
        auto result = std::make_shared<Synthesize::Result>();
        result->success = false;
        result->message = error;
        goal_handle->abort(result);
        return;
      }

      total_samples += static_cast<uint32_t>(chunk.num_samples);

      if (goal->publish_audio) {
        ros2_piper_tts::msg::PiperAudioChunk msg;
        FillAudioChunkMsg(chunk, audio, now(), &msg);
        audio_pub_->publish(msg);
      }

      if (wav_writer.IsOpen()) {
        if (!wav_writer.Write(audio, &error)) {
          RCLCPP_ERROR(get_logger(), "%s", error.c_str());
        }
      }

      auto feedback = std::make_shared<Synthesize::Feedback>();
      feedback->samples_generated = total_samples;
      goal_handle->publish_feedback(feedback);

      if (chunk.is_last) {
        break;
      }
    }

    std::string close_error;
    if (wav_writer.IsOpen() && !wav_writer.Close(&close_error)) {
      RCLCPP_ERROR(get_logger(), "%s", close_error.c_str());
    }

    auto result = std::make_shared<Synthesize::Result>();
    result->success = true;
    result->message = "OK";
    result->total_samples = total_samples;
    auto voice_info = engine_.GetVoiceInfo();
    if (voice_info && voice_info->sample_rate > 0) {
      result->duration_sec =
          static_cast<float>(total_samples) / voice_info->sample_rate;
    } else {
      result->duration_sec = 0.0f;
    }
    result->output_wav_path = goal->output_wav_path;
    goal_handle->succeed(result);
  }

  void HandleLoadVoice(
      const std::shared_ptr<ros2_piper_tts::srv::LoadVoice::Request> request,
      std::shared_ptr<ros2_piper_tts::srv::LoadVoice::Response> response) {
    if (request->model_path.empty()) {
      response->success = false;
      response->message = "model_path is required";
      return;
    }

    if (busy_.load()) {
      response->success = false;
      response->message = "Synthesis in progress";
      return;
    }

    VoiceConfig config;
    config.model_path = request->model_path;
    config.config_path = request->config_path;
    config.espeak_data_path = request->espeak_data_path;

    std::string error;
    if (!request->config_json.empty()) {
      std::string config_path;
      if (!WriteConfigJson(cache_dir_, request->config_json, &config_path,
                           &error)) {
        response->success = false;
        response->message = error;
        return;
      }
      config.config_path = config_path;
    }

    std::lock_guard<std::mutex> lock(synth_mutex_);
    if (engine_.LoadVoice(config, &error)) {
      response->success = true;
      response->message = "OK";
      response->voice = ToVoiceInfoMsg(*engine_.GetVoiceInfo());
    } else {
      response->success = false;
      response->message = error;
    }
  }

  void HandleGetVoice(
      std::shared_ptr<ros2_piper_tts::srv::GetVoice::Response> response) {
    auto info = engine_.GetVoiceInfo();
    if (info) {
      response->success = true;
      response->message = "OK";
      response->voice = ToVoiceInfoMsg(*info);
      return;
    }

    response->success = false;
    response->message = "No voice loaded";
  }

  void HandleListVoices(
      const std::shared_ptr<ros2_piper_tts::srv::ListVoices::Request> request,
      std::shared_ptr<ros2_piper_tts::srv::ListVoices::Response> response) {
    std::filesystem::path dir(request->models_dir);
    if (dir.empty()) {
      response->success = false;
      response->message = "models_dir is required";
      return;
    }

    if (!std::filesystem::exists(dir)) {
      response->success = false;
      response->message = "models_dir does not exist";
      return;
    }

    response->voices.clear();
    for (const auto& entry : std::filesystem::directory_iterator(dir)) {
      if (!entry.is_regular_file()) {
        continue;
      }

      if (entry.path().extension() != ".onnx") {
        continue;
      }

      std::string model_path = entry.path().string();
      std::string config_path = model_path + ".json";

      VoiceInfo info;
      if (ReadVoiceInfoFromConfig(model_path, config_path, "", &info)) {
        response->voices.push_back(ToVoiceInfoMsg(info));
      } else {
        ros2_piper_tts::msg::PiperVoiceInfo msg;
        msg.model_path = model_path;
        msg.config_path = config_path;
        response->voices.push_back(msg);
      }
    }

    response->success = true;
    response->message = "OK";
  }

  void HandleDefaultOptions(
      std::shared_ptr<ros2_piper_tts::srv::GetDefaultSynthesisOptions::Response>
          response) {
    response->options = ToOptionsMsg(engine_.DefaultOptions());
  }

  void LoadFromParameters() {
    VoiceConfig config;
    config.model_path = get_parameter("model_path").as_string();
    config.config_path = get_parameter("config_path").as_string();
    config.espeak_data_path = get_parameter("espeak_data_path").as_string();

    std::string json_text = get_parameter("config_json").as_string();
    if (!json_text.empty()) {
      std::string config_path;
      std::string error;
      if (!WriteConfigJson(cache_dir_, json_text, &config_path, &error)) {
        RCLCPP_ERROR(get_logger(), "%s", error.c_str());
        return;
      }
      config.config_path = config_path;
    }

    if (config.model_path.empty()) {
      return;
    }

    std::string error;
    if (!engine_.LoadVoice(config, &error)) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
    }
  }

  PiperEngine engine_;
  std::mutex synth_mutex_;
  std::atomic<bool> busy_{false};
  std::string cache_dir_{GetCacheDir()};

  rclcpp::Publisher<ros2_piper_tts::msg::PiperAudioChunk>::SharedPtr audio_pub_;
  rclcpp::Service<ros2_piper_tts::srv::LoadVoice>::SharedPtr load_voice_srv_;
  rclcpp::Service<ros2_piper_tts::srv::GetVoice>::SharedPtr get_voice_srv_;
  rclcpp::Service<ros2_piper_tts::srv::ListVoices>::SharedPtr list_voices_srv_;
  rclcpp::Service<ros2_piper_tts::srv::GetDefaultSynthesisOptions>::SharedPtr
      default_opts_srv_;
  rclcpp_action::Server<Synthesize>::SharedPtr action_server_;
};

}  // namespace ros2_piper_tts

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ros2_piper_tts::PiperNode>());
  rclcpp::shutdown();
  return 0;
}
