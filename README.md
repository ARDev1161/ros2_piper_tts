# ros2_piper_tts

ROS2 wrapper for Piper TTS (libpiper).

## Dependencies

This package depends on the `piper1-gpl` repo in the workspace `src`.

Fetch it with:

```bash
vcs import src < src/ros2_piper_tts/ros2_piper_tts.repos
```

Then build:

```bash
colcon build --packages-select ros2_piper_tts
```

## Notes

- `libpiper` downloads espeak-ng and onnxruntime during build via CMake
  `ExternalProject_Add`. Network access is required for the first build.
