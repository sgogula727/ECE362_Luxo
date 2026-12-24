# ei_model - the finger/hand model for the lamp

Edge Impulse export (project 1174094, FOMO MobileNetV2 0.35, 96x96 grayscale, int8, EON,
threshold 0.45) plus `ei_finger.h/.cpp`, a small C interface that main.c calls.

- Built with -O2 (library.json), even though src/ uses -O0: the model is ~10x slower at -O0.
- Model working memory (~154 KB) is a static array, so the build's RAM number includes it.
- To use a newly trained model: delete edge-impulse-sdk/, model-parameters/, tflite-model/
  here and copy the same three folders from the new Edge Impulse .zip. Keep library.json,
  ei_finger.h, ei_finger.cpp. Nothing in main.c changes as long as the labels stay
  "finger" and "hand" and the input stays 96x96 grayscale.
