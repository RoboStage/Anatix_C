// Garante que, com ANATIX_DISABLE, todas as macros compilam e não geram código.
#define ANATIX_DISABLE
#include "Arduino.h"
#include "Anatix.h"

uint32_t g_us = 0;

int main() {
  ANX_UPDATE();
  ANX_VALUE("a", 1);
  ANX_VALUE_EVERY("b", 2.0, 5);
  ANX_EVENT("c");
  ANX_EVENT_DATA("d", 3.5f);
  ANX_STATE("m", "s");
  { ANX_SCOPE("x"); }
  ANX_SECTION_BEGIN("y");
  ANX_SECTION_END("y");
  ANX_LOG("z");
  ANX_PUT("k", 1.5);
  ANX_SESSION_START("s");
  ANX_SESSION_END(ANX_RESULT_SUCCESS);
  ANX_INFO("i"); ANX_WARNING("w"); ANX_ERROR("e"); ANX_DECISION("d");
  ANX_ACTION("a"); ANX_SUCCESS("s"); ANX_MARKER("m");
  ANX_EVENT_LEVEL(ANX_LEVEL_ACTION, "n", 2);
  ANX_DECLARE("k", "K", "u", "g");
  ANX_DECLARE_BOOL("b", "B", "g");
  ANX_DECLARE_TEXT("t", "T", "g");
  ANX_META("codeVersion", "v1");
  return 0;
}
