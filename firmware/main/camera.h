#pragma once
#include <stdint.h>

/* Accessed with the core mutex held. */
extern uint64_t camera_last_frame_us;

/* Inicializa a câmara e fica em ciclo: captura -> cc_detect (fora do mutex) -> cc_on_detection (dentro). */
void camera_task(void *arg);
