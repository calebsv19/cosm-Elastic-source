#ifndef CMS_INTERACTIVE_WINDOW_H
#define CMS_INTERACTIVE_WINDOW_H
#include <stdbool.h>
#include "kit_ui_window_sdl.h"
#include "kit_ui_window_probe_sdl.h"
struct ConnectedMechanicsAppContext;
typedef struct CmsInteractiveWindow {
    KitUiWindowState native;
    KitUiWindowProbe proof;
    uint64_t presented_frames;
    bool proof_initialized;
    bool input_suspended;
} CmsInteractiveWindow;
bool cms_window_refresh(struct ConnectedMechanicsAppContext *context);
void cms_window_event(struct ConnectedMechanicsAppContext *context, const SDL_Event *event);
int cms_window_proof_tick(struct ConnectedMechanicsAppContext *context);
#endif
