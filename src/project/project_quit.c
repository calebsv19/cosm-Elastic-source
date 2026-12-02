#include "connected_mechanics_sim/project/project_quit.h"
#include "connected_mechanics_sim/project/project_dialog.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/diagnostics/session_log.h"
#include <SDL2/SDL.h>
#include <stdio.h>
#include <string.h>

bool connected_mechanics_sim_project_quit_pending(const ConnectedMechanicsAppContext *c) {
    return c && (c->project_session.dirty || c->dynamic_draft_dirty || c->rigid_draft_dirty);
}
bool connected_mechanics_sim_project_quit_resolve(ConnectedMechanicsAppContext *c,int choice,const char *path) {
    if(!c)return false;
    if(!connected_mechanics_sim_project_quit_pending(c))return true;
    if(choice==1)return true;
    if(choice!=2 || !path || !path[0]) {
        snprintf(c->command_system.message,sizeof(c->command_system.message),"Quit cancelled; unsaved work retained.");
        return false;
    }
    if(c->dynamic_edit_mode || c->rigid_edit_mode) {
        bool dirty=c->dynamic_draft_dirty || c->rigid_draft_dirty;
        if(!(dirty?connected_mechanics_sim_workspace_apply_dynamic_draft(c):connected_mechanics_sim_workspace_revert_dynamic_draft(c))) {
            snprintf(c->command_system.message,sizeof(c->command_system.message),"Cannot apply draft; Quit cancelled. Revert or correct the draft.");
            return false;
        }
    }
    /* A failed save retains the applied scene and keeps the app open. */
    return connected_mechanics_sim_project_save_selected(c,path) && !connected_mechanics_sim_project_quit_pending(c);
}
static int SDLCALL retain_nonclose_event(void *unused,SDL_Event *event) {
    (void)unused;
    return event->type!=SDL_QUIT && !(event->type==SDL_WINDOWEVENT && event->window.event==SDL_WINDOWEVENT_CLOSE);
}
bool connected_mechanics_sim_project_request_quit(ConnectedMechanicsAppContext *c,const char *source) {
    if(!c)return false;
    bool accepted=false;
    connected_mechanics_sim_session_log(c,"quit_requested",source,0);
    if(!connected_mechanics_sim_project_quit_pending(c))accepted=true;
    else {
        connected_mechanics_sim_control_pause(c);
        if(c->command_system.run_state==CONNECTED_MECHANICS_RUN_RUNNING)c->command_system.run_state=CONNECTED_MECHANICS_RUN_PAUSED;
        int choice=0;char path[CONNECTED_MECHANICS_PATH_CAPACITY]={0};
        if(c->run_mode==CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE && c->backend.window_initialized) {
            choice=connected_mechanics_sim_native_quit_choice(c->dynamic_draft_dirty || c->rigid_draft_dirty,c->world2d_owner!=NULL);
            if(choice==2) {
                if(c->project_session.current_path[0])snprintf(path,sizeof(path),"%s",c->project_session.current_path);
                else if(connected_mechanics_sim_native_save_path(c->project_session.project_root,"experiment.cms",path,sizeof(path))!=1)choice=0;
            }
        }
        accepted=connected_mechanics_sim_project_quit_resolve(c,choice,path);
    }
    /* Closing the last Cocoa window can queue both WINDOW_CLOSE and QUIT.
     * One Cancel answers that batch; preserve every unrelated pending event. */
    if(!accepted && SDL_WasInit(SDL_INIT_EVENTS))SDL_FilterEvents(retain_nonclose_event,NULL);
    if(!accepted && c->backend.window_initialized && c->backend.window) {
        SDL_ShowWindow(c->backend.window);
        SDL_RaiseWindow(c->backend.window);
    }
    connected_mechanics_sim_session_log(c,accepted?"quit_accepted":"quit_cancelled",source,0);
    return accepted;
}
#if !defined(__APPLE__)
int connected_mechanics_sim_native_quit_choice(bool draft,bool world){(void)draft;(void)world;return 0;}
#endif
