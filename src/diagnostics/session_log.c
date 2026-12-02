#include "connected_mechanics_sim/diagnostics/session_log.h"
#include <stdio.h>
#include <unistd.h>
void connected_mechanics_sim_session_log(const ConnectedMechanicsAppContext *c,
    const char *event,const char *reason,int code) {
    if(!c || c->run_mode!=CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE)return;
    char text[192];size_t i=0;
    if(reason)for(;i+1<sizeof(text) && reason[i];++i) {
        unsigned char ch=(unsigned char)reason[i];text[i]=ch<32 || ch==127?' ':reason[i];
    }
    text[i]='\0';
    fprintf(stderr,"CMS_SESSION 1.0 pid=%ld event=%s code=%d tick=%llu revision=%llu dirty=%d draft=%d reason=%s\n",
        (long)getpid(),event?event:"unknown",code,(unsigned long long)c->sim_loop.tick_index,
        (unsigned long long)c->command_system.applied_revision,c->project_session.dirty?1:0,
        (c->dynamic_draft_dirty || c->rigid_draft_dirty)?1:0,text);
    fflush(stderr);
}
