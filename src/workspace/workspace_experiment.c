#include "connected_mechanics_sim/workspace/workspace_experiment.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/control/control.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static bool submit(ConnectedMechanicsAppContext *c) {
    CmsExperimentUi *u=&c->experiment_ui;
    if(u->focused<0)return true;
    char *end;double value=strtod(u->input,&end);
    if(end==u->input || *end || !cms_experiment_set(&u->candidate,(size_t)u->focused,value)) {
        CmsPhysicalField fields[CMS_EXPERIMENT_FIELDS];
        size_t count=cms_experiment_fields(&u->candidate,fields);
        if((size_t)u->focused<count) {
            const CmsPhysicalField *field=&fields[u->focused];
            if(strcmp(field->name,"iterations")==0 && !c->cloth3d_active)
                snprintf(u->message,sizeof(u->message),"Invalid iterations. Use 5, 10 or 20. Correct or Revert; applied state retained.");
            else if(strcmp(field->name,"rest_kind")==0)
                snprintf(u->message,sizeof(u->message),"Invalid rest kind. Use 1 (flat) or 2 (curtain). Correct or Revert; applied state retained.");
            else snprintf(u->message,sizeof(u->message),"Invalid %.28s. Use %.6g..%.6g %.16s. Correct or Revert; applied state retained.",field->name,field->minimum,field->maximum,field->unit);
        } else snprintf(u->message,sizeof(u->message),"Invalid field. Revert and reopen physical parameters; applied state retained.");
        return false;
    }
    c->dynamic_draft_dirty=true;u->focused=-1;u->input[0]=0;
    if(!c->scalable_cloth_active && !c->cloth3d_active){c->dynamic_draft_assembly=u->candidate.dynamic_assembly;(void)connected_mechanics_sim_dynamic_runtime_reset(&c->dynamic_draft_assembly,&c->dynamic_draft_runtime);}
    snprintf(u->message,sizeof(u->message),"Candidate edited. Apply commits; Revert discards. Qualification covers selected examples only.");return true;
}
bool cms_experiment_edit_begin(ConnectedMechanicsAppContext *c) {
    CmsPhysicalField fields[CMS_EXPERIMENT_FIELDS];
    if(!c || c->world2d_owner || !c->sim_loop.paused || c->dynamic_edit_mode || c->rigid_edit_mode || !cms_control_native_source_available(c) || !cms_experiment_fields(&c->project_session.document,fields))return false;
    CmsExperimentUi *u=&c->experiment_ui;u->visible=u->draft=true;u->comparison=false;u->focused=-1;u->base=connected_mechanics_sim_session_identity(c);u->candidate=c->project_session.document;
    c->dynamic_edit_mode=true;c->dynamic_draft_dirty=false;
    c->dynamic_draft_assembly=c->dynamic_assembly;c->dynamic_draft_runtime=c->dynamic_runtime;
    snprintf(u->message,sizeof(u->message),"Click a physical field, type a value, press Return. Applied state stays separate.");return true;
}
bool cms_experiment_edit_apply(ConnectedMechanicsAppContext *c) {
    CmsExperimentUi *u=&c->experiment_ui;
    if(!u->draft || !c->dynamic_edit_mode || !submit(c) || !c->dynamic_draft_dirty)return false;
    c->dynamic_edit_mode=false;
    ConnectedMechanicsSessionRequest q={CMS_SESSION_APPLY_SOURCE,u->base,0,&u->candidate};
    ConnectedMechanicsSessionReceipt r=connected_mechanics_sim_session_execute(c,&q);
    if(r.code!=CMS_SESSION_OK){c->dynamic_edit_mode=true;snprintf(u->message,sizeof(u->message),"Apply rejected: %.120s",r.message);return false;}
    u->draft=false;u->focused=-1;snprintf(u->message,sizeof(u->message),"Applied and reset. Edited combinations need their own qualification evidence.");return true;
}
bool cms_experiment_edit_revert(ConnectedMechanicsAppContext *c) {
    if(!c || !c->experiment_ui.draft)return false;
    c->experiment_ui.draft=false;c->experiment_ui.focused=-1;c->dynamic_edit_mode=false;c->dynamic_draft_dirty=false;
    snprintf(c->experiment_ui.message,sizeof(c->experiment_ui.message),"Candidate discarded; applied source and accepted state retained.");return true;
}
bool cms_experiment_pointer(ConnectedMechanicsAppContext *c,float x,float y) {
    if(!c || !c->experiment_ui.visible)return false;
    const CorePaneLeafRect *pane=connected_mechanics_sim_workspace_pane(c,CONNECTED_MECHANICS_PANE_RIGHT);
    if(!pane || x<pane->rect.x+12 || x>=pane->rect.x+pane->rect.width-12 || y<pane->rect.y+pane->rect.height*.0f+40 || y>=pane->rect.y+pane->rect.height-8)return false;
    CmsExperimentUi *u=&c->experiment_ui;float top=pane->rect.y+pane->rect.height*.0f+64;
    if(y<top+120) {
        if(u->draft || c->rigid_edit_mode || c->dynamic_edit_mode || !c->sim_loop.paused || !cms_control_native_source_available(c)){snprintf(u->message,sizeof(u->message),"Pause and finish/discard pending native or agent drafts before replacing the example.");return true;}
        size_t index=y>=top+90?3u+(x>=pane->rect.x+pane->rect.width*.5f?1u:0u):(size_t)((y-top)/30);
        if(y<top || index>4)return true;
        ConnectedMechanicsProjectDocument d=c->project_session.document;
        if(!cms_experiment_example(index,&d))return true;
        ConnectedMechanicsSessionRequest q={CMS_SESSION_APPLY_SOURCE,connected_mechanics_sim_session_identity(c),0,&d};
        ConnectedMechanicsSessionReceipt r=connected_mechanics_sim_session_execute(c,&q);
        snprintf(u->message,sizeof(u->message),"%s",r.code==CMS_SESSION_OK?"Example applied. Edit parameters or Reset + run a trial.":r.message);return true;
    }
    if(y>=top+124 && y<top+152){
        if(x>=pane->rect.x+pane->rect.width*.5f)u->comparison=!u->comparison;
        else (void)cms_control_native_trial(c,u->message,sizeof(u->message));return true;
    }
    if(y>=top+156 && y<top+184){
        if(x>=pane->rect.x+pane->rect.width*.5f)(void)cms_control_native_surface(c,u->message,sizeof(u->message));
        else if(!u->draft)(void)cms_experiment_edit_begin(c);return true;
    }
    CmsPhysicalField f[CMS_EXPERIMENT_FIELDS];size_t n=cms_experiment_fields(u->draft?&u->candidate:&c->project_session.document,f);
    float row_height=c->cloth3d_active?36:32;
    if(y>=top+206 && y<top+206+row_height*(float)(c->cloth3d_active?(n+1)/2:n) && u->draft && !u->comparison) {
        if(!submit(c))return true;size_t row=(size_t)((y-top-206)/row_height);if(c->cloth3d_active){row=row*2+(x>=pane->rect.x+pane->rect.width*.5f?1u:0u);}if(row>=n)return true;
        u->focused=(int)row;u->replace_text=true;snprintf(u->input,sizeof(u->input),"%.17g",f[row].value);return true;
    }
    return true;
}
bool cms_experiment_text(ConnectedMechanicsAppContext *c,const char *text,bool backspace,bool enter) {
    if(!c || !c->experiment_ui.draft || c->experiment_ui.focused<0)return false;
    CmsExperimentUi *u=&c->experiment_ui;
    if(enter){if(!submit(c))u->replace_text=true;return true;}
    if(u->replace_text){u->input[0]=0;u->replace_text=false;}
    size_t n=strlen(u->input);
    if(backspace){if(n)u->input[n-1]=0;return true;}
    if(text && strlen(text)<sizeof(u->input)-n)strcat(u->input,text);
    return true;
}
