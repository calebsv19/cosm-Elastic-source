#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/project/project_quit.h"
#include "connected_mechanics_sim/project/project_dialog.h"
#include "connected_mechanics_sim/workspace/workspace_mixed_editor.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/runtime/interactive_input.h"
#include "test_support/test_harness.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
static void test_quit(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext *c=calloc(1,sizeof(*c));
    ConnectedMechanicsProjectDocument before,readback;
    ConnectedMechanicsDynamicAssembly draft;
    ConnectedMechanicsInteractiveEventOutcome out;SDL_Event event={0};
    char root[512],path[512],save[512],bad[512];(void)snprintf(root,sizeof(root),"%s/cms-quit-test-XXXXXX",cms_test_temporary_root());
    static char text[131072];size_t length;
    CMS_TEST_REQUIRE(suite,c && mkdtemp(root));
    snprintf(path,sizeof(path),"%s/initial.cms",root);snprintf(save,sizeof(save),"%s/saved.cms",root);
    snprintf(bad,sizeof(bad),"%s/missing/fail.cms",root);
    FILE *f=fopen("examples/legacy/mixed_contact.cms","rb");CMS_TEST_REQUIRE(suite,f);
    length=fread(text,1,sizeof(text),f);CMS_TEST_REQUIRE(suite,!ferror(f) && fclose(f)==0);
    f=fopen(path,"wb");CMS_TEST_REQUIRE(suite,f && fwrite(text,1,length,f)==length && fclose(f)==0);
    char *argv[]={"cms","--headless","--project-root",root};
    connected_mechanics_sim_app_context_init(c);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_app_bootstrap(c,4,argv).code==CONNECTED_MECHANICS_RESULT_OK);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_app_config_load(c).code==CONNECTED_MECHANICS_RESULT_OK);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_app_state_seed(c).code==CONNECTED_MECHANICS_RESULT_OK);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_app_subsystems_init(c).code==CONNECTED_MECHANICS_RESULT_OK);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_open_interactive(c,path,true).code==CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_project_quit_pending(c));
    event.type=SDL_QUIT;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_interactive_handle_event(c,&event,&out));
    CMS_TEST_CHECK(suite,out.close_requested);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_begin_dynamic_edit(c));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_mixed_set_property(c,CMS_MIXED_LOAD_X,13));
    before=c->project_session.document;draft=c->dynamic_draft_assembly;
    CMS_TEST_CHECK(suite,connected_mechanics_sim_project_quit_pending(c));
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_project_quit_resolve(c,0,NULL));
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_project_quit_resolve(c,2,NULL));
    CMS_TEST_CHECK(suite,connected_mechanics_sim_project_documents_equal(&before,&c->project_session.document));
    CMS_TEST_CHECK(suite,!memcmp(&draft,&c->dynamic_draft_assembly,sizeof(draft)) && c->dynamic_edit_mode);
    CMS_TEST_CHECK(suite,connected_mechanics_sim_project_quit_resolve(c,1,NULL));
    CMS_TEST_CHECK(suite,c->dynamic_edit_mode && c->dynamic_draft_dirty && access(save,F_OK)!=0);
    CMS_TEST_REQUIRE(suite,SDL_InitSubSystem(SDL_INIT_EVENTS)==0);
    SDL_Event queued={0};queued.type=SDL_QUIT;CMS_TEST_REQUIRE(suite,SDL_PushEvent(&queued)==1);
    queued.type=SDL_WINDOWEVENT;queued.window.event=SDL_WINDOWEVENT_CLOSE;CMS_TEST_REQUIRE(suite,SDL_PushEvent(&queued)==1);
    queued.type=SDL_USEREVENT;queued.user.code=123;CMS_TEST_REQUIRE(suite,SDL_PushEvent(&queued)==1);
    /* Headless adapter fails closed rather than inventing an unsaved choice. */
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_interactive_handle_event(c,&event,&out));
    CMS_TEST_CHECK(suite,!out.close_requested && out.redraw_requested);
    int unrelated=0;while(SDL_PollEvent(&queued)) {
        CMS_TEST_CHECK(suite,queued.type!=SDL_QUIT && !(queued.type==SDL_WINDOWEVENT && queued.window.event==SDL_WINDOWEVENT_CLOSE));
        if(queued.type==SDL_USEREVENT && queued.user.code==123)++unrelated;
    }
    CMS_TEST_CHECK(suite,unrelated==1);
    SDL_QuitSubSystem(SDL_INIT_EVENTS);
    event.type=SDL_WINDOWEVENT;event.window.event=SDL_WINDOWEVENT_CLOSE;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_interactive_handle_event(c,&event,&out));
    CMS_TEST_CHECK(suite,!out.close_requested);
    memset(&event,0,sizeof(event));event.type=SDL_KEYDOWN;event.key.keysym.sym=SDLK_ESCAPE;
    c->sim_loop.paused=false;c->command_system.run_state=CONNECTED_MECHANICS_RUN_RUNNING;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_interactive_handle_event(c,&event,&out));
    CMS_TEST_CHECK(suite,!out.close_requested && out.redraw_requested && c->sim_loop.paused);
    CMS_TEST_CHECK(suite,c->dynamic_edit_mode && !memcmp(&draft,&c->dynamic_draft_assembly,sizeof(draft)));
    c->dynamic_draft_base_mixed_scene_digest++;
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_project_quit_resolve(c,2,save));
    CMS_TEST_CHECK(suite,c->dynamic_edit_mode && access(save,F_OK)!=0);
    c->dynamic_draft_base_mixed_scene_digest--;
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_project_quit_resolve(c,2,bad));
    CMS_TEST_CHECK(suite,!c->dynamic_edit_mode && c->project_session.dirty);
    double x,y;CMS_TEST_CHECK(suite,connected_mechanics_sim_mixed_load_totals(&c->dynamic_assembly,&x,&y)==2 && x==13);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_quit_resolve(c,2,save));
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_project_quit_pending(c));
    f=fopen(save,"rb");CMS_TEST_REQUIRE(suite,f);length=fread(text,1,sizeof(text),f);CMS_TEST_REQUIRE(suite,!ferror(f) && fclose(f)==0);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_parse(text,length,&readback).code==CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK(suite,connected_mechanics_sim_project_documents_equal(&readback,&c->project_session.document));
    c->rigid_edit_mode=true;
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_project_save_selected(c,save));
    c->rigid_edit_mode=false;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_begin_dynamic_edit(c));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_mixed_set_property(c,CMS_MIXED_LOAD_X,14));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_quit_resolve(c,2,save));
    CMS_TEST_CHECK(suite,!c->dynamic_edit_mode && !connected_mechanics_sim_project_quit_pending(c));
    CMS_TEST_CHECK(suite,connected_mechanics_sim_mixed_load_totals(&c->dynamic_assembly,&x,&y)==2 && x==14);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_app_shutdown(c).code==CONNECTED_MECHANICS_RESULT_OK);
    free(c);unlink(save);unlink(path);rmdir(root);
}
int main(void){CmsTestSuite suite;cms_test_suite_init(&suite,"project_quit");test_quit(&suite);return cms_test_suite_finish(&suite);}
