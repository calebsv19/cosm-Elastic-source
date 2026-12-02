#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

int main(int argc, char **argv) {
    char request[4096], output[65536]; size_t count, size;
    ConnectedMechanicsScalableClothSource source;
    ConnectedMechanicsComposablePresetResult result;
    ConnectedMechanicsScalableClothWorld world={0};
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsProjectSession session;
    ConnectedMechanicsProjectDocument reopened;
    if (argc!=2) { fprintf(stderr,"usage: cloth_request REQUEST_FILE > PROJECT.cms\n"); return 2; }
    FILE *file=fopen(argv[1],"rb"); if(file==NULL) return 2;
    count=fread(request,1,sizeof(request)-1,file);
    bool read_ok=!ferror(file) && feof(file); fclose(file);
    if(!read_ok) { fprintf(stderr,"request too large or unreadable\n"); return 2; }
    request[count]='\0';
    if(memchr(request,'\0',count)!=NULL || !connected_mechanics_sim_scalable_cloth_parse_composable_request(request,&source,&result) ||
        !connected_mechanics_sim_scalable_cloth_world_compile(&source,&world)) {
        fprintf(stderr,"request rejected before project output\n"); return 1;
    }
    connected_mechanics_sim_scalable_cloth_world_destroy(&world);
    if(!connected_mechanics_sim_roots_initialize(&roots,"/tmp") ||
        !connected_mechanics_sim_root_set(&roots,CONNECTED_MECHANICS_ROOT_PROJECT,"/tmp") ||
        !connected_mechanics_sim_project_session_initialize(&session,&roots) ||
        connected_mechanics_sim_project_new(&session,"material_cloth").code!=CONNECTED_MECHANICS_PROJECT_OK) return 1;
    if(!connected_mechanics_sim_model_seed_four_beams(&session.document.mechanics_model)) return 1;
    session.document.scene_count=(uint32_t)session.document.mechanics_model.node_count;
    session.document.experiment_count=(uint32_t)session.document.mechanics_model.experiment_count;
    session.document.scalable_cloth_source=source;
    session.document.scalable_cloth_source_present=true;
    session.document.active_system=CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
    if(connected_mechanics_sim_project_serialize(&session.document,output,sizeof(output),&size).code!=CONNECTED_MECHANICS_PROJECT_OK ||
        connected_mechanics_sim_project_parse(output,size,&reopened).code!=CONNECTED_MECHANICS_PROJECT_OK ||
        !connected_mechanics_sim_project_documents_equal(&session.document,&reopened)) { fprintf(stderr,"project serialization/roundtrip rejected\n"); return 1; }
    return fwrite(output,1,size,stdout)==size ? 0 : 1;
}
