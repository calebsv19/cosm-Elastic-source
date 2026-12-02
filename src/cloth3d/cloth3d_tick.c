#include "connected_mechanics_sim/cloth3d/cloth3d.h"
#include <math.h>
#include <stdlib.h>
/* core_sim calls this app-owned bounded mechanics transaction. It does not
 * acquire a clock, drop backlog, or publish a prefix of a failed tick. */
bool cms_c3_tick(CmsCloth3dWorld *owner,double dt){
    if(!owner || !isfinite(dt) || fabs(dt-1./120)>1e-15 || !cms_c3_world_valid(owner))return false;
    CmsCloth3dWorld *candidate=malloc(sizeof(*candidate));if(!candidate)return false;*candidate=*owner;
    bool ok=true;for(unsigned i=0;i<candidate->source.substeps;i++)if(!cms_c3_step(candidate,dt/(double)candidate->source.substeps)){ok=false;break;}
    if(ok)*owner=*candidate;free(candidate);return ok;
}
