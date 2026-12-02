#include "connected_mechanics_sim/render/world2d_view.h"
#include <math.h>
#include <string.h>
bool cms_world2d_native_source_supported(const CmsWorld2DDefinition *s) {
    return s && s->point_count<=CMS_WORLD_VIEW_POINTS && s->object_count<=CMS_WORLD_VIEW_OBJECTS &&
        s->constraint_count<=CMS_WORLD_VIEW_CONSTRAINTS && s->boundary_count<=CMS_WORLD_VIEW_BOUNDARIES;
}
bool cms_world2d_view_copy(const CmsWorld2DOwner *w, CmsWorld2DView *v) {
    const CmsWorld2DDefinition *s=cms_world2d_definition(w);
    if(!v || !cms_world2d_native_source_supported(s))return false;
    memset(v,0,sizeof(*v));
    if(!cms_world2d_report(w,&v->accepted))return false;
    v->point_count=s->point_count;v->object_count=s->object_count;
    v->constraint_count=s->constraint_count;v->boundary_count=s->boundary_count;
    if(s->point_count)memcpy(v->points,s->points,s->point_count*sizeof(*s->points));
    if(s->object_count)memcpy(v->objects,s->objects,s->object_count*sizeof(*s->objects));
    if(s->constraint_count)memcpy(v->constraints,s->constraints,s->constraint_count*sizeof(*s->constraints));
    if(s->boundary_count)memcpy(v->boundaries,s->boundaries,s->boundary_count*sizeof(*s->boundaries));
    for(size_t i=0;i<s->point_count;i++)if(!cms_world2d_point_state(w,s->points[i].key,&v->positions[i]))return false;
    for(size_t i=0;i<s->object_count;i++)if(s->objects[i].kind<=CMS_WORLD2D_RIGID_BOX && !cms_world2d_body_state(w,s->objects[i].id,&v->bodies[i]))return false;
    v->active=true;return true;
}
bool cms_world2d_view_bounds(const CmsWorld2DOwner *w,double *min_x,double *min_y,double *max_x,double *max_y) {
    const CmsWorld2DDefinition *s=cms_world2d_definition(w);
    if(!s||!min_x||!min_y||!max_x||!max_y)return false;
    *min_x=*min_y=INFINITY;*max_x=*max_y=-INFINITY;
    for(size_t i=0;i<s->point_count;i++){
        CmsWorld2DPointState p;if(!cms_world2d_point_state(w,s->points[i].key,&p))return false;
        *min_x=fmin(*min_x,fmin(p.x,s->points[i].x));*max_x=fmax(*max_x,fmax(p.x,s->points[i].x));
        *min_y=fmin(*min_y,fmin(p.y,s->points[i].y));*max_y=fmax(*max_y,fmax(p.y,s->points[i].y));
    }
    for(size_t i=0;i<s->object_count;i++)if(s->objects[i].kind<=CMS_WORLD2D_RIGID_BOX){
        const CmsWorld2DObject *o=&s->objects[i];CmsWorld2DBodyState b;if(!cms_world2d_body_state(w,o->id,&b))return false;
        double r=o->kind==CMS_WORLD2D_RIGID_DISC?o->radius:hypot(o->half_width,o->half_height);
        *min_x=fmin(*min_x,fmin(b.x,o->x)-r);*max_x=fmax(*max_x,fmax(b.x,o->x)+r);
        *min_y=fmin(*min_y,fmin(b.y,o->y)-r);*max_y=fmax(*max_y,fmax(b.y,o->y)+r);
    }
    return isfinite(*min_x)&&isfinite(*min_y)&&isfinite(*max_x)&&isfinite(*max_y);
}
